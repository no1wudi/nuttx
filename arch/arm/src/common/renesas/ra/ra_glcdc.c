/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_glcdc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * GLCDC framebuffer driver, shared by RA families that carry the GLCDC
 * (the register block is bit-identical across them; per-family base
 * address, events and module-stop bit come from the family hardware
 * headers through the "hardware/ra_glcdc.h" forwarder).
 *
 * Single-plane RGB565 framebuffer on graphics layer 1 (GR1, the GLCDC
 * GR[0] register block), driven with the register sequence and values of
 * the proven Renesas FSP r_glcdc.c (R_GLCDC_Open/Start/BufferChange
 * semantics; every block below cites the matching FSP step).  Panel
 * geometry and pixel-clock divider are board constants (BOARD_GLCDC_*).
 *
 * Buffering model: one 64-byte-aligned internal-RAM framebuffer,
 * yres_virtual == yres.  FBIOPAN_DISPLAY rewrites the GR1 base address
 * (GRn_FLM2); the hardware latches the shadow registers at the next
 * VSYNC after the layer's PVEN bit is set, exactly as FSP
 * R_GLCDC_BufferChange does.  FBIO_WAITFORVSYNC waits on the line-detect
 * interrupt (IELSR -> NVIC, event EVENT_GLCDC_LINE_DETECT), which fires
 * once per frame.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/video/fb.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"

#include "hardware/ra_glcdc.h"
#include "hardware/ra_icu.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_system.h"
#include "ra_gpio.h"
#include "ra_icu.h"
#include "ra_glcdc.h"

#ifdef CONFIG_RA_GLCDC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Graphics layer used by the framebuffer: GR1 = GLCDC GR[0] register
 * block (FSP DISPLAY_FRAME_LAYER_1 = 0).  GR2 (GR[1]) stays unused; its
 * CLUTINT register carries the line-detect line number (the RA6M3 manual
 * assigns line detection to the GR2 block, "Graphics 2 line detection",
 * and FSP writes it to GR[1].CLUTINT, r_glcdc.c:433).
 */

#define RA_GLCDC_LAYER 0

/* FSP defaults applied when color correction is disabled
 * (GLCDC_PRV_BRIGHTNESS_DEFAULT / GLCDC_PRV_CONTRAST_DEFAULT,
 * r_glcdc.c:82,85; the corrections themselves stay off).
 */

#define RA_GLCDC_BRIGHTNESS 512
#define RA_GLCDC_CONTRAST   128

/* Bounds for the register-update waits (previous base-address swap not
 * yet latched).  Two seconds is generous at 60 Hz; the panel clock is
 * dead if this expires.
 */

#define RA_GLCDC_VSYNC_TIMEOUT_TICKS SEC2TICK(2)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ra_glcdc_s
{
  struct fb_vtable_s vtable;    /* Must be first */
  struct fb_videoinfo_s vinfo;  /* Returned by getvideoinfo */
  struct fb_planeinfo_s pinfo;  /* Returned by getplaneinfo */
  sem_t vsyncsem;               /* Line-detect ISR -> waitforvsync */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ra_glcdc_getvideoinfo(FAR struct fb_vtable_s *vtable,
                                 FAR struct fb_videoinfo_s *vinfo);
static int ra_glcdc_getplaneinfo(FAR struct fb_vtable_s *vtable,
                                 int planeno,
                                 FAR struct fb_planeinfo_s *pinfo);
#ifdef CONFIG_FB_SYNC
static int ra_glcdc_waitforvsync(FAR struct fb_vtable_s *vtable);
#endif
static int ra_glcdc_pandisplay(FAR struct fb_vtable_s *vtable,
                               FAR struct fb_planeinfo_s *pinfo);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Single RGB565 framebuffer, 64-byte aligned (the GLCDC GRn_FLM2 base
 * address and the per-line read size are both 64-byte constrained).
 */

static uint16_t g_fbmem[BOARD_GLCDC_XRES * BOARD_GLCDC_YRES]
  aligned_data(64);

static struct ra_glcdc_s g_glcdc =
{
  .vtable =
  {
    .getvideoinfo    = ra_glcdc_getvideoinfo,
    .getplaneinfo    = ra_glcdc_getplaneinfo,
#ifdef CONFIG_FB_SYNC
    .waitforvsync    = ra_glcdc_waitforvsync,
#endif
    .pandisplay      = ra_glcdc_pandisplay,
  },
  .vinfo =
  {
    .fmt             = FB_FMT_RGB16_565,
    .xres            = BOARD_GLCDC_XRES,
    .yres            = BOARD_GLCDC_YRES,
    .nplanes         = 1,
  },
  .pinfo =
  {
    .fbmem           = g_fbmem,
    .fblen           = BOARD_GLCDC_XRES * BOARD_GLCDC_YRES * 2,
    .stride          = BOARD_GLCDC_XRES * 2,
    .display         = 0,
    .bpp             = 16,
    .xres_virtual    = BOARD_GLCDC_XRES,
    .yres_virtual    = BOARD_GLCDC_YRES,
    .xoffset         = 0,
    .yoffset         = 0,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_glcdc_getvideoinfo / ra_glcdc_getplaneinfo
 *
 * Description:
 *   Entrypoints for the FBIOGET_VIDEOINFO / FBIOGET_PLANEINFO ioctls.
 *
 ****************************************************************************/

static int ra_glcdc_getvideoinfo(FAR struct fb_vtable_s *vtable,
                                 FAR struct fb_videoinfo_s *vinfo)
{
  DEBUGASSERT(vtable == &g_glcdc.vtable && vinfo != NULL);
  memcpy(vinfo, &g_glcdc.vinfo, sizeof(struct fb_videoinfo_s));
  return OK;
}

static int ra_glcdc_getplaneinfo(FAR struct fb_vtable_s *vtable,
                                 int planeno,
                                 FAR struct fb_planeinfo_s *pinfo)
{
  DEBUGASSERT(vtable == &g_glcdc.vtable && pinfo != NULL);

  if (planeno != 0)
    {
      return -EINVAL;
    }

  memcpy(pinfo, &g_glcdc.pinfo, sizeof(struct fb_planeinfo_s));
  return OK;
}

/****************************************************************************
 * Name: ra_glcdc_vsync_isr
 *
 * Description:
 *   Line-detect interrupt (GLCDC_VPOS via the IELSR slot selected by
 *   BOARD_GLCDC_LINE_DETECT_IELSR).  Clears the GLCDC flag, then the
 *   ICU.IELSRn.IR latch (software must clear IR or the NVIC re-enters,
 *   the same rule the IIC driver works under), then wakes one vsync
 *   waiter.
 *
 ****************************************************************************/

static int ra_glcdc_vsync_isr(int irq, FAR void *context, FAR void *arg)
{
  putreg32(R_GLCDC_SYSCNT_STCLR_VPOSCLR, R_GLCDC_SYSCNT_STCLR);
  ra_clear_ir(irq);
  nxsem_post(&g_glcdc.vsyncsem);
  return OK;
}

/****************************************************************************
 * Name: ra_glcdc_waitforvsync
 *
 * Description:
 *   Entrypoint for the FBIO_WAITFORVSYNC ioctl (CONFIG_FB_SYNC).  Waits
 *   for the next line-detect interrupt (one per frame).
 *
 ****************************************************************************/

#ifdef CONFIG_FB_SYNC
static int ra_glcdc_waitforvsync(FAR struct fb_vtable_s *vtable)
{
  DEBUGASSERT(vtable == &g_glcdc.vtable);
  return nxsem_tickwait(&g_glcdc.vsyncsem,
                        RA_GLCDC_VSYNC_TIMEOUT_TICKS);
}
#endif

/****************************************************************************
 * Name: ra_glcdc_pandisplay
 *
 * Description:
 *   Entrypoint for the FBIOPAN_DISPLAY ioctl.  Rewrites the GR1 frame
 *   buffer base address and requests the shadow-register latch
 *   (GRn_FLM2 + GRn_VEN.PVEN), the R_GLCDC_BufferChange register path
 *   (r_glcdc.c:625-679): the hardware applies the new address at the
 *   next VSYNC.  If a previous swap has not been latched yet (PVEN still
 *   set), wait for it first, bounded by the line-detect interrupt.
 *
 ****************************************************************************/

static int ra_glcdc_pandisplay(FAR struct fb_vtable_s *vtable,
                               FAR struct fb_planeinfo_s *pinfo)
{
  uintptr_t base;
  int ret = OK;

  DEBUGASSERT(vtable == &g_glcdc.vtable && pinfo != NULL);

  /* One buffer only (yres_virtual == yres): a larger vertical pan
   * offset would read past the frame memory.
   */

  if (pinfo->yoffset >= pinfo->yres_virtual)
    {
      return -EINVAL;
    }

  base = (uintptr_t)pinfo->fbmem +
         pinfo->yoffset * pinfo->stride +
         pinfo->xoffset * (pinfo->bpp / 8);

  /* GLCDC requires a 64-byte-aligned frame base (R_GLCDC_BufferChange
   * rejects unaligned addresses, r_glcdc.c:644); the stride already
   * meets it, so only a raw xoffset can break it.  Reject rather than
   * round so the caller sees the bad request.
   */

  if ((base & 63) != 0)
    {
      return -EINVAL;
    }

  /* One line-detect interval per pending latch; PVEN self-clears when
   * the hardware consumes the shadow registers.
   */

  while ((getreg32(R_GLCDC_GR_VEN(RA_GLCDC_LAYER)) &
          R_GLCDC_GR_VEN_PVEN) != 0)
    {
      ret = nxsem_tickwait(&g_glcdc.vsyncsem,
                           RA_GLCDC_VSYNC_TIMEOUT_TICKS);
      if (ret < 0)
        {
          return ret;
        }
    }

  putreg32(base, R_GLCDC_GR_FLM2(RA_GLCDC_LAYER));
  putreg32(R_GLCDC_GR_VEN_PVEN, R_GLCDC_GR_VEN(RA_GLCDC_LAYER));
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_glcdc_initialize
 *
 * Description:
 *   Register sequence lifted from FSP r_glcdc.c R_GLCDC_Open + Start +
 *   r_glcdc_interrupt_enable, mapped onto the family register header.
 *   The panel-facing values are the proven ones: RGB565 in and out, BGR
 *   color order, little endian, sync edges rising, HSYNC/VSYNC
 *   LOACTIVE, DE HIACTIVE, dithering off.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_glcdc_initialize(void)
{
  uint32_t regval;

  DEBUGASSERT((BOARD_GLCDC_XRES * 2) % 64 == 0);

  /* Panel pins: control signals are board-selected, the 16 data lines
   * come from the family pinmap (all PSEL 0x19 with drive strengthening,
   * matching the proven pin configuration).
   */

  ra_configgpio(GPIO_LCD0_CLK);
  ra_configgpio(GPIO_LCD0_HSYNC);
  ra_configgpio(GPIO_LCD0_VSYNC);
  ra_configgpio(GPIO_LCD0_DE);
  ra_configgpio(GPIO_LCD_DATA0);
  ra_configgpio(GPIO_LCD_DATA1);
  ra_configgpio(GPIO_LCD_DATA2);
  ra_configgpio(GPIO_LCD_DATA3);
  ra_configgpio(GPIO_LCD_DATA4);
  ra_configgpio(GPIO_LCD_DATA5);
  ra_configgpio(GPIO_LCD_DATA6);
  ra_configgpio(GPIO_LCD_DATA7);
  ra_configgpio(GPIO_LCD_DATA8);
  ra_configgpio(GPIO_LCD_DATA9);
  ra_configgpio(GPIO_LCD_DATA10);
  ra_configgpio(GPIO_LCD_DATA11);
  ra_configgpio(GPIO_LCD_DATA12);
  ra_configgpio(GPIO_LCD_DATA13);
  ra_configgpio(GPIO_LCD_DATA14);
  ra_configgpio(GPIO_LCD_DATA15);

  /* Release the GLCDC from module stop (FSP R_BSP_MODULE_START;
   * MSTPCRC is in the PRC1 write-protect domain, same as MSTPCRB).
   */

  putreg16((R_SYSTEM_PRCR_S_PRKEY_V0XA5 | R_SYSTEM_PRCR_S_PRC1),
           R_SYSTEM_PRCR_S);
  modifyreg32(R_MSTP_MSTPCRC, R_MSTP_MSTPCRC_GLCDC, 0);
  putreg16(R_SYSTEM_PRCR_S_PRKEY_V0XA5, R_SYSTEM_PRCR_S);

  /* Release the software reset (R_GLCDC_Open: BG.EN_b.SWRST = 1). */

  putreg32(R_GLCDC_BG_EN_SWRST, R_GLCDC_BG_EN);

  /* Panel clock: PLL source, output enabled, divider from the board
   * header (R_GLCDC_Open -> r_glcdc_clock_set; PIXSEL stays 0 for the
   * parallel RGB interface).
   */

  regval = R_GLCDC_SYSCNT_PANEL_CLK_CLKSEL |
           R_GLCDC_SYSCNT_PANEL_CLK_CLKEN |
           (BOARD_GLCDC_CLK_DIVISOR &
            R_GLCDC_SYSCNT_PANEL_CLK_DCDR_MASK);
  putreg32(regval, R_GLCDC_SYSCNT_PANEL_CLK);

  /* Output phase: all signals change on the rising pixel-clock edge
   * (sync_edge RISING, GLCDC_PRV_OUT_CLKPHASE_ALL_RISING).
   */

  putreg32(0, R_GLCDC_OUT_CLKPHASE);

  /* TCON reference timing: HSYNC generation starts at pixel 0, VSYNC
   * changes at line 0 (r_glcdc_sync_signal_set clears TCON.TIM).
   */

  putreg32(0, R_GLCDC_TCON_TIM);

  /* TCON pin assignments and signal timings.  Physical TCON pins carry
   * their signal select in the pin's "x2" register (FSP g_tcon_lut,
   * r_glcdc.c:293-297: TCON_PIN_0 -> STVA2, PIN_1 -> STVB2,
   * PIN_2 -> STHA2, PIN_3 -> STHB2); the timing values go to the
   * signal's "x1" register regardless of the pin used.
   * HSYNC/VSYNC are LOACTIVE (invert set), DE is HIACTIVE (no invert).
   */

  putreg32(R_GLCDC_TCON_SEL_STHA_HS | R_GLCDC_TCON_STVA2_INV,
           R_GLCDC_TCON_STVA2);
  putreg32(BOARD_GLCDC_HSYNC_WIDTH, R_GLCDC_TCON_STHA1);

  putreg32(R_GLCDC_TCON_SEL_STVA_VS | R_GLCDC_TCON_STVB2_INV,
           R_GLCDC_TCON_STVB2);
  putreg32(BOARD_GLCDC_VSYNC_WIDTH, R_GLCDC_TCON_STVA1);

  putreg32(R_GLCDC_TCON_SEL_DE, R_GLCDC_TCON_STHA2);
  putreg32((BOARD_GLCDC_HBACK_PORCH << 16) | BOARD_GLCDC_XRES,
           R_GLCDC_TCON_STHB1);
  putreg32((BOARD_GLCDC_VBACK_PORCH << 16) | BOARD_GLCDC_YRES,
           R_GLCDC_TCON_STVB1);

  /* Background screen definition (r_glcdc_background_screen_set): free
   * running period, sync assertion at the minimum position 1, the active
   * window starting after the back porches, black background color.
   */

  putreg32((BOARD_GLCDC_VTOTAL << 16) | BOARD_GLCDC_HTOTAL,
           R_GLCDC_BG_PERI);
  putreg32((1 << 16) | 1, R_GLCDC_BG_SYNC);
  putreg32(((BOARD_GLCDC_HBACK_PORCH + 1) << 16) | BOARD_GLCDC_XRES,
           R_GLCDC_BG_HSIZE);
  putreg32(((BOARD_GLCDC_VBACK_PORCH + 1) << 16) | BOARD_GLCDC_YRES,
           R_GLCDC_BG_VSIZE);
  putreg32(0, R_GLCDC_BG_BGC);

  /* Graphics layer 1 (r_glcdc_graphics_layer_set): RGB565 format, full
   * screen at the back-porch origin, one 64-byte burst per (stride/64)
   * pixels, layer blended onto the background (DISPSEL = ON_LOWER_LAYER,
   * the value FSP writes for every layer it displays).  Stride is the
   * 64-byte-aligned line size in bytes.
   */

  putreg32(R_GLCDC_GR_FLM6_FORMAT_RGB565,
           R_GLCDC_GR_FLM6(RA_GLCDC_LAYER));
  putreg32((uint32_t)g_fbmem, R_GLCDC_GR_FLM2(RA_GLCDC_LAYER));
  putreg32((BOARD_GLCDC_XRES * 2) << 16,
           R_GLCDC_GR_FLM3(RA_GLCDC_LAYER));
  putreg32(((BOARD_GLCDC_YRES - 1) << 16) |
           ((BOARD_GLCDC_XRES * 2 / 64) - 1),
           R_GLCDC_GR_FLM5(RA_GLCDC_LAYER));
  putreg32((BOARD_GLCDC_HBACK_PORCH << 16) | BOARD_GLCDC_XRES,
           R_GLCDC_GR_AB3(RA_GLCDC_LAYER));
  putreg32((BOARD_GLCDC_HBACK_PORCH << 16) | BOARD_GLCDC_XRES,
           R_GLCDC_GR_AB5(RA_GLCDC_LAYER));
  putreg32(BOARD_GLCDC_YRES | (BOARD_GLCDC_VBACK_PORCH << 16),
           R_GLCDC_GR_AB2(RA_GLCDC_LAYER));
  putreg32(BOARD_GLCDC_YRES | (BOARD_GLCDC_VBACK_PORCH << 16),
           R_GLCDC_GR_AB4(RA_GLCDC_LAYER));
  putreg32(R_GLCDC_GR_AB1_DISPSEL_BLEND_LOWER,
           R_GLCDC_GR_AB1(RA_GLCDC_LAYER));
  putreg32(R_GLCDC_GR_FLMRD_RENB, R_GLCDC_GR_FLMRD(RA_GLCDC_LAYER));
  putreg32(0, R_GLCDC_GR_CLUTINT(RA_GLCDC_LAYER));

  /* Graphics layer 2 stays unused: hidden (lower layer shown) with
   * frame buffer reads disabled (r_glcdc_graphics_layer_set NULL base).
   */

  putreg32(R_GLCDC_GR_AB1_DISPSEL_LOWER, R_GLCDC_GR_AB1(1));
  putreg32(0, R_GLCDC_GR_FLMRD(1));

  /* Output block (r_glcdc_output_block_set): RGB565 output format, BGR
   * pixel order (SWAPON), little endian (no ENDIANON), dithering off
   * (PDTHA keeps only the RGB565 dither output format).
   */

  putreg32(R_GLCDC_OUT_SET_FORMAT_RGB565 | R_GLCDC_OUT_SET_SWAPON,
           R_GLCDC_OUT_SET);
  putreg32(R_GLCDC_OUT_PDTHA_FORM_RGB565, R_GLCDC_OUT_PDTHA);

  /* Neutral brightness/contrast correction values (FSP defaults; the
   * correction blocks stay off).
   */

  putreg32(RA_GLCDC_BRIGHTNESS, R_GLCDC_OUT_BRIGHT1);
  putreg32((RA_GLCDC_BRIGHTNESS << 16) | RA_GLCDC_BRIGHTNESS,
           R_GLCDC_OUT_BRIGHT2);
  putreg32((RA_GLCDC_CONTRAST << 16) | (RA_GLCDC_CONTRAST << 8) |
           RA_GLCDC_CONTRAST,
           R_GLCDC_OUT_CONTRAST);

  /* Line-detect line number: one line after the last active line
   * (R_GLCDC_Open, r_glcdc.c:433; back_porch + display_cyc +
   * GLCDC_PRV_BG_PLANE_HSYNC_POS_MIN), into the GR2 CLUTINT register
   * per the manual's "Graphics 2 line detection".
   */

  putreg32((BOARD_GLCDC_VBACK_PORCH + BOARD_GLCDC_YRES + 1) &
           R_GLCDC_GR_CLUTINT_LINE_MASK,
           R_GLCDC_GR_CLUTINT(1));

  /* GLCDC-side interrupt enables (r_glcdc_interrupt_enable: underflow
   * detection armed, all three requests enabled); only line detect gets
   * a NVIC vector here, matching the proven configuration where both
   * underflow interrupts stay disabled.
   */

  putreg32(R_GLCDC_SYSCNT_DTCTEN_L1UNDFDTC |
           R_GLCDC_SYSCNT_DTCTEN_L2UNDFDTC,
           R_GLCDC_SYSCNT_DTCTEN);
  putreg32(R_GLCDC_SYSCNT_INTEN_VPOSINTEN |
           R_GLCDC_SYSCNT_INTEN_L1UNDFINTEN |
           R_GLCDC_SYSCNT_INTEN_L2UNDFINTEN,
           R_GLCDC_SYSCNT_INTEN);

  /* Route the line-detect event into a free IELSR slot (board-selected;
   * slots are a shared board resource) and enable it.  GLCDC_VPOS is
   * level-held until the flag clear in the ISR.
   */

  nxsem_init(&g_glcdc.vsyncsem, 0, 0);
  putreg32(EVENT_GLCDC_LINE_DETECT,
           R_ICU_IELSR(BOARD_GLCDC_LINE_DETECT_IELSR));
  irq_attach(RA_IRQ_FIRST + BOARD_GLCDC_LINE_DETECT_IELSR,
             ra_glcdc_vsync_isr, NULL);
  up_enable_irq(RA_IRQ_FIRST + BOARD_GLCDC_LINE_DETECT_IELSR);

  /* Start the display output (R_GLCDC_Start): request the register
   * reflection, then enable the background plane operation, then arm
   * the line detection.
   */

  modifyreg32(R_GLCDC_BG_EN, 0, R_GLCDC_BG_EN_VEN);
  modifyreg32(R_GLCDC_BG_EN, 0, R_GLCDC_BG_EN_EN);
  modifyreg32(R_GLCDC_SYSCNT_DTCTEN, 0,
              R_GLCDC_SYSCNT_DTCTEN_VPOSDTC);

  return fb_register_device(0, 0, &g_glcdc.vtable);
}

#endif /* CONFIG_RA_GLCDC */
