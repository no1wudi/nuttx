/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/ra6m3_touch.c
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
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
 * implied.  See the License for the specific language governing
 * permissions and limitations under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * HMI-Board GT911 touch chain (authorities: ra6m3-notes.md Batch J J0).
 *
 * The CTP pins P202 (SCL) / P203 (SDA) carry no hardware IIC function,
 * so the panel rides a bit-bang bus: drivers/i2c/i2c_bitbang.c over the
 * NMOS open-drain pinsets in board.h, against the board's external 4.7K
 * pull-ups.  The timing is the bitbang core's half-period delay plus a
 * 5 us settle after every edge (below) -- roughly a quarter of the
 * official RT-Thread BSP swi2c1's 10 us half period on the wire
 * (ra6m3-notes.md J3g metrology); the GT911 ACKed on every poll of the
 * 3-minute window at that rate (J3h).
 *
 * The panel driver is the in-tree drivers/input/gt9xx.c (16-bit register
 * addressing, single point); this file supplies its board hooks plus the
 * P004 -> IRQ9 route and the 0x5D/0x14 address probe.  The gt9xx driver
 * has no config-table support, so the panel runs its factory NVM config
 * (bench question, ra6m3-notes.md J0.6).
 *
 * NO reset/boot pulse is issued on P801 (CTP_RST), deliberately: the
 * official RT-Thread firmware never drives the net (rt_hw_gt911_init
 * byte-dereferences the pin number and toggles P001 instead,
 * ra6m3-notes.md J3ref.4), and the panel ACKs at its power-on-latched
 * address 0x5D without it (J3ref.3/J3ref.4; the NuttX builds that DID
 * pulse P801, J3c..J3g, met total bus silence).  P801 stays
 * unconfigured; R14 (4.7K pull-up) holds CTP_RST high.  Probe order is
 * 0x5D first, then 0x14.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdint.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/i2c/i2c_bitbang.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/input/gt9xx.h>
#include <nuttx/input/touchscreen.h>

#include <arch/ra6m3/irq.h>
#include <arch/board/board.h>

#include "hardware/ra_pinmap.h"
#include "ra_icu.h"
#include "ra_gpio.h"
#include "arm_internal.h"

#include "rtt_hmi.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* GT911 7-bit I2C addresses (macro names from RTT BSP gt911.h:21-22).
 * Per the Goodix Programming Guide section 4.1, the level of INT at
 * reset release selects: HIGH -> 0x14, LOW -> 0x5D (the BSP's LOW/HIGH
 * naming is inverted relative to that rule).  No reset is issued here
 * (see the file header), so the panel keeps its power-on state: its INT
 * was low, and it ACKs at 0x5D (J3ref/J3h).
 */

#define GT911_ADDR_LOW          0x14
#define GT911_ADDR_HIGH         0x5D

/* Product ID register: 0x8140, ASCII "911" (RTT BSP GT911_PRODUCT_ID
 * gt911.h:27, gt911.c probe :302-309)
 */

#define GT911_REG_PRODUCT       0x8140

/* ICU route for CTP_INT = P004: IRQ channel 9 (RTT BSP gpio_cfg.h:54-57),
 * falling-edge sense IRQMD = 0 (FSP r_external_irq_api.h:54), event
 * EVENT_ICU_IRQ9 = 0x00A (ra6m3_icu.h:54).  Free IELSR slot 12 (the
 * SCI9/SCI3/IIC0 soft chains own slots 0-11, RW007 owns 15); the NVIC
 * line for slot n is RA_IRQ_IELSRn (ra6m3_irq.h:60).
 */

#define CTP_IRQ_CHANNEL         9
#define CTP_IRQ_IELSR           12
#define CTP_IRQNV               RA_IRQ_IELSR12
#define CTP_IRQ_EVENT           EVENT_ICU_IRQ9
#define CTP_IRQCR_FALLING       0x00

/* VCC_LCD ramp settle before the first bus access */

#define CTP_PWR_SETTLE_MS       20

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void ctp_i2c_initialize(FAR struct i2c_bitbang_lower_dev_s *lower);
static void ctp_i2c_set_scl(FAR struct i2c_bitbang_lower_dev_s *lower,
                            bool high);
static void ctp_i2c_set_sda(FAR struct i2c_bitbang_lower_dev_s *lower,
                            bool high);
static bool ctp_i2c_get_scl(FAR struct i2c_bitbang_lower_dev_s *lower);
static bool ctp_i2c_get_sda(FAR struct i2c_bitbang_lower_dev_s *lower);

static int ctp_gt9xx_attach(FAR const struct gt9xx_board_s *state,
                            xcpt_t isr, FAR void *arg);
static void ctp_gt9xx_enable(FAR const struct gt9xx_board_s *state,
                             bool enable);
static int ctp_gt9xx_power(FAR const struct gt9xx_board_s *state, bool on);

static int ctp_probe_addr(FAR struct i2c_master_s *i2c);
static int ctp_gt9xx_isr(int irq, FAR void *context, FAR void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Bit-bang bus lower half (pseudo open-drain: NCODR releases the line
 * on "high" and drives it on "low"; the external 4.7K pull-ups win the
 * idle level, ra_gpio.c writes PODR via the port set/reset registers).
 */

static const struct i2c_bitbang_lower_ops_s g_ctp_i2c_ops =
{
  .initialize = ctp_i2c_initialize,
  .set_scl    = ctp_i2c_set_scl,
  .set_sda    = ctp_i2c_set_sda,
  .get_scl    = ctp_i2c_get_scl,
  .get_sda    = ctp_i2c_get_sda
};

static struct i2c_bitbang_lower_dev_s g_ctp_i2c_lower =
{
  .ops = &g_ctp_i2c_ops
};

static const struct gt9xx_board_s g_ctp_gt9xx_board =
{
  .irq_attach = ctp_gt9xx_attach,
  .irq_enable = ctp_gt9xx_enable,
  .set_power  = ctp_gt9xx_power
};

/* Address the panel responded at (probed; 0x5D first per the J3ref
 * evidence, see the file header).
 */

static uint8_t g_ctp_addr;

/* Driver ISR routing (ra_rw007_isr precedent): the gt9xx handler must
 * not sit on the IELSR-backed NVIC line directly -- IELSRn.IR is only
 * cleared by software and gt9xx.c never touches ICU registers, so an
 * unforwarded edge would hold the NVIC line asserted (interrupt storm;
 * ra_iic.c:843 pattern).
 */

static xcpt_t g_ctp_isr;
static FAR void *g_ctp_isr_arg;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ctp_i2c_initialize
 *
 * Description:
 *   Release both bus lines (open-drain output latched high).
 *
 ****************************************************************************/

static void ctp_i2c_initialize(FAR struct i2c_bitbang_lower_dev_s *lower)
{
  UNUSED(lower);

  ra_configgpio(GPIO_CTP_SCL);
  ra_gpiowrite(GPIO_CTP_SCL, true);
  ra_configgpio(GPIO_CTP_SDA);
  ra_gpiowrite(GPIO_CTP_SDA, true);
}

static void ctp_i2c_set_scl(FAR struct i2c_bitbang_lower_dev_s *lower,
                            bool high)
{
  UNUSED(lower);
  ra_gpiowrite(GPIO_CTP_SCL, high);

  /* 5 us settle after every SCL edge: i2c_bitbang's START-hold,
   * data-setup, STOP-setup and ACK-release gaps carry no delay of their
   * own, and the settle widens them all; with it the emitted frame is
   * bit-exact through the ACK clock (ra6m3-notes.md J3f/J3g).
   */

  up_udelay(5);
}

static void ctp_i2c_set_sda(FAR struct i2c_bitbang_lower_dev_s *lower,
                            bool high)
{
  UNUSED(lower);
  ra_gpiowrite(GPIO_CTP_SDA, high);

  /* 5 us settle after every SDA edge, as for SCL above. */

  up_udelay(5);
}

static bool ctp_i2c_get_scl(FAR struct i2c_bitbang_lower_dev_s *lower)
{
  bool val;

  UNUSED(lower);

  /* Read the pin level directly from PmnPFS.PIDR: the silicon-proven
   * channel (ra6m3-notes.md J3e/J3f), independent of the port halfword
   * registers.
   */

  val = (getreg32(R_PFS(2, 2)) & R_PFS_PIDR) != 0;
  return val;
}

static bool ctp_i2c_get_sda(FAR struct i2c_bitbang_lower_dev_s *lower)
{
  bool val;

  UNUSED(lower);

  /* Same direct PmnPFS.PIDR read for SDA (P203). */

  val = (getreg32(R_PFS(2, 3)) & R_PFS_PIDR) != 0;
  return val;
}

/****************************************************************************
 * Name: ctp_gt9xx_attach
 *
 * Description:
 *   Route P004 to ICU IRQ9 falling edge and attach the driver ISR: PFS
 *   ISEL enables the IRQ input; IRQCR is written while the IELSR slot is
 *   gated off (FSP r_icu.c:145-148 rule, ra_rw007_bus.c precedent).
 *
 ****************************************************************************/

static int ctp_gt9xx_attach(FAR const struct gt9xx_board_s *state,
                            xcpt_t isr, FAR void *arg)
{
  UNUSED(state);

  ra_configgpio(GPIO_CTP_INT);
  putreg32(0, R_ICU_IELSR(CTP_IRQ_IELSR));
  putreg8(CTP_IRQCR_FALLING, R_ICU_IRQCR(CTP_IRQ_CHANNEL));
  putreg32(CTP_IRQ_EVENT, R_ICU_IELSR(CTP_IRQ_IELSR));

  g_ctp_isr     = isr;
  g_ctp_isr_arg = arg;

  ra_clear_ir(CTP_IRQNV);
  return irq_attach(CTP_IRQNV, ctp_gt9xx_isr, NULL);
}

/****************************************************************************
 * Name: ctp_gt9xx_isr
 *
 * Description:
 *   Clear the ICU.IELSR IR flag, then forward to the gt9xx handler
 *   (ra_iic.c:843 / ra_rw007_bus.c pattern; see the routing note above
 *   g_ctp_isr).
 *
 ****************************************************************************/

static int ctp_gt9xx_isr(int irq, FAR void *context, FAR void *arg)
{
  ra_clear_ir(irq);
  return g_ctp_isr(irq, context, g_ctp_isr_arg);
}

/****************************************************************************
 * Name: ctp_gt9xx_enable
 *
 * Description:
 *   Enable/disable the touch interrupt.  Enable reasserts the ICU route
 *   (idempotent) before unmasking the NVIC line.
 *
 ****************************************************************************/

static void ctp_gt9xx_enable(FAR const struct gt9xx_board_s *state,
                             bool enable)
{
  UNUSED(state);

  if (enable)
    {
      ra_configgpio(GPIO_CTP_INT);
      putreg32(0, R_ICU_IELSR(CTP_IRQ_IELSR));
      putreg8(CTP_IRQCR_FALLING, R_ICU_IRQCR(CTP_IRQ_CHANNEL));
      putreg32(CTP_IRQ_EVENT, R_ICU_IELSR(CTP_IRQ_IELSR));
      ra_clear_ir(CTP_IRQNV);
      up_enable_irq(CTP_IRQNV);
    }
  else
    {
      up_disable_irq(CTP_IRQNV);
    }
}

/****************************************************************************
 * Name: ctp_gt9xx_power
 *
 * Description:
 *   Deliberate no-op (J3h): the driver open/close power hooks must not
 *   pulse P801 — the official firmware never drives CTP_RST (byte-deref
 *   bug, J3ref.4) and the panel lives at its power-on-latched 0x5D.
 *   Panel power rails are handled in rtt_hmi_touch_init().
 *
 ****************************************************************************/

static int ctp_gt9xx_power(FAR const struct gt9xx_board_s *state, bool on)
{
  UNUSED(state);
  UNUSED(on);

  return OK;
}

/****************************************************************************
 * Name: ctp_probe_addr
 *
 * Description:
 *   Probe the panel by reading the product ID, 0x5D first (the chip's
 *   power-on-latched address, J3ref evidence — see the file header),
 *   then 0x14.  Remember the address that responded.
 *
 ****************************************************************************/

static int ctp_probe_addr(FAR struct i2c_master_s *i2c)
{
  static const uint8_t addrs[2] =
  {
    GT911_ADDR_HIGH, GT911_ADDR_LOW
  };

  uint8_t reg[2];
  uint8_t id[4];
  int ret = -ENODEV;
  int i;

  reg[0] = GT911_REG_PRODUCT >> 8;
  reg[1] = GT911_REG_PRODUCT & 0xff;

  for (i = 0; i < 2; i++)
    {
      struct i2c_config_s config;

      config.frequency = CONFIG_INPUT_GT9XX_I2C_FREQUENCY;
      config.address   = addrs[i];
      config.addrlen   = 7;

      ret = i2c_writeread(i2c, &config, reg, sizeof(reg), id, sizeof(id));
      if (ret >= 0)
        {
          syslog(LOG_INFO, "gt911: product \"%c%c%c\" at 0x%02x\n",
                 id[0], id[1], id[2], addrs[i]);

          g_ctp_addr = addrs[i];
          return OK;
        }
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rtt_hmi_touch_init
 *
 * Description:
 *   Initialize the GT911 touch panel: bit-bang bus on P202/P203, address
 *   probe (no boot pulse, see the file header), gt9xx device on
 *   /dev/input0.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rtt_hmi_touch_init(void)
{
  FAR struct i2c_master_s *i2c;
  int ret;

  /* Bring up the LCD/CTP power domain first: P105 (LCD_PWR_EN =
   * LCD_BL_EN) turns on the Q3 load switch feeding VCC_LCD.  The CTP
   * connector VDD itself is always-on +3.3V, but the panel module may
   * derive the GT911 supply from the LCD-module VDD instead (J3b), so
   * the domain is up before the first bus access either way.
   */

  ra_configgpio(GPIO_CTP_PWR);
  ra_gpiowrite(GPIO_CTP_PWR, true);
  up_mdelay(CTP_PWR_SETTLE_MS);

  i2c = i2c_bitbang_initialize(&g_ctp_i2c_lower);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "gt911: bitbang bus init failed\n");
      return -ENODEV;
    }

#ifdef CONFIG_I2C_DRIVER
  /* Expose the bus for nsh i2c-tool diagnostics (bus 1; the IIC0
   * hardware channel is not registered as a bus device).
   */

  ret = i2c_register(i2c, 1);
  if (ret < 0)
    {
      syslog(LOG_WARNING, "gt911: /dev/i2c1 registration failed: %d\n",
             ret);
    }
#endif

  /* No boot pulse (see the file header): the panel keeps its power-on
   * state and is probed 0x5D first, then 0x14.
   */

  ret = ctp_probe_addr(i2c);
  if (ret < 0)
    {
      syslog(LOG_ERR, "gt911: no panel at 0x5D/0x14: %d\n", ret);
      return ret;
    }

  ret = gt9xx_register("/dev/input0", i2c, g_ctp_addr, &g_ctp_gt9xx_board);
  if (ret < 0)
    {
      syslog(LOG_ERR, "gt911: registration failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "gt911: touch panel ready on /dev/input0\n");

  return OK;
}
