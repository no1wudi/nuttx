/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_rw007_bus.c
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
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * RW007 bus backend over the RA6M3 SCI3 clock-sync SPI master + EIC/ICU
 * external interrupt (design rw007-netdev-design.md section 3.4; the R3
 * hardware-verified bring-up sequence, ra6m3-notes.md R3-5n, replicated
 * here).
 *
 * IRQ channel (design open question Q-1, resolved): P015 (module
 * INT/BUSY) is IRQ13-sa on RA6M3, not IRQ15.  On-disk evidence: zephyr
 * r7fa6m3ax.dtsi:364-384 (ioport0 has no port_irq15; port-irq13-pins =
 * <9 15> at :384, binding "pins allow to assign port-irqN",
 * renesas,ra-gpio-ioport.yaml:30; the part dtsi r7fa6m3ah3cfc.dtsi:7
 * includes this table).  Cross-checks: PFS ISEL bit14 "IRQ input enable"
 * (R7FA6M3AH.h:2284, ra6m3_pinmap.h:72), IRQCR[13] @R_ICU+0x00D falling
 * edge = IRQMD 0 (FSP r_external_irq_api.h:54), event EVENT_ICU_IRQ13 =
 * 0x00E (ra6m3_icu.h:58), IELSR gate-off rule before an IRQCR write
 * (FSP r_icu.c:145-148).  Hard-verified on hardware: the IRQ13 handler
 * logs both INT edges around the boot reset pulse (falling at RST
 * assert, rising at module ready ~330 ms).
 *
 * IELSR slot: SCI9/SCI3 soft-allocate slots 0-7 via the __COUNTER__
 * chains (ra6m3_irq.h:85-101); slot 15 is free on every RA6M3 config.
 *
 * Transport: ra_sci_spi_register(3) (SCI3 master, CS = P308 with 1 ms
 * settle per edge inside the driver's select, ra_sci_spi.c:411-436); one
 * exchange() call = one SPI_LOCK'ed CS envelope, so the CS toggle between
 * the header stages is preserved by making stage boundaries exchange
 * calls (R3-5n measured firmware serve rule).
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spi/spi.h>
#include <syslog.h>

#include "hardware/ra_pinmap.h"
#include "ra_icu.h"
#include "ra_gpio.h"
#include "ra_sci_spi.h"
#include "ra_rw007_bus.h"
#include "arm_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* P015 -> IRQ13-sa (see file header comment for the evidence chain) */

#define RA_RW007_IRQMN            13

/* Free IELSR slot -> NVIC line (RA_IRQ_IELSR15 = RA_IRQ_FIRST + 15,
 * ra6m3_irq.h:63; SCI9/SCI3 chains occupy 0-7)
 */

#define RA_RW007_IELSR            15
#define RA_RW007_IRQN             RA_IRQ_IELSR15

/* ICU event routed into the slot (ra6m3_icu.h:58) */

#define RA_RW007_EVENT            EVENT_ICU_IRQ13

/* IRQCR sense: IRQMD[1:0] = 0 falling edge, 2 both edges (FSP
 * r_external_irq_api.h:54-57)
 */

#define RA_RW007_IRQCR_FALLING    0x00
#define RA_RW007_IRQCR_BOTH       0x02

/* RST hold time (ZP c :53-61, rw007_reset :108-152; design 4.2) */

#define RA_RW007_RESET_HOLD_MS    100

/* INT pin configs (raw PmnPFS value written by ra_configgpio).  Boot:
 * plain input (BSP rw007_stm32_port.c :56 pull-down equivalent; RA6M3
 * PFS has no pull-down); run: pull-up input like GPIO_RW007_INT
 * (ra6m3_pinmap.h:106, BSP :119).  ISEL (bit 14) routes the pin to IRQ13
 * (R7FA6M3AH.h:2284, ra6m3_pinmap.h:72).
 */

#define RA_RW007_INT_BOOT_CFG     ((gpio_pinset_t){ 0, 15, (R_PFS_ISEL) })
#define RA_RW007_INT_RUN_CFG      ((gpio_pinset_t){ 0, 15, (R_PFS_PCR | R_PFS_ISEL) })

/* Boot-mode strap pinsets: BOOT0 = SPI CLK (P311, HIGH), BOOT1 = SPI CS
 * (P308, LOW) at reset exit selects SPI mode (RT-Thread packages rw007
 * README: BOOT0/BOOT1 pins multiplexed with SPI CLK/CS).
 */

#define RA_RW007_SCK_STRAP_CFG    ((gpio_pinset_t){ 3, 11, (R_PFS_PDR | R_PFS_PODR) })
#define RA_RW007_CS_STRAP_CFG     ((gpio_pinset_t){ 3, 8, (R_PFS_PDR) })

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ra_rw007_bus_priv_s
{
  FAR struct spi_dev_s *spi;      /* SCI3 master interface */
  bool observe;                   /* Log INT edges through the boot wait */
  bool cs_asserted;               /* CS envelope held open (CS_HOLD) */
  uint32_t boot_ticks;            /* Systime at the boot reset pulse */
  uint8_t edges;                  /* Boot-phase edge count */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ra_rw007_attach(FAR struct rw007_bus_s *bus);
static int ra_rw007_int_enable(FAR struct rw007_bus_s *bus);
static void ra_rw007_int_disable(FAR struct rw007_bus_s *bus);
static int ra_rw007_int_level(FAR struct rw007_bus_s *bus);
static int ra_rw007_exchange(FAR struct rw007_bus_s *bus, FAR uint8_t *tx,
                             FAR uint8_t *rx, unsigned int len,
                             unsigned int flags);
static void ra_rw007_reset(FAR struct rw007_bus_s *bus);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct rw007_bus_ops_s g_ra_rw007_bus_ops =
{
  .attach      = ra_rw007_attach,
  .int_enable  = ra_rw007_int_enable,
  .int_disable = ra_rw007_int_disable,
  .int_level   = ra_rw007_int_level,
  .exchange    = ra_rw007_exchange,
  .reset       = ra_rw007_reset
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_rw007_isr
 *
 * Description:
 *   INT/BUSY irq handler: clear the ICU.IELSR IR flag, then forward to
 *   the core handler (ra_sci_serial.c:662 IR-clear pattern).  During the
 *   boot wait (priv->observe) the edges are logged as Q-1 evidence and
 *   not forwarded (the core polls int_level there).
 *
 ****************************************************************************/

static int ra_rw007_isr(int irq, FAR void *context, FAR void *arg)
{
  FAR struct rw007_bus_s *bus = (FAR struct rw007_bus_s *)arg;
  FAR struct ra_rw007_bus_priv_s *priv =
    (FAR struct ra_rw007_bus_priv_s *)bus->priv;

  ra_clear_ir(irq);

  if (priv->observe)
    {
      uint32_t ms = (uint32_t)
        TICK2MSEC(clock_systime_ticks() - priv->boot_ticks);

      priv->edges++;
      syslog(LOG_INFO, "rw007: IRQ13 edge %u at %u ms after reset (%s)\n",
             (unsigned int)priv->edges, (unsigned int)ms,
             ra_rw007_int_level(bus) ? "rising" : "falling");
      return OK;
    }

  bus->handler(bus->arg);
  return OK;
}

/****************************************************************************
 * Name: ra_rw007_reset_pulse
 *
 * Description:
 *   Reset pulse per the reference port (ZP c :109-152, hold
 *   RW007_RESET_HOLD_MS then release; R3-verified strap plan,
 *   ra6m3-notes.md R3-5k/R3-5n).  The BOOT0/BOOT1 pair (CLK/CS nets) is
 *   strapped through the hold and the reset-exit sampling window, then
 *   dropped to SPI idle (CS high, CLK peripheral).
 *
 ****************************************************************************/

static void ra_rw007_reset_pulse(FAR struct ra_rw007_bus_priv_s *priv)
{
  /* Boot-mode straps: BOOT0 = SPI CLK (P311, HIGH), BOOT1 = SPI CS
   * (P308, LOW) at reset exit selects SPI mode (RT-Thread packages rw007
   * README: BOOT0/BOOT1 pins multiplexed with SPI CLK/CS; the R3-verified
   * passing strap plan).
   */

  ra_configgpio(RA_RW007_SCK_STRAP_CFG);
  ra_configgpio(RA_RW007_CS_STRAP_CFG);

  ra_configgpio(GPIO_RW007_RST);
  ra_gpiowrite(GPIO_RW007_RST, false);
  up_mdelay(RA_RW007_RESET_HOLD_MS);
  ra_gpiowrite(GPIO_RW007_RST, true);

  priv->boot_ticks = clock_systime_ticks();

  up_mdelay(10);
  ra_configgpio(GPIO_RW007_CS);
  ra_gpiowrite(GPIO_RW007_CS, true);
  ra_configgpio(GPIO_SCI3_SCK);
}

/****************************************************************************
 * Name: ra_rw007_attach
 *
 * Description:
 *   Strap/boot/reset the module and configure the INT input (design 3.4;
 *   R3-verified sequence, ra6m3-notes.md R3-5n).  IRQ13 is attached in
 *   both-edge mode around the pulse: the INT falling edge at RST assert
 *   and the rising edge at module ready are logged (Q-1 hard evidence);
 *   int_enable() reconfigures falling-edge + pull-up for normal run.
 *
 ****************************************************************************/

static int ra_rw007_attach(FAR struct rw007_bus_s *bus)
{
  FAR struct ra_rw007_bus_priv_s *priv =
    (FAR struct ra_rw007_bus_priv_s *)bus->priv;

  /* INT plain input through reset + boot wait (pull-down equivalent,
   * rw007_stm32_port.c :56) + ISEL to IRQ13.
   */

  ra_configgpio(RA_RW007_INT_BOOT_CFG);

  /* IRQ13 route: gate the IELSR slot off while writing IRQCR (FSP
   * r_icu.c:145-148), both-edge sense, then route EVENT_ICU_IRQ13.
   */

  putreg32(0, R_ICU_IELSR(RA_RW007_IELSR));
  putreg8(RA_RW007_IRQCR_BOTH, R_ICU_IRQCR(RA_RW007_IRQMN));
  putreg32(RA_RW007_EVENT, R_ICU_IELSR(RA_RW007_IELSR));

  priv->observe = true;
  priv->edges = 0;
  ra_clear_ir(RA_RW007_IRQN);
  irq_attach(RA_RW007_IRQN, ra_rw007_isr, bus);
  up_enable_irq(RA_RW007_IRQN);

  ra_rw007_reset_pulse(priv);
  return OK;
}

/****************************************************************************
 * Name: ra_rw007_int_enable
 *
 * Description:
 *   INT to pull-up input (BSP rw007_stm32_port.c :119) and
 *   the falling-edge irq for normal operation (module pulls INT low to
 *   announce a slave event).
 *
 ****************************************************************************/

static int ra_rw007_int_enable(FAR struct rw007_bus_s *bus)
{
  FAR struct ra_rw007_bus_priv_s *priv =
    (FAR struct ra_rw007_bus_priv_s *)bus->priv;

  priv->observe = false;

  putreg32(0, R_ICU_IELSR(RA_RW007_IELSR));
  putreg8(RA_RW007_IRQCR_FALLING, R_ICU_IRQCR(RA_RW007_IRQMN));
  putreg32(RA_RW007_EVENT, R_ICU_IELSR(RA_RW007_IELSR));

  ra_configgpio(RA_RW007_INT_RUN_CFG);
  ra_clear_ir(RA_RW007_IRQN);
  up_enable_irq(RA_RW007_IRQN);
  return OK;
}

/****************************************************************************
 * Name: ra_rw007_int_disable
 *
 ****************************************************************************/

static void ra_rw007_int_disable(FAR struct rw007_bus_s *bus)
{
  up_disable_irq(RA_RW007_IRQN);
}

/****************************************************************************
 * Name: ra_rw007_int_level
 *
 * Description:
 *   P015 (INT/BUSY) level via PmnPFS.PIDR bit1 (R3-verified read path;
 *   PIDR is bit 1 of the PFS word).
 *
 ****************************************************************************/

static int ra_rw007_int_level(FAR struct rw007_bus_s *bus)
{
  return (getreg32(R_PFS(0, 15)) >> 1) & 1;
}

/****************************************************************************
 * Name: ra_rw007_exchange
 *
 * Description:
 *   Full-duplex bytes over the SCI3 master inside CS envelopes (design
 *   3.4; R3-verified envelope shape).  The 1 ms CS settle per edge is
 *   inside the driver's select (ra_sci_spi.c:411-436).  flags: CS_AUTO =
 *   one full envelope, CS_HOLD = open the envelope and keep it (the
 *   next CS_AUTO call transfers inside it and closes), CS_RELEASE =
 *   close a held envelope without a transfer (retry/error paths).
 *
 ****************************************************************************/

static int ra_rw007_exchange(FAR struct rw007_bus_s *bus, FAR uint8_t *tx,
                             FAR uint8_t *rx, unsigned int len,
                             unsigned int flags)
{
  FAR struct ra_rw007_bus_priv_s *priv =
    (FAR struct ra_rw007_bus_priv_s *)bus->priv;
  int ret;

  if (flags == RW007_BUS_CS_RELEASE)
    {
      if (priv->cs_asserted)
        {
          SPI_SELECT(priv->spi, 0, false);
          priv->cs_asserted = false;
        }

      return OK;
    }

  SPI_LOCK(priv->spi, true);

  if (!priv->cs_asserted)
    {
      SPI_SELECT(priv->spi, 0, true);
      priv->cs_asserted = true;
    }

  ret = SPI_EXCHANGE(priv->spi, tx, rx, len);

  if (flags != RW007_BUS_CS_HOLD)
    {
      SPI_SELECT(priv->spi, 0, false);
      priv->cs_asserted = false;
    }

  SPI_LOCK(priv->spi, false);
  return ret;
}

/****************************************************************************
 * Name: ra_rw007_reset
 *
 * Description:
 *   RST pulse (design 3.4 reset op; the recovery caller re-runs the boot
 *   wait afterwards).
 *
 ****************************************************************************/

static void ra_rw007_reset(FAR struct rw007_bus_s *bus)
{
  FAR struct ra_rw007_bus_priv_s *priv =
    (FAR struct ra_rw007_bus_priv_s *)bus->priv;

  ra_rw007_reset_pulse(priv);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_rw007_bus_init
 *
 * Description:
 *   Create the RW007 bus instance over the SCI3 clock-sync SPI master and
 *   the EIC IRQ (P015 / IRQ13).  The returned instance is passed to
 *   rw007_register().
 *
 * Returned Value:
 *   The bus instance on success; NULL on failure.
 *
 ****************************************************************************/

FAR struct rw007_bus_s *ra_rw007_bus_init(void)
{
  FAR struct rw007_bus_s *bus;
  FAR struct ra_rw007_bus_priv_s *priv;

  bus = kmm_zalloc(sizeof(struct rw007_bus_s));
  priv = kmm_zalloc(sizeof(struct ra_rw007_bus_priv_s));
  if (bus == NULL || priv == NULL)
    {
      kmm_free(bus);
      kmm_free(priv);
      return NULL;
    }

  /* CS and the SCI3 pads are configured by ra_sci_spi_register().
   */

  priv->spi = ra_sci_spi_register(3);
  if (priv->spi == NULL)
    {
      kmm_free(bus);
      kmm_free(priv);
      return NULL;
    }

  bus->ops = &g_ra_rw007_bus_ops;
  bus->priv = priv;
  return bus;
}
