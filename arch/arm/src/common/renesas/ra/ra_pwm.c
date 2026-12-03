/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_pwm.c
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

/* GPT PWM lower half driver, shared by the RA families.  Everything that
 * differs per family (channel count, register bases, module-stop bits,
 * GTIOC pin rows, counter clock, prescaler ladder) is data in one
 * g_ra_gpt_family table, assembled below from the family hardware headers.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <inttypes.h>
#include <errno.h>

#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/timers/pwm.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "ra_gpio.h"
#include "ra_pwm.h"
#include "hardware/ra_gpt.h"
#include "hardware/ra_mstp.h"
#include "hardware/ra_system.h"

#ifdef CONFIG_RA6M3_FAMILY
#  include "hardware/ra6m3_gpt.h"
#endif

#ifdef CONFIG_RA_PWM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_RA6M3_FAMILY
#  define RA_GPT_CHANNELS   RA6M3_GPT_CHANNELS
#  define RA_GPT_COUNTER32  RA6M3_GPT_COUNTER32_MASK
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure represents the state of one PWM timer */

struct ra_pwmtimer_s
{
  const struct pwm_ops_s *ops;          /* PWM operations */
  uint8_t                 channel;      /* GPT channel number */
  uint32_t                base;         /* Base address of GPT registers */
  uint32_t                mstp_mask;    /* Module stop bit */
  uint32_t                pclk;         /* Counter clock frequency */
  bool                    counter32;    /* True: 32-bit counter */
  uint32_t                frequency;    /* Current frequency setting */
  uint32_t                duty;         /* Current duty cycle setting */
  gpio_pinset_t           gtioa;        /* GTIOCA pin configuration */
  gpio_pinset_t           gtiob;        /* GTIOCB pin configuration */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pwm_setup(struct pwm_lowerhalf_s *dev);
static int pwm_shutdown(struct pwm_lowerhalf_s *dev);
static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info);
static int pwm_stop(struct pwm_lowerhalf_s *dev);
static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg);
#ifdef CONFIG_DEBUG_PWM_INFO
static void pwm_dumpregs(struct pwm_lowerhalf_s *dev,
                         const char *msg);
#else
#  define pwm_dumpregs(priv,msg)
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* PWM operations */

static const struct pwm_ops_s g_pwmops =
{
  .setup      = pwm_setup,
  .shutdown   = pwm_shutdown,
  .start      = pwm_start,
  .stop       = pwm_stop,
  .ioctl      = pwm_ioctl
};

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table.  Prescaler: GTCR.TPCS = PCLKD/(4^code), codes 0-5
 * (FSP gpt_clock_frequency_get, r_gpt.c:1703-1722).  Counter clock:
 * PCLKD (board.h).  Only routed GTIOC pads have pin rows; every other
 * row is the RA_GPT_PIN_NONE sentinel.
 */

static const uint32_t g_ra6m3_gpt_bases[RA6M3_GPT_CHANNELS] =
{
  R_GPT0_BASE,  R_GPT1_BASE,  R_GPT2_BASE,  R_GPT3_BASE,
  R_GPT4_BASE,  R_GPT5_BASE,  R_GPT6_BASE,  R_GPT7_BASE,
  R_GPT8_BASE,  R_GPT9_BASE,  R_GPT10_BASE, R_GPT11_BASE,
  R_GPT12_BASE, R_GPT13_BASE
};

static const uint32_t g_ra6m3_gpt_mstp[RA6M3_GPT_CHANNELS] =
{
  R_MSTP_MSTPCRD_GPT0_7,  R_MSTP_MSTPCRD_GPT0_7,
  R_MSTP_MSTPCRD_GPT0_7,  R_MSTP_MSTPCRD_GPT0_7,
  R_MSTP_MSTPCRD_GPT0_7,  R_MSTP_MSTPCRD_GPT0_7,
  R_MSTP_MSTPCRD_GPT0_7,  R_MSTP_MSTPCRD_GPT0_7,
  R_MSTP_MSTPCRD_GPT8_13, R_MSTP_MSTPCRD_GPT8_13,
  R_MSTP_MSTPCRD_GPT8_13, R_MSTP_MSTPCRD_GPT8_13,
  R_MSTP_MSTPCRD_GPT8_13, R_MSTP_MSTPCRD_GPT8_13
};

/* RA6M3 GTIOC pin rows.  Row 5 is the only routed pad: GTIOC5B = P100. */

static const struct ra_gpt_pins_s g_ra6m3_gpt_pins[RA6M3_GPT_CHANNELS] =
{
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {
#  ifdef CONFIG_RA_GPT5_OUTPUTB
    RA_GPT_PIN_NONE, GPIO_GPT5_GTIOCB
#  else
    RA_GPT_PIN_NONE, RA_GPT_PIN_NONE
#  endif
  },
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE},
  {RA_GPT_PIN_NONE, RA_GPT_PIN_NONE}
};

static const struct ra_gpt_div_s g_ra6m3_gpt_divs[] =
{
  {   1, R_GPT_GTCR_TPCS_DIV1    },
  {   4, R_GPT_GTCR_TPCS_DIV4    },
  {  16, R_GPT_GTCR_TPCS_DIV16   },
  {  64, R_GPT_GTCR_TPCS_DIV64   },
  { 256, R_GPT_GTCR_TPCS_DIV256  },
  {1024, R_GPT_GTCR_TPCS_DIV1024 },
  {   0, 0                       }
};

static const struct ra_gpt_family_s g_ra_gpt_family =
{
  .nchannels  = RA6M3_GPT_CHANNELS,
  .counter32  = RA6M3_GPT_COUNTER32_MASK,
  .pclk       = RA_PCKD_FREQUENCY,
  .mstp_reg   = R_MSTP_MSTPCRD,
  .mstp_masks = g_ra6m3_gpt_mstp,
  .bases      = g_ra6m3_gpt_bases,
  .pins       = g_ra6m3_gpt_pins,
  .divs       = g_ra6m3_gpt_divs
};

#endif /* CONFIG_RA6M3_FAMILY */

/* One state struct per GPT channel; ra_pwminitialize() fills it from the
 * family table.
 */

static struct ra_pwmtimer_s g_pwmdev[RA_GPT_CHANNELS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pwm_getreg
 *
 * Description:
 *   Read the value of a PWM timer register
 *
 * Input Parameters:
 *   priv - A reference to the PWM timer state structure
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   The current contents of the specified register
 *
 ****************************************************************************/

static uint32_t pwm_getreg(struct ra_pwmtimer_s *priv, uint32_t offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: pwm_putreg
 *
 * Description:
 *   Write a value to a PWM timer register
 *
 * Input Parameters:
 *   priv - A reference to the PWM timer state structure
 *   offset - The offset to the register to write
 *   value - The value to write to the register
 *
 ****************************************************************************/

static void pwm_putreg(struct ra_pwmtimer_s *priv, uint32_t offset,
                       uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: pwm_dumpregs
 *
 * Description:
 *   Dump all timer registers.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_PWM_INFO
static void pwm_dumpregs(struct pwm_lowerhalf_s *dev, const char *msg)
{
  struct ra_pwmtimer_s *priv = (struct ra_pwmtimer_s *)dev;

  pwminfo("PWM: %s\n", msg);
  pwminfo("   GTCR: %08" PRIx32 "\n",
          pwm_getreg(priv, R_GPT_GTCR_OFFSET));
  pwminfo("   GTIOR: %08" PRIx32 "\n",
          pwm_getreg(priv, R_GPT_GTIOR_OFFSET));
  pwminfo("   GTPR: %08" PRIx32 "\n",
          pwm_getreg(priv, R_GPT_GTPR_OFFSET));
  pwminfo("   GTCCRA: %08" PRIx32 "\n",
          pwm_getreg(priv, R_GPT_GTCCRA_OFFSET));
  pwminfo("   GTCCRB: %08" PRIx32 "\n",
          pwm_getreg(priv, R_GPT_GTCCRB_OFFSET));
}
#endif

/****************************************************************************
 * Name: pwm_module_start
 *
 * Description:
 *   Release the GPT channel from module stop (MSTP), guarded by the PRCR
 *   write key.
 *
 ****************************************************************************/

static void pwm_module_start(struct ra_pwmtimer_s *priv)
{
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE | R_SYSTEM_PRCR_PRC1, R_SYSTEM_PRCR);
  modifyreg32(g_ra_gpt_family.mstp_reg, priv->mstp_mask, 0);
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE, R_SYSTEM_PRCR);
}

/****************************************************************************
 * Name: pwm_module_stop
 *
 * Description:
 *   Re-enter module stop for the GPT channel, guarded by the PRCR write
 *   key.
 *
 ****************************************************************************/

static void pwm_module_stop(struct ra_pwmtimer_s *priv)
{
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE | R_SYSTEM_PRCR_PRC1, R_SYSTEM_PRCR);
  modifyreg32(g_ra_gpt_family.mstp_reg, 0, priv->mstp_mask);
  putreg16(R_SYSTEM_PRCR_PRKEY_VALUE, R_SYSTEM_PRCR);
}

/****************************************************************************
 * Name: pwm_setup
 *
 * Description:
 *   This method is called when the driver is opened. The lower half driver
 *   should configure and initialize the device so that it is ready for use.
 *   It should not, however, output pulses until the start method is called.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pwm_setup(struct pwm_lowerhalf_s *dev)
{
  struct ra_pwmtimer_s *priv = (struct ra_pwmtimer_s *)dev;
  uint32_t regval;

  /* Enable clock to the GPT module */

  pwm_module_start(priv);

  /* Unlock the register writes: the GTWP key code; FSP writes the key
   * before every register touch (r_gpt.c:44 and 1213-1225)
   */

  pwm_putreg(priv, R_GPT_GTWP_OFFSET, R_GPT_GTWP_PRKEY);

  /* Reset the timer, then select saw-wave PWM mode with the counter
   * stopped
   */

  pwm_putreg(priv, R_GPT_GTCR_OFFSET, 0);
  regval = R_GPT_GTCR_MD_MOD0;
  pwm_putreg(priv, R_GPT_GTCR_OFFSET, regval);

  /* Set default frequency and duty cycle */

  priv->frequency = 0;
  priv->duty = 0;

  /* Configure selected PWM pins */

  regval = pwm_getreg(priv, R_GPT_GTIOR_OFFSET);
  if (priv->gtioa.port != PORT_INVALID)
    {
      regval &= ~R_GPT_GTIOR_GTIOA_MASK;
      regval |= (R_GPT_GTIOR_GTIOA_SET25 | R_GPT_GTIOR_OAE);
      ra_configgpio(priv->gtioa);
    }

  if (priv->gtiob.port != PORT_INVALID)
    {
      regval &= ~R_GPT_GTIOR_GTIOB_MASK;
      regval |= (R_GPT_GTIOR_GTIOB_SET25 | R_GPT_GTIOR_OBE);
      ra_configgpio(priv->gtiob);
    }

  pwm_putreg(priv, R_GPT_GTIOR_OFFSET, regval);

  pwm_dumpregs(dev, "After setup");
  return OK;
}

/****************************************************************************
 * Name: pwm_shutdown
 *
 * Description:
 *   This method is called when the driver is closed. The lower half driver
 *   stop pulsed output, free any resources, disable the timer hardware, and
 *   put the system into the lowest possible power usage state
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pwm_shutdown(struct pwm_lowerhalf_s *dev)
{
  struct ra_pwmtimer_s *priv = (struct ra_pwmtimer_s *)dev;

  /* Stop the timer */

  pwm_putreg(priv, R_GPT_GTCR_OFFSET, 0);

  /* Disable the output */

  pwm_putreg(priv, R_GPT_GTIOR_OFFSET, 0);

  /* Disable clock to the GPT module */

  pwm_module_stop(priv);
  pwm_dumpregs(dev, "After shutdown");
  return OK;
}

/****************************************************************************
 * Name: pwm_start
 *
 * Description:
 *   Start the pulsed output with the given frequency and duty cycle. This
 *   method is called after setup() when the PWM device is opened. This
 *   method is called after stop() when a new pulse train is started.
 *
 * Input Parameters:
 *   dev  - A reference to the lower half PWM driver state structure
 *   info - A reference to the characteristics of the pulsed output
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info)
{
  struct ra_pwmtimer_s *priv = (struct ra_pwmtimer_s *)dev;
  uint64_t duty64;
  uint32_t period;
  uint32_t duty;
  uint32_t regval;
  uint16_t div;
  int i;

  /* Reject a zero frequency early */

  if (info->frequency == 0)
    {
      return -EINVAL;
    }

  /* Calculate the period register value */

  period = priv->pclk / info->frequency;
  if (period < 2 || period > UINT32_MAX)
    {
      return -EINVAL;
    }

  /* 16-bit counters need a prescaler for long periods */

  div = 1;
  if (period > UINT16_MAX && !priv->counter32)
    {
      for (i = 0; g_ra_gpt_family.divs[i].div != 0; i++)
        {
          period = priv->pclk / g_ra_gpt_family.divs[i].div /
                   info->frequency;
          if (period <= UINT16_MAX)
            {
              div = g_ra_gpt_family.divs[i].div;
              break;
            }
        }

      if (div == 1)
        {
          return -EINVAL;
        }

      /* Set the prescaler */

      regval = pwm_getreg(priv, R_GPT_GTCR_OFFSET);
      regval &= ~R_GPT_GTCR_TPCS_MASK;
      regval |= g_ra_gpt_family.divs[i].tpcs;
      pwm_putreg(priv, R_GPT_GTCR_OFFSET, regval);
    }

  /* Scale the 16-bit duty (0..65535) to the period, rounded.  64-bit
   * intermediate: 32-bit counters reach periods where the 32-bit hi/lo
   * split overflows.
   */

  duty64 = (((uint64_t)period * info->channels[0].duty) + 32768u) >> 16;
  duty = (uint32_t)duty64;
  if (duty >= period)
    {
      duty = period - 1;
    }

  /* Save the frequency and duty cycle settings */

  priv->frequency = info->frequency;
  priv->duty = info->channels[0].duty;

  /* Stop the timer and wait for the stop to take effect: CST clears
   * synchronously to the count clock (ra8m1/ra_gpt.c:351-358)
   */

  regval = pwm_getreg(priv, R_GPT_GTCR_OFFSET);
  regval &= ~R_GPT_GTCR_CST;
  pwm_putreg(priv, R_GPT_GTCR_OFFSET, regval);
  while ((pwm_getreg(priv, R_GPT_GTCR_OFFSET) & R_GPT_GTCR_CST) != 0)
    {
    }

  /* Set the period and duty cycle.  GTCCRx = duty - 1 counts the high
   * time of the saw wave (FSP convention); the 0% case cannot use that
   * shape, so compare match at count 0 holds the pin at its initial
   * level for the whole cycle instead.
   */

  pwm_putreg(priv, R_GPT_GTPR_OFFSET, period);
  regval = pwm_getreg(priv, R_GPT_GTIOR_OFFSET);
  if (regval & R_GPT_GTIOR_OAE)
    {
      pwm_putreg(priv, R_GPT_GTCCRA_OFFSET, duty > 0 ? duty - 1 : 0);
    }

  if (regval & R_GPT_GTIOR_OBE)
    {
      pwm_putreg(priv, R_GPT_GTCCRB_OFFSET, duty > 0 ? duty - 1 : 0);
    }

  /* Start the timer */

  regval = pwm_getreg(priv, R_GPT_GTCR_OFFSET);
  regval |= R_GPT_GTCR_CST;
  pwm_putreg(priv, R_GPT_GTCR_OFFSET, regval);
  pwm_dumpregs(dev, "After start");
  return OK;
}

/****************************************************************************
 * Name: pwm_stop
 *
 * Description:
 *   Stop the pulsed output and reset the timer resources. This method is
 *   called when the PWM device is closed. This method is also called when a
 *   new PWM output is started to stop the previous output before starting
 *   the new one.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pwm_stop(struct pwm_lowerhalf_s *dev)
{
  struct ra_pwmtimer_s *priv = (struct ra_pwmtimer_s *)dev;
  uint32_t regval;

  /* Stop the timer and wait for the stop to take effect */

  regval = pwm_getreg(priv, R_GPT_GTCR_OFFSET);
  regval &= ~R_GPT_GTCR_CST;
  pwm_putreg(priv, R_GPT_GTCR_OFFSET, regval);
  while ((pwm_getreg(priv, R_GPT_GTCR_OFFSET) & R_GPT_GTCR_CST) != 0)
    {
    }

  pwm_dumpregs(dev, "After stop");
  return OK;
}

/****************************************************************************
 * Name: pwm_ioctl
 *
 * Description:
 *   Lower-half logic may support platform-specific ioctl commands
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *   cmd - The ioctl command
 *   arg - The argument accompanying the ioctl command
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg)
{
  /* No ioctl commands supported */

  pwm_dumpregs(dev, "After ioctl");
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_pwminitialize
 *
 * Description:
 *   Initialize one PWM channel for use with the upper_level PWM driver.
 *
 * Input Parameters:
 *   channel - A number identifying the PWM channel use.
 *
 * Returned Value:
 *   On success, a pointer to the RA PWM lower half driver is returned.
 *   NULL is returned on any failure.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *ra_pwminitialize(int channel)
{
  struct ra_pwmtimer_s *priv;
  const struct ra_gpt_pins_s *pins;

  if (channel < 0 || channel >= g_ra_gpt_family.nchannels)
    {
      pwmerr("ERROR: No such PWM channel: %d\n", channel);
      return NULL;
    }

  priv = &g_pwmdev[channel];
  priv->ops       = &g_pwmops;
  priv->channel   = channel;
  priv->base      = g_ra_gpt_family.bases[channel];
  priv->mstp_mask = g_ra_gpt_family.mstp_masks[channel];
  priv->pclk      = g_ra_gpt_family.pclk;
  priv->counter32 = (g_ra_gpt_family.counter32 &
                     (1u << channel)) != 0;

  /* Pin rows: policy (CONFIG_RA_GPTx_OUTPUTA/B) picks the pad, the family
   * table supplies the pinset; a disabled output or an unrouted pad stays
   * at the RA_GPT_PIN_NONE sentinel.
   */

  pins = &g_ra_gpt_family.pins[channel];

  /* The table row already merged policy with data: outputs not enabled
   * with CONFIG_RA_GPTx_OUTPUTA/B, and pads without a family pin row,
   * are the RA_GPT_PIN_NONE sentinel (pwm_setup skips them).
   */

  priv->gtioa = pins->a;
  priv->gtiob = pins->b;

  return (struct pwm_lowerhalf_s *)priv;
}
#endif /* CONFIG_RA_PWM */
