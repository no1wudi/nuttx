/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/ra6m3_pwm.c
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

/* LCD backlight PWM: register the GPT5 lower half at /dev/pwm0 (the
 * apps/examples/pwm builtin can re-program it), then start it right away
 * with the BOARD_LCD_BL_* defaults so the panel is usable without any
 * user action.  Set-and-forget, like the reference project's drv_lcd.c.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <string.h>
#include <errno.h>

#include <nuttx/debug.h>

#include <nuttx/timers/pwm.h>

#include <arch/board/board.h>

#include "ra_pwm.h"

#if defined(CONFIG_PWM) && defined(CONFIG_RA_PWM)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rtt_hmi_pwm_setup
 *
 * Description:
 *   Initialize PWM and register the PWM device, then start the backlight
 *   at the board default frequency and duty.
 *
 ****************************************************************************/

int rtt_hmi_pwm_setup(void)
{
  static bool initialized = false;
  struct pwm_lowerhalf_s *pwm;
  struct pwm_info_s info;
  int ret;

  /* Have we already initialized? */

  if (!initialized)
    {
      /* Call ra_pwminitialize() to get an instance of the PWM interface */

      pwm = ra_pwminitialize(CONFIG_RTT_HMI_PWM_CHANNEL);
      if (pwm == NULL)
        {
          _err("ERROR: Failed to get the RA PWM lower half\n");
          return -ENODEV;
        }

      /* Register the PWM driver at "/dev/pwm0" */

      ret = pwm_register("/dev/pwm0", pwm);
      if (ret < 0)
        {
          pwmerr("ERROR: pwm_register failed: %d\n", ret);
          return ret;
        }

      /* Start the backlight: one output on channel 0 at the board
       * defaults (100 kHz / 70%)
       */

      memset(&info, 0, sizeof(info));
      info.frequency = BOARD_LCD_BL_FREQUENCY;
      info.channels[0].channel = 1;
      info.channels[0].duty = BOARD_LCD_BL_DUTY;
#if CONFIG_PWM_NCHANNELS > 1
      info.channels[1].channel = -1;
#endif

      ret = pwm->ops->setup(pwm);
      if (ret >= 0)
        {
          ret = pwm->ops->start(pwm, &info);
        }

      if (ret < 0)
        {
          pwmerr("ERROR: backlight start failed: %d\n", ret);
          return ret;
        }

      /* Now we are initialized */

      initialized = true;
    }

  return OK;
}

#endif /* CONFIG_PWM && CONFIG_RA_PWM */
