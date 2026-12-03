/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/rtt_hmi.h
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

#ifndef __BOARDS_ARM_RA6M3_RTT_HMI_SRC_H
#define __BOARDS_ARM_RA6M3_RTT_HMI_SRC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: rtt_hmi_bringup
 *
 * Description:
 *   Perform one-time, board-specific initialization.
 *
 ****************************************************************************/

int rtt_hmi_bringup(void);

/****************************************************************************
 * Name: rtt_hmi_touch_init
 *
 * Description:
 *   Initialize the GT911 touch panel (bit-bang I2C bus + /dev/input0).
 *
 ****************************************************************************/

#if defined(CONFIG_INPUT_GT9XX)
int rtt_hmi_touch_init(void);
#endif

/****************************************************************************
 * Name: rtt_hmi_pwm_setup
 *
 * Description:
 *   Initialize PWM and register the PWM device (/dev/pwm0), then start
 *   the LCD backlight at the board default frequency and duty.
 *
 ****************************************************************************/

#if defined(CONFIG_PWM) && defined(CONFIG_RA_PWM)
int rtt_hmi_pwm_setup(void);
#endif

#endif /* __ASSEMBLY */
#endif /* __BOARDS_ARM_RA6M3_RTT_HMI_SRC_H */
