/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_usbdev.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_USBDEV_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_USBDEV_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: ra_usbdev_initialize
 *
 * Description:
 *   Initialize the USBFS device controller: release the module stop, gate
 *   the 48 MHz UCLK into the module (SYSCFG.SCKE), select device mode and
 *   enable the USB operation, set up the control pipe and route the
 *   INTSTS0 (and optional resume) event through the pinned IELSR slots
 *   with the ISR attached but the NVIC lines masked.  The D+ pull-up
 *   stays down: the bus attach happens only when the class driver calls
 *   the pullup op (DEV_CONNECT).  Idempotent: later calls are no-ops.
 *   Class drivers register through usbdev_register() afterwards.
 *
 * Input Parameters:
 *   controller - The USBFS controller instance (only 0 exists so far).
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_USBDEV
int ra_usbdev_initialize(int controller);
#endif

/* arm_initialize() calls these when CONFIG_USBDEV is on
 * (common/arm_internal.h); imxrt/rx65n provide the same pair.
 */

#ifdef CONFIG_USBDEV
void arm_usbinitialize(void);
void arm_usbuninitialize(void);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_USBDEV_H */
