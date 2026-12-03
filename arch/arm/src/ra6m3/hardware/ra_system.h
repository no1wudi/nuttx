/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra_system.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <arch/ra6m3/chip.h>
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define R_SYSTEM_PRCR_OFFSET              0x03fe  /* Protect Register (16-bits) */

/* Register Addresses *******************************************************/

#  define R_SYSTEM_PRCR                   (R_SYSTEM_BASE + R_SYSTEM_PRCR_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* Protect Register (16-bits) */

#define R_SYSTEM_PRCR_PRKEY_SHIFT         (8)       /* 100: PRC Key Code */
#define R_SYSTEM_PRCR_PRKEY_MASK          (0xff)
#define R_SYSTEM_PRCR_PRKEY_VALUE         (0xA5)
#define R_SYSTEM_PRCR_PRC3                (1 <<  3) /* 08: Protect Bit 3 */
#define R_SYSTEM_PRCR_PRC1                (1 <<  1) /* 02: Protect Bit 1 */
#define R_SYSTEM_PRCR_PRC0                (1 <<  0) /* 01: Protect Bit 0 */

/* Common-driver aliases (batch-A ra_gpio.h precedent): the hoisted
 * ra_iic.c unlocks PRCR by the ra8m1 register name; ra6m3 has the same
 * bit layout at its own single PRCR address.
 */

#define R_SYSTEM_PRCR_S                   (R_SYSTEM_PRCR)
#define R_SYSTEM_PRCR_S_PRKEY_V0XA5       (R_SYSTEM_PRCR_PRKEY_VALUE << R_SYSTEM_PRCR_PRKEY_SHIFT)
#define R_SYSTEM_PRCR_S_PRC1              (R_SYSTEM_PRCR_PRC1)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H */
