/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_sdhi.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_SDHI_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_SDHI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RA6M3 SDHI: 2 channels (R_SDHI0 @ 0x40062000, R_SDHI1 @ 0x40062400,
 * ra6m3_memorymap.h:98-99; FSP BSP_FEATURE_SDHI_VALID_CHANNEL_MASK = 0x03,
 * bsp_feature.h:525).  Both instance pointers share the R_SDHI0_Type
 * layout (R7FA6M3AH.h:20537-20538).  Module stop: MSTPCRC bit = 1<<(12 -
 * channel), SDHI0 = bit 12, SDHI1 = bit 11 (FSP bsp_module_stop.h:305-307,
 * R_BSP_MODULE_START(FSP_IP_SDHIMMC, channel)).  Functional clock: PCLKA
 * (FSP BSP_FEATURE_SDHI_CLOCK = FSP_PRIV_CLOCK_PCLKA, bsp_feature.h:521);
 * smallest fixed divisor is /2 (BSP_FEATURE_SDHI_MIN_CLOCK_DIVISION_SHIFT
 * = 1, bsp_feature.h:523; the 0xFF no-divider setting is unusable).
 */

#define RA6M3_SDHI_CHANNELS       2
#define RA6M3_SDHI_VALID_MASK     0x03UL

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_SDHI_H */
