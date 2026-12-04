/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_dmac.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_DMAC_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_DMAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RA6M3 DMAC: 8 channels, register windows R_DMAC0_BASE..R_DMAC7_BASE are
 * 0x40005000 + 0x40*n (ra6m3_memorymap.h; CMSIS R_DMAC0_Type, size 0x34).
 * Activation rides ICU.DELSR[8] at 0x40006280 (ICU base + 0x280,
 * ra_icu.h R_ICU_DELSR; BSP_FEATURE_DMAC_HAS_DELSR=0, bsp_feature.h:234,
 * so the R_DMA.DELSR alias inside the common block is absent on this
 * family).  Repeat-block mode is not implemented by this IP
 * (BSP_FEATURE_DMAC_HAS_REPEAT_BLOCK_MODE=0, bsp_feature.h:236).
 * Module stop: DMAC and DTC share MSTPCRA bit 22 (bsp_module_stop.h
 * BSP_MSTP_BIT_FSP_IP_DMAC/DTC); see ra6m3_mstp.h.
 */

#define RA6M3_DMAC_CHANNELS       8

/* Common DMAC block (R_DMA): DMAST master enable @ +0 */

#define RA6M3_DMAC_DMA_BASE       0x40005200UL

/* ICU.DELSR[0]: activation source for channel 0; channel n at +4*n */

#define RA6M3_DMAC_DELSR_BASE     0x40006280UL

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_DMAC_H */
