/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_gpt.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GPT_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GPT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RA6M3 GPT: 14 channels, all with a 32-bit counter (FSP
 * BSP_FEATURE_GPT_32BIT_CHANNEL_MASK = 0x3fff, bsp_feature.h:313; all 14
 * instance pointers share one R_GPT0_Type).  Register windows R_GPT0_BASE..
 * R_GPT13_BASE are 0x100 apart (ra6m3_memorymap.h).  Module stop: GPT0-7
 * share MSTPCRD bit 5, GPT8-13 bit 6 (ra6m3_mstp.h; FSP bsp_module_stop.h
 * 75-82).  Counter clock: PCLKD.
 */

#define RA6M3_GPT_CHANNELS         14
#define RA6M3_GPT_COUNTER32_MASK   0x3fffUL

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_GPT_H */
