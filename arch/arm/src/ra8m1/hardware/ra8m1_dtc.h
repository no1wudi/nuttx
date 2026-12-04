/****************************************************************************
 * arch/arm/src/ra8m1/hardware/ra8m1_dtc.h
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

#ifndef __ARCH_ARM_SRC_RA8M1_HARDWARE_RA8M1_DTC_H
#define __ARCH_ARM_SRC_RA8M1_HARDWARE_RA8M1_DTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra8m1_memorymap.h"

/* Family-neutral DTC register offsets and bitfields */

#include "hardware/ra_dtc.h"

/****************************************************************************
 * Pre-Processor Definitions
 ****************************************************************************/

/* RA8M1 DTC family facts: the DTC block sits at R_DTC_BASE
 * (ra8m1_memorymap.h) and the TrustZone image adds the secure vector-base
 * alias at R_DTC_DTCVBR_SEC_OFFSET.  96 IELSR slots carry DTC activation
 * (R_ICU_IELSR_SIZE in hardware/ra8m1_icu.h); DMAC and DTC share the
 * MSTPCRA.MSTPA22 module stop (hardware/ra8m1_mstp.h).
 */

#define RA8M1_DTC_NSLOTS                   96

#endif /* __ARCH_ARM_SRC_RA8M1_HARDWARE_RA8M1_DTC_H */
