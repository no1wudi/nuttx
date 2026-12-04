/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_sdio.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SDIO_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SDIO_H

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
 * Name: ra_sdio_initialize
 *
 * Description:
 *   Initialize one SDHI channel for use with the upper-level MMC/SD driver.
 *   The channel must have been reserved for SDIO with CONFIG_RA_SDHIx.
 *
 * Input Parameters:
 *   channel - A number identifying the SDHI channel to use.
 *
 * Returned Value:
 *   On success, a pointer to the RA SDIO device interface is returned.
 *   NULL is returned on any failure.
 *
 ****************************************************************************/

FAR struct sdio_dev_s *ra_sdio_initialize(int channel);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SDIO_H */
