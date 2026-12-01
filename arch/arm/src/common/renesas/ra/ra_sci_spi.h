/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_sci_spi.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SCI_SPI_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SCI_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/spi/spi.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SCI3 SPI master wiring (PFS function select; pmr set = peripheral mode).
 * Boards may override these from board.h by pre-defining the macros.
 * Default matches the rtt_hmi board: SCK3 = P311, MISO3 = P309,
 * MOSI3 = P310.
 */

#ifndef GPIO_SCI3_SCK
#  define GPIO_SCI3_SCK   (gpio_pinset_t){ 3, 11, (PFS_PSEL_SCI3 | R_PFS_PMR) }
#endif

#ifndef GPIO_SCI3_MISO
#  define GPIO_SCI3_MISO  (gpio_pinset_t){ 3, 9,  (PFS_PSEL_SCI3 | R_PFS_PMR) }
#endif

#ifndef GPIO_SCI3_MOSI
#  define GPIO_SCI3_MOSI  (gpio_pinset_t){ 3, 10, (PFS_PSEL_SCI3 | R_PFS_PMR) }
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: ra_sci_spi_register
 *
 * Description:
 *   Initialize the SCI channel in clock-synchronous (SPI master) mode and
 *   return an SPI interface instance.
 *
 * Input Parameters:
 *   bus - SCI channel number (only SCI3 is supported).
 *
 * Returned Value:
 *   A pointer to the SPI interface on success; NULL on failure.
 *
 ****************************************************************************/

FAR struct spi_dev_s *ra_sci_spi_register(int bus);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_SCI_SPI_H */
