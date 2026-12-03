/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_glcdc.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_GLCDC_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_GLCDC_H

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
 * Name: ra_glcdc_initialize
 *
 * Description:
 *   Bring up the GLCDC display controller (module clock, panel pins,
 *   timing, graphics layer 1 on a single internal-RAM RGB565 framebuffer)
 *   and register the framebuffer character device at /dev/fb0.
 *
 *   Panel geometry, clock divider, TCON pin selection and the line-detect
 *   IELSR slot come from the board header (BOARD_GLCDC_* in
 *   <arch/board/board.h>).  Board bring-up calls this directly.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_glcdc_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_GLCDC_H */
