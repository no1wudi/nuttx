/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/ra6m3_bringup.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <syslog.h>

#include "ra_sci_spi.h"
#include "rtt_hmi.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rtt_hmi_bringup
 *
 * Description:
 *   Perform one-time, board-specific initialization.
 *
 ****************************************************************************/

int rtt_hmi_bringup(void)
{
  syslog(LOG_INFO, "Bringup rtt_hmi...\n");

#ifdef CONFIG_RTT_HMI_RW007_PROBE
  /* One-shot RW007 probe; worst case ~2s (reset pulse + 1s bounded
   * boot wait + settle + transfer retries) before the syslog lines.
   */

  FAR struct spi_dev_s *spi = ra_sci_spi_register(3);

  if (spi == NULL)
    {
      syslog(LOG_ERR, "rw007: sci3 spi register failed\n");
    }
  else
    {
      ra_rw007_probe(spi);
    }
#endif

  return OK;
}
