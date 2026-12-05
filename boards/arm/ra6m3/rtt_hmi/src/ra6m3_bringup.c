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

#include <nuttx/wireless/rw007_bus.h>

#ifdef CONFIG_RW007_RA_BUS
#  include "ra_rw007_bus.h"
#endif

#ifdef CONFIG_RA_GLCDC
#  include <arch/board/board.h>
#  include "ra_gpio.h"
#  include "ra_glcdc.h"
#endif

#ifdef CONFIG_RA_SDHI1_SDIO
#  include <nuttx/mmcsd.h>
#  include <nuttx/sdio.h>
#  include "ra_sdio.h"
#endif

#ifdef CONFIG_RA_ETHER0
#  include "ra_eth.h"
#endif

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
  int ret;

  syslog(LOG_INFO, "Bringup rtt_hmi...\n");

#ifdef CONFIG_RW007_RA_BUS
  /* RW007 SPI WiFi: bus init + driver boot path (strap, reset, boot
   * wait, GET_VSR version line, CMD_INIT, SET_MODE).  Worst case ~2s
   * (reset pulse + 1s bounded boot wait + settle + transfer retries)
   * before the syslog lines.
   */

  FAR struct rw007_bus_s *bus = ra_rw007_bus_init();

  if (bus == NULL)
    {
      syslog(LOG_ERR, "rw007: bus init failed\n");
    }
  else if (rw007_register(bus) != OK)
    {
      syslog(LOG_ERR, "rw007: register failed\n");
    }
#endif

#ifdef CONFIG_INPUT_GT9XX
  /* GT911 touch panel: bit-bang I2C bus on P202/P203, device on
   * /dev/input0.
   */

  ret = rtt_hmi_touch_init();

  if (ret < 0)
    {
      syslog(LOG_ERR, "gt911: touch init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_RA_GLCDC
  /* GLCDC display: register the framebuffer at /dev/fb0, then start the
   * backlight PWM (P100 = GTIOC5B) at the board defaults and register it
   * at /dev/pwm0.  Runs after the touch init above, which raises P105
   * (LCD_PWR_EN): the panel logic must be powered before the backlight.
   */

  ret = ra_glcdc_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "glcdc: fb init failed: %d\n", ret);
    }
#if defined(CONFIG_PWM) && defined(CONFIG_RA_PWM)
  else
    {
      ret = rtt_hmi_pwm_setup();
      if (ret < 0)
        {
          syslog(LOG_ERR, "backlight: pwm setup failed: %d\n", ret);
        }
    }
#endif
#endif

#ifdef CONFIG_RA_SDHI1_SDIO
  /* TF-card slot on SDHI1: register the block device at /dev/mmcsd0.
   * The socket has no card-detect pin, so the card is treated as always
   * present; mount the FAT volume manually from nsh ("mount -t vfat
   * /dev/mmcsd0 <mnt>").
   */

  FAR struct sdio_dev_s *sdio = ra_sdio_initialize(1);

  if (sdio == NULL)
    {
      syslog(LOG_ERR, "sdio: host init failed\n");
    }
  else if (mmcsd_slotinitialize(0, sdio) != OK)
    {
      syslog(LOG_ERR, "sdio: mmcsd register failed\n");
    }
#endif

#ifdef CONFIG_RA_ETHER0
  /* ETHERC/EDMAC channel 0 (RTL8201F PHY): register the netdev as eth0.
   * The link watch keeps the interface carrier-off until a partner is
   * negotiated, so bring-up is cable-free safe.
   */

  ret = ra_eth_initialize(0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "eth0: init failed: %d\n", ret);
    }
#endif

  return OK;
}
