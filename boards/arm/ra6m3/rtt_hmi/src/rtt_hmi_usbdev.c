/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/src/rtt_hmi_usbdev.c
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
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
 * implied.  See the License for the specific language governing
 * permissions and limitations under the License.
 *
 ****************************************************************************/

/* USB device glue for the HMI-Board target USB-C connector (Con4, USBFS).
 * The composite configuration is CDC/ACM serial + mass storage (the TF
 * card /dev/mmcsd0 as the single LUN), following the rp2040 composite
 * board glue shape.  The composite connects from NSH with the `conn`
 * command (BOARDIOC_USBDEV_CONTROL; nothing registers the UDC at boot) --
 * the MSC ↔ NSH card arbitration lives in that discipline: umount the
 * card before `conn`/`msconn`, host eject before `msdis` + remount.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdio.h>
#include <errno.h>

#include <nuttx/board.h>
#include <nuttx/debug.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/cdcacm.h>
#include <nuttx/usb/usbmsc.h>
#include <nuttx/usb/composite.h>

#include "ra_usbdev.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_usbmsc_initialize
 *
 * Description:
 *   Initialize the USB device controller as needed to export the mass
 *   storage device.  The TF-slot block device (/dev/mmcsd0) is registered
 *   by the SDHI1 bring-up; the controller init is idempotent.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARDCTL_USBDEVCTRL
#ifdef CONFIG_USBMSC
int board_usbmsc_initialize(int port)
{
  return ra_usbdev_initialize(0);
}
#endif

/****************************************************************************
 * Name: board_composite_initialize
 *
 * Description:
 *   Perform architecture specific initialization of a composite USB
 *   device: bring up the USBFS controller (idempotent).
 *
 ****************************************************************************/

#ifdef CONFIG_USBDEV_COMPOSITE
int board_composite_initialize(int port)
{
  return ra_usbdev_initialize(0);
}

/****************************************************************************
 * Name: board_mscclassobject
 *
 * Description:
 *   Instantiate and configure the mass storage class for the composite
 *   device: one LUN bound to /dev/mmcsd0.  Called from the composite
 *   driver at connect time (the `conn` command); the caller must have
 *   unmounted the card (MSC ↔ NSH arbitration discipline).
 *
 ****************************************************************************/

#ifdef CONFIG_USBMSC_COMPOSITE
static void *g_mschandle;

static int board_mscclassobject(int minor,
                                struct usbdev_devinfo_s *devinfo,
                                struct usbdevclass_driver_s **classdev)
{
  int ret;

  if (g_mschandle != NULL)
    {
      return -EBUSY;
    }

  uinfo("Configuring with NLUNS=1\n");
  ret = usbmsc_configure(1, &g_mschandle);
  if (ret < 0)
    {
      uerr("ERROR: usbmsc_configure failed: %d\n", -ret);
      return ret;
    }

  uinfo("MSC handle=%p\n", g_mschandle);

  uinfo("Bind LUN=0 to /dev/mmcsd0\n");
  ret = usbmsc_bindlun(g_mschandle, "/dev/mmcsd0", 0, 0, 0, false);
  if (ret < 0)
    {
      uerr("ERROR: usbmsc_bindlun failed for LUN 0 at /dev/mmcsd0: %d\n",
           -ret);
      usbmsc_uninitialize(g_mschandle);
      g_mschandle = NULL;
      return ret;
    }

  ret = usbmsc_classobject(g_mschandle, devinfo, classdev);
  if (ret < 0)
    {
      uerr("ERROR: usbmsc_classobject failed: %d\n", -ret);
      usbmsc_uninitialize(g_mschandle);
      g_mschandle = NULL;
    }

  return ret;
}

/****************************************************************************
 * Name: board_mscuninitialize
 *
 * Description:
 *   Un-initialize the mass storage class driver for the composite device.
 *
 ****************************************************************************/

static void board_mscuninitialize(struct usbdevclass_driver_s *classdev)
{
  if (g_mschandle != NULL)
    {
      usbmsc_uninitialize(g_mschandle);
    }

  g_mschandle = NULL;
}
#endif /* CONFIG_USBMSC_COMPOSITE */

/****************************************************************************
 * Name: board_composite_connect
 *
 * Description:
 *   Build the composite configuration: one CDC/ACM serial device plus one
 *   mass storage device backed by /dev/mmcsd0.  Endpoint numbers: MSC
 *   bulk IN/OUT 1/2, CDC interrupt IN 3, CDC bulk IN/OUT 4/5.
 *
 ****************************************************************************/

void *board_composite_connect(int port, int configid)
{
  struct composite_devdesc_s dev[2];
  int ifnobase = 0;
  int strbase  = COMPOSITE_NSTRIDS;
  int n = 0;

  if (configid != 0)
    {
      return NULL;
    }

#ifdef CONFIG_USBMSC_COMPOSITE
  /* Configure the mass storage device. */

  usbmsc_get_composite_devdesc(&dev[n]);

  dev[n].classobject  = board_mscclassobject;
  dev[n].uninitialize = board_mscuninitialize;

  dev[n].devinfo.ifnobase = ifnobase;
  dev[n].minor = 0;
  dev[n].devinfo.strbase = strbase;

  dev[n].devinfo.epno[USBMSC_EP_BULKIN_IDX]  = 1;
  dev[n].devinfo.epno[USBMSC_EP_BULKOUT_IDX] = 2;

  ifnobase += dev[n].devinfo.ninterfaces;
  strbase  += dev[n].devinfo.nstrings;
  n++;
#endif

#ifdef CONFIG_CDCACM_COMPOSITE
  /* Configure the CDC/ACM device. */

  cdcacm_get_composite_devdesc(&dev[n]);

  dev[n].classobject  = cdcacm_classobject;
  dev[n].uninitialize = cdcacm_uninitialize;

  dev[n].devinfo.ifnobase = ifnobase;
  dev[n].minor = 0;
  dev[n].devinfo.strbase = strbase;

  dev[n].devinfo.epno[CDCACM_EP_INTIN_IDX]   = 3;
  dev[n].devinfo.epno[CDCACM_EP_BULKIN_IDX]  = 4;
  dev[n].devinfo.epno[CDCACM_EP_BULKOUT_IDX] = 5;

  ifnobase += dev[n].devinfo.ninterfaces;
  strbase  += dev[n].devinfo.nstrings;
  n++;
#endif

  return composite_initialize(composite_getdevdescs(), dev, n);
}
#endif /* CONFIG_USBDEV_COMPOSITE */
#endif /* CONFIG_BOARDCTL_USBDEVCTRL */
