/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_eth.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_ETH_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_ETH_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifdef CONFIG_RA_ETHER_LOOPBACK

/* Loopback modes for the bench probe (P0.8 STEP-C/STEP-D).  PHY loops the
 * frame inside the RTL8201F (needs the RMII 50 MHz reference), MAC loops
 * it inside the ETHERC before the RMII pads.  Every loopback mode is
 * forced full duplex at an explicit bit rate so the MAC's ECMR.RTM bit
 * and the PHY speed always match (the P3 attempt-1 lesson).
 */

enum ra_eth_loopback_mode_e
{
  RA_ETH_LPBK_NONE = 0,               /* Normal operation */
  RA_ETH_LPBK_PHY,                    /* PHY BMCR loopback, forced 100M FD */
  RA_ETH_LPBK_MAC,                    /* ETHERC ECMR.ILB loopback, 100M FD */
  RA_ETH_LPBK_PHY_10M,                /* PHY BMCR loopback, forced 10M FD */
  RA_ETH_LPBK_MAC_10M                 /* ETHERC ECMR.ILB loopback, 10M FD */
};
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
 * Name: ra_eth_initialize
 *
 * Description:
 *   Initialize one ETHERC/EDMAC channel and register it as a NuttX
 *   Ethernet network device.  Brings the module out of module-stop,
 *   sets up the RMII pin block, the MDIO bus and the PHY (probed at
 *   CONFIG_RA_ETHER_PHYADDR), routes the EDMAC interrupt through its
 *   pinned IELSR slot and registers the netdev.  The interface comes up
 *   through ifconfig (the PHY link state is applied by the link watch
 *   poll, so ifup succeeds and reports carrier-off without a cable).
 *
 * Input Parameters:
 *   intf - The interface number (0 on parts with a single ETHER channel).
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_ETHER
int ra_eth_initialize(int intf);
#endif

/****************************************************************************
 * Name: ra_eth_loopback
 *
 * Description:
 *   Bench helper (CONFIG_RA_ETHER_LOOPBACK): put the interface into a
 *   loopback mode so that frames sent through the descriptor ring come
 *   back as received frames.  The interface must be up.  Every loopback
 *   mode is forced full duplex at the bit rate named in the mode: the
 *   ECMR is written the HM way (TE/RE off, mode bits, TE/RE on, EDRRR.RR
 *   re-issued) and the PHY BMCR is forced to LOOPBACK|speed|FULLDPLX with
 *   autoneg off.  Each loopback mode waits a settle delay after the write
 *   before returning, so the first TX sits at a known offset after the
 *   entry.  RA_ETH_LPBK_NONE restores the boot BMCR (aneg on, loopback
 *   clear - mandatory before autonegotiation) and leaves the ECMR to the
 *   caller.
 *
 * Input Parameters:
 *   intf - The interface number.
 *   mode - One of enum ra_eth_loopback_mode_e.
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_RA_ETHER_LOOPBACK
int ra_eth_loopback(int intf, enum ra_eth_loopback_mode_e mode);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_ETH_H */
