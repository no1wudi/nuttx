/****************************************************************************
 * include/nuttx/wireless/rw007_bus.h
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
 * The only shared header between the RW007 driver core and its bus backend
 * (rw007-netdev-design.md section 3.4).  The core is chip-agnostic; a bus
 * backend implements the ops struct over a concrete transport (e.g.
 * arch/arm/src/common/renesas/ra/ra_rw007_bus.c over SCI3 SPI + EIC IRQ).
 *
 * All remaining RW007 structs stay in drivers/wireless/rw007/rw007.h.
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_WIRELESS_RW007_BUS_H
#define __INCLUDE_NUTTX_WIRELESS_RW007_BUS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* exchange() CS-envelope control.  The module firmware serves the
 * response prepared from a request frame at the NEXT CS edge and expects
 * the data phase inside the stage-2 envelope, so the core composes:
 * stage-1 as a full envelope (CS_AUTO), stage-2 held open (CS_HOLD), then
 * the data phase (CS_AUTO closes it).
 */

#define RW007_BUS_CS_AUTO       0  /* Assert CS, exchange, release CS */
#define RW007_BUS_CS_HOLD       1  /* Assert CS (if released), keep CS open */
#define RW007_BUS_CS_RELEASE    2  /* Release CS only, no transfer */

/* Bus backend operations.  attach() runs the boot strap + reset pulse and
 * configures the INT input; reset() repeats the reset pulse (recovery
 * path); int_enable()/int_disable() gate the INT irq; int_level() reads
 * the module INT/BUSY line; exchange() moves full-duplex bytes inside
 * CS envelopes (flags above).
 */

struct rw007_bus_s;

struct rw007_bus_ops_s
{
  CODE int  (*attach)(FAR struct rw007_bus_s *bus);
  CODE int  (*int_enable)(FAR struct rw007_bus_s *bus);
  CODE void (*int_disable)(FAR struct rw007_bus_s *bus);
  CODE int  (*int_level)(FAR struct rw007_bus_s *bus);
  CODE int  (*exchange)(FAR struct rw007_bus_s *bus, FAR uint8_t *tx,
                        FAR uint8_t *rx, unsigned int len,
                        unsigned int flags);
  CODE void (*reset)(FAR struct rw007_bus_s *bus);
};

/* One RW007 module behind a bus backend.  The backend fills ops + priv at
 * init; the core fills handler + arg before the first int_enable(), and
 * the backend ISR forwards INT events there (clearing its event flag
 * first).
 */

struct rw007_bus_s
{
  FAR const struct rw007_bus_ops_s *ops;   /* Bus backend operations */
  FAR void *priv;                          /* Backend private state */

  /* INT event forwarding (core side, runs in irq context) */

  CODE void (*handler)(FAR void *arg);
  FAR void *arg;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: rw007_register
 *
 * Description:
 *   Run the device boot path on the bus (strap, reset pulse, bounded boot
 *   wait, GET_VSR, CMD_INIT, SET_MODE STATION) and set the driver up.
 *   The bus backend must have been initialized first (e.g.
 *   ra_rw007_bus_init()).
 *
 * Input Parameters:
 *   bus - a bus instance filled by a bus backend init function.
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rw007_register(FAR struct rw007_bus_s *bus);

/****************************************************************************
 * Bench fault-injection ioctls (CONFIG_RW007_DEBUG builds only; the driver
 * ignores them otherwise).  Both take a struct iwreq naming the interface.
 *   RW007_IOC_INJECT - iwr->u.mode != 0: forge corrupt slave headers in the
 *     exchange (the dead-module signature) so the driver failure paths run;
 *     0 clears the fault.  Bench tooling: the driver never asserts a fault
 *     on its own.
 *   RW007_IOC_STATS - dump the exchange/cmd counters to the system log.
 * These live in the wireless ioctl private range (SIOCIWFIRSTPRIV..LAST,
 * wireless.h); the upper half passes unhandled commands to the lower-half
 * ioctl (netdev_upper_ioctl fall-through).
 ****************************************************************************/

#ifdef CONFIG_RW007_DEBUG
#define RW007_IOC_INJECT        _WLIOC(0x00f0)
#define RW007_IOC_STATS         _WLIOC(0x00f1)
#endif

#endif /* __INCLUDE_NUTTX_WIRELESS_RW007_BUS_H */
