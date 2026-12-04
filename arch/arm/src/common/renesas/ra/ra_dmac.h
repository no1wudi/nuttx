/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_dmac.h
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

#ifndef __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_DMAC_H
#define __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_DMAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>

#include "hardware/ra_dmac.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Fixed side of a transfer: the address mode of the other side is
 * increment (RA_DMAC_DMAMD_MODE_FIXED / _INCREMENT in DMAMD).
 */

#define RA_DMAC_FIXED_SOURCE        (0)   /* Source fixed (peripheral -> memory) */
#define RA_DMAC_FIXED_DEST          (1)   /* Destination fixed (memory -> peripheral) */

/* Transfer modes (DMTMD.MD encodings; repeat and repeat-block modes are
 * not implemented by ra_dmac_setup()).
 */

#define RA_DMAC_MODE_NORMAL         (0)
#define RA_DMAC_MODE_REPEAT         (1)
#define RA_DMAC_MODE_BLOCK          (2)

/****************************************************************************
 * Public Types
 ****************************************************************************/

typedef void (*ra_dmac_callback_t)(void *arg);

/* State of one DMAC channel.  Channels are statically allocated in
 * ra_dmac.c; consumers hold the channel NUMBER, not a pointer.
 */

struct ra_dmach_s
{
  uint8_t             channel;          /* DMAC channel number */
  uint8_t             irqslot;          /* IELSR slot of the DMACn_INT event */
  uint8_t             mode;             /* DMTMD.MD encoding of the armed setup */
  uint8_t             ipl;              /* NVIC priority of the slot */
  uint32_t            base;             /* Channel register window base */
  uint32_t            activation_event; /* ICU.DELSRn event (0: software) */
  bool                open;             /* True: channel requested */
  ra_dmac_callback_t  callback;         /* Transfer-end callback (DTIE) */
  void               *arg;              /* Argument for the callback */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: ra_dmac_channel_request
 *
 * Description:
 *   Allocate and open one DMAC channel: release the DMAC/DTC module stop,
 *   set the DMAST master enable, route the channel's DMACn_INT transfer-
 *   end event into the given IELSR slot (a shared board resource; the
 *   caller picks a free slot) and attach the driver ISR.  The activation
 *   event is pre-set into ICU.DELSRn; the per-transfer register set is
 *   written by ra_dmac_setup().
 *
 * Input Parameters:
 *   ch                - DMAC channel number (0 .. nchannels-1)
 *   activation_event  - ICU.DELSRn event number (0: software-triggered)
 *   ielsr_slot        - IELSR slot for the DMACn_INT event (0..31)
 *   ipl               - NVIC priority of the slot
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_dmac_channel_request(int ch, uint32_t activation_event,
                            uint8_t ielsr_slot, int ipl);

/****************************************************************************
 * Name: ra_dmac_setup
 *
 * Description:
 *   Arm one transfer and enable it.  The register-write order follows the
 *   hardware "Register setting procedure" (FSP r_dmac_prv_disable/
 *   config_transfer_info/prv_enable): detach DELSR, clear DMCNT, re-arm
 *   the activation event, clear DMREQ, then write DMAMD/DMTMD/DMSAR/
 *   DMDAR/DMCRA/DMCRB/DMOFR/DMINT, then DMCNT=1.
 *
 * Input Parameters:
 *   ch         - Channel number from ra_dmac_channel_request()
 *   src        - Source address (start address in increment mode)
 *   dst        - Destination address
 *   size_log2  - Transfer size: 0=8-bit, 1=16-bit, 2=32-bit
 *   mode       - RA_DMAC_MODE_NORMAL or RA_DMAC_MODE_BLOCK
 *   count      - Normal: transfer count 1..0xffff.
 *                Block: block length 1..0x400 (DMCRA + reload).
 *   blocks     - Block mode: number of blocks 1..0xffff (DMCRB).
 *                Normal: ignored (DMCRB = 0).
 *   fixed_side - RA_DMAC_FIXED_SOURCE or RA_DMAC_FIXED_DEST; the other
 *                side is incremented.  In block mode the fixed side is
 *                also selected as the DMTMD.DTS repeat area.
 *   callback   - Transfer-end callback (NULL: no DTIE interrupt)
 *   arg        - Argument passed to the callback
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_dmac_setup(int ch, uint32_t src, uint32_t dst, uint8_t size_log2,
                  uint8_t mode, uint16_t count, uint16_t blocks,
                  uint8_t fixed_side, ra_dmac_callback_t callback,
                  void *arg);

/****************************************************************************
 * Name: ra_dmac_start
 *
 * Description:
 *   Enable transfers on one channel (DMCNT=1).  For a software-triggered
 *   channel (activation_event == 0) the request is issued through
 *   DMREQ.SWREQ with auto-clear.
 *
 * Input Parameters:
 *   ch - Channel number from ra_dmac_channel_request()
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_dmac_start(int ch);

/****************************************************************************
 * Name: ra_dmac_stop
 *
 * Description:
 *   Disable transfers and detach the activation source (DELSR = none):
 *   the cancel/teardown primitive.  Re-arming requires ra_dmac_setup(),
 *   which rewrites DELSR.
 *
 * Input Parameters:
 *   ch - Channel number from ra_dmac_channel_request()
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ra_dmac_stop(int ch);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_COMMON_RENESAS_RA_RA_DMAC_H */
