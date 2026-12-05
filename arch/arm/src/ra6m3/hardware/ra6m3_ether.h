/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_ether.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ETHER_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ETHER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Block geometry.  ETHERC0 sits at 0x40064100 with a 0x400 stride per
 * channel and the EDMAC at 0x40064000 with a 0x100 stride (FSP
 * r_ether.c:36-37 ETHER_ETHERC_REG_SIZE / ETHER_ETHERC_EDMAC_REG_SIZE;
 * bases R7FA6M3AH.h:20323-20324).  One MSTPCRB bit per channel gates both
 * blocks (FSP bsp_module_stop.h:119-120 BSP_MSTP_BIT_FSP_IP_ETHER).

 */

#define RA6M3_ETHER_NCHANNELS              1
#define RA6M3_ETHER_ETHERC_STRIDE          0x400UL
#define RA6M3_ETHER_EDMAC_STRIDE           0x100UL

/* ETHERC (Ethernet MAC controller) register offsets (R7FA6M3AH.h
 * R_ETHERC0_Type, offsets 0x0000-0x00f8).  The error counters (0xd0-0xf8)
 * are read-only telemetry.
 */

#define RA_ETHERC_ECMR_OFFSET              0x0000 /* Mode */
#define RA_ETHERC_RFLR_OFFSET              0x0008 /* Receive frame max length */
#define RA_ETHERC_ECSR_OFFSET              0x0010 /* Status */
#define RA_ETHERC_ECSIPR_OFFSET            0x0018 /* Interrupt enable */
#define RA_ETHERC_PIR_OFFSET               0x0020 /* PHY interface (MDIO) */
#define RA_ETHERC_PSR_OFFSET               0x0028 /* PHY status (LINKSTA) */
#define RA_ETHERC_RDMLR_OFFSET             0x0040 /* Back-off random limit */
#define RA_ETHERC_IPGR_OFFSET              0x0050 /* Interpacket gap */
#define RA_ETHERC_APR_OFFSET               0x0054 /* PAUSE auto retransmit */
#define RA_ETHERC_MPR_OFFSET               0x0058 /* Manual PAUSE frame */
#define RA_ETHERC_TPAUSER_OFFSET           0x0064 /* PAUSE retransmit setting */
#define RA_ETHERC_TPAUSECR_OFFSET          0x0068 /* PAUSE retransmit counter */
#define RA_ETHERC_BCFRR_OFFSET             0x006c /* Broadcast frame count */
#define RA_ETHERC_MAHR_OFFSET              0x00c0 /* MAC address high */
#define RA_ETHERC_MALR_OFFSET              0x00c8 /* MAC address low */
#define RA_ETHERC_TROCR_OFFSET             0x00d0 /* Tx retry over counter */
#define RA_ETHERC_CDCR_OFFSET              0x00d4 /* Late collision counter */
#define RA_ETHERC_LCCR_OFFSET              0x00d8 /* Lost carrier counter */
#define RA_ETHERC_CNDCR_OFFSET             0x00dc /* Carrier not detect counter */
#define RA_ETHERC_CEFCR_OFFSET             0x00e4 /* CRC error frame counter */
#define RA_ETHERC_FRECR_OFFSET             0x00e8 /* Frame receive error counter */
#define RA_ETHERC_TSFRCR_OFFSET            0x00ec /* Too-short frame counter */
#define RA_ETHERC_TLFRCR_OFFSET            0x00f0 /* Too-long frame counter */
#define RA_ETHERC_RFCR_OFFSET              0x00f4 /* Alignment error counter */
#define RA_ETHERC_MAFCR_OFFSET             0x00f8 /* Multicast frame counter */

/* EDMAC register offsets (R7FA6M3AH.h R_ETHERC_EDMAC_Type).  RBWAR/
 * RDFAR/TBRAR/TDFAR are read-only DMA progress probes.
 */

#define RA_EDMAC_EDMR_OFFSET               0x0000   /* Mode (software reset) */
#define RA_EDMAC_EDTRR_OFFSET              0x0008   /* Transmit request */
#define RA_EDMAC_EDRRR_OFFSET              0x0010   /* Receive request */
#define RA_EDMAC_TDLAR_OFFSET              0x0018   /* Tx descriptor list base */
#define RA_EDMAC_RDLAR_OFFSET              0x0020   /* Rx descriptor list base */
#define RA_EDMAC_EESR_OFFSET               0x0028   /* Status */
#define RA_EDMAC_EESIPR_OFFSET             0x0030   /* Interrupt enable */
#define RA_EDMAC_TRSCER_OFFSET             0x0038   /* Status copy enable */
#define RA_EDMAC_RMFCR_OFFSET              0x0040   /* Missed-frame counter */
#define RA_EDMAC_TFTR_OFFSET               0x0048   /* Tx FIFO threshold */
#define RA_EDMAC_FDR_OFFSET                0x0050   /* FIFO depths */
#define RA_EDMAC_RMCR_OFFSET               0x0058   /* Receive method */
#define RA_EDMAC_IOSR_OFFSET               0x006c   /* Independent output signal */
#define RA_EDMAC_FCFTR_OFFSET              0x0070   /* PAUSE FIFO threshold */
#define RA_EDMAC_RPADIR_OFFSET             0x0078   /* Receive data padding */
#define RA_EDMAC_TRIMD_OFFSET              0x007c   /* Tx interrupt setting */
#define RA_EDMAC_RBWAR_OFFSET              0x00c8   /* Rx buffer write address */
#define RA_EDMAC_RDFAR_OFFSET              0x00cc   /* Rx descriptor fetch addr */
#define RA_EDMAC_D0PROBE_OFFSET            0x00d0   /* Reserved; reads desc addr */
#define RA_EDMAC_TBRAR_OFFSET              0x00d4   /* Tx buffer read address */
#define RA_EDMAC_TDFAR_OFFSET              0x00d8   /* Tx descriptor fetch addr */

/* ETHERC.ECMR bits (RA6M3 UMH 29.2.1) */

#define RA_ETHERC_ECMR_PRM                (1 <<  0) /* Promiscuous mode */
#define RA_ETHERC_ECMR_DM                 (1 <<  1) /* Duplex mode: full */
#define RA_ETHERC_ECMR_RTM                (1 <<  2) /* Bit rate: 100 Mbps */
#define RA_ETHERC_ECMR_ILB                (1 <<  3) /* Internal loopback */
#define RA_ETHERC_ECMR_TE                 (1 <<  5) /* Transmission enable */
#define RA_ETHERC_ECMR_RE                 (1 <<  6) /* Reception enable */

/* ETHERC.ECSR bits: write 1 to clear (RA6M3 UMH 29.2.3; ECI in EESR
 * follows the ECSR clear).  The all-flags value is FSP r_ether.c:52.
 */

#define RA_ETHERC_ECSR_ICD                (1 << 0) /* False carrier detect */
#define RA_ETHERC_ECSR_MPD                (1 << 1) /* Magic packet detect */
#define RA_ETHERC_ECSR_LCHNG              (1 << 2) /* Link signal change */
#define RA_ETHERC_ECSR_PSRTO              (1 << 4) /* PAUSE retransmit over */
#define RA_ETHERC_ECSR_BFR                (1 << 5) /* Broadcast reception */
#define RA_ETHERC_ECSR_ALL                0x00000037UL

/* ETHERC.PIR bits: the software MDIO engine (RA6M3 UMH 29.2.4).  MMD=1
 * drives MDO onto MDIO, MMD=0 releases MDIO to the PHY (read MDI).
 */

#define RA_ETHERC_PIR_MDC                 (1 << 0) /* MDC output */
#define RA_ETHERC_PIR_MMD                 (1 << 1) /* MDO output enable */
#define RA_ETHERC_PIR_MDO                 (1 << 2) /* MDIO data output */
#define RA_ETHERC_PIR_MDI                 (1 << 3) /* MDIO data input (ro) */

/* EDMAC.EDMR bits (RA6M3 UMH 29.2.1/31.2.1 p.905: b6 DE, b5:4 DL[1:0]).
 * The DL field keeps its reset value 00b = 16-byte stride; FSP never
 * writes EDMR besides SWR and DE (r_ether.c:1432, EDMR_b.DE).
 */

#define RA_EDMAC_EDMR_SWR                 (1 <<  0)   /* Software reset, self-clears */
#define RA_EDMAC_EDMR_DL16                0           /* DL=00b: 16-byte descriptors */
#define RA_EDMAC_EDMR_DE                  (1 <<  6)   /* Data little endian (b6, NOT b5 = DL[1]) */

/* EDMAC request bits */

#define RA_EDMAC_EDTRR_TR                 (1 << 0)   /* Transmit request */
#define RA_EDMAC_EDRRR_RR                 (1 << 0)   /* Receive request */

/* EDMAC.EESR bits: write 1 to clear; ECI is read-only and clears when the
 * ECSR factors clear (RA6M3 UMH 31.2.6).  The all-flags value is FSP
 * r_ether.c:57 ETHER_EDMAC_INTERRUPT_FACTOR_ALL.
 */

#define RA_EDMAC_EESR_CERF                (1UL <<  0)   /* CRC error */
#define RA_EDMAC_EESR_PRE                 (1UL <<  1)   /* PHY-LSI receive error */
#define RA_EDMAC_EESR_RTSF                (1UL <<  2)   /* Frame too short */
#define RA_EDMAC_EESR_RTLF                (1UL <<  3)   /* Frame too long */
#define RA_EDMAC_EESR_RRF                 (1UL <<  4)   /* Alignment error */
#define RA_EDMAC_EESR_RMAF                (1UL <<  7)   /* Multicast received */
#define RA_EDMAC_EESR_TRO                 (1UL <<  8)   /* Tx retry over */
#define RA_EDMAC_EESR_CD                  (1UL <<  9)   /* Late collision */
#define RA_EDMAC_EESR_DLC                 (1UL << 10)   /* Loss of carrier */
#define RA_EDMAC_EESR_CND                 (1UL << 11)   /* Carrier not detect */
#define RA_EDMAC_EESR_RFOF                (1UL << 16)   /* Rx FIFO overflow */
#define RA_EDMAC_EESR_RDE                 (1UL << 17)   /* Rx descriptor empty */
#define RA_EDMAC_EESR_FR                  (1UL << 18)   /* Frame received */
#define RA_EDMAC_EESR_TFUF                (1UL << 19)   /* Tx FIFO underflow */
#define RA_EDMAC_EESR_TDE                 (1UL << 20)   /* Tx descriptor empty */
#define RA_EDMAC_EESR_TC                  (1UL << 21)   /* Frame transfer complete */
#define RA_EDMAC_EESR_ECI                 (1UL << 22)   /* ETHERC status source */
#define RA_EDMAC_EESR_ADE                 (1UL << 23)   /* Address error */
#define RA_EDMAC_EESR_RFCOF               (1UL << 24)   /* Rx frame counter overflow */
#define RA_EDMAC_EESR_RABT                (1UL << 25)   /* Receive abort */
#define RA_EDMAC_EESR_TABT                (1UL << 26)   /* Transmit abort */
#define RA_EDMAC_EESR_TWB                 (1UL << 30)   /* Write-back complete */

#define RA_EDMAC_EESR_RXERR \
  (RA_EDMAC_EESR_CERF | RA_EDMAC_EESR_PRE | RA_EDMAC_EESR_RTSF | \
   RA_EDMAC_EESR_RTLF | RA_EDMAC_EESR_RRF | RA_EDMAC_EESR_RFOF | \
   RA_EDMAC_EESR_RABT)
#define RA_EDMAC_EESR_TXERR \
  (RA_EDMAC_EESR_TRO | RA_EDMAC_EESR_CD | RA_EDMAC_EESR_DLC | \
   RA_EDMAC_EESR_CND | RA_EDMAC_EESR_TFUF | RA_EDMAC_EESR_TABT)
#define RA_EDMAC_EESR_ALL                 0x47ff0f9fUL

/* EESIPR uses the same bit positions as EESR (RA6M3 UMH 31.2.7) */

#define RA_EDMAC_EESIPR_FRIP              RA_EDMAC_EESR_FR
#define RA_EDMAC_EESIPR_TCIP              RA_EDMAC_EESR_TC
#define RA_EDMAC_EESIPR_ECIIP             RA_EDMAC_EESR_ECI

/* EDMAC.TD0 transmit descriptor status (RA6M3 UMH 31.3.1.1).  The TX
 * handshake sets TFP1|TFP0|TACT (FSP R_ETHER_Write, r_ether.c:1088-1091);
 * TFP1|TFP0 = 11b means "last fragment, frame complete".  The TFS detail
 * bits (b9-b0) report the error class.
 */

#define RA_EDMAC_TD0_TACT                 (1UL << 31)     /* Owned by DMA */
#define RA_EDMAC_TD0_TDLE                 (1UL << 30)     /* List end */
#define RA_EDMAC_TD0_TFP1                 (1UL << 29)     /* Frame complete */
#define RA_EDMAC_TD0_TFP0                 (1UL << 28)     /* First fragment */
#define RA_EDMAC_TD0_TFE                  (1UL << 27)     /* Error summary */
#define RA_EDMAC_TD0_TWBI                 (1UL << 26)     /* Write-back complete */
#define RA_EDMAC_TD0_TFS                  0x000003ffUL    /* Error detail */
#define RA_EDMAC_TD0_TFS_TAD              (1 << 8)        /* Tx abort (== EESR.TABT, HM p.929) */
#define RA_EDMAC_TD0_TFS_CND              (1 << 3)        /* Carrier not detect */
#define RA_EDMAC_TD0_TFS_DLC              (1 << 2)        /* Loss of carrier */
#define RA_EDMAC_TD0_TFS_CD               (1 << 1)        /* Late collision */
#define RA_EDMAC_TD0_TFS_TRO              (1 << 0)        /* Tx retry over */

/* EDMAC.RD0 receive descriptor status (RA6M3 UMH 31.3.1.2).  The EDMAC
 * pre-buffers with RACT and sets RFP1|RFP0 (+RFE on error) on completion.
 * TRSCER.RMAFCE copies the EESR.RMAF factor into RFS7 (multicast frames
 * stay received; the flag only marks them).
 */

#define RA_EDMAC_RD0_RACT                 (1UL << 31)                      /* Owned by DMA */
#define RA_EDMAC_RD0_RDLE                 (1UL << 30)                      /* List end */
#define RA_EDMAC_RD0_RFP1                 (1UL << 29)                      /* Frame received */
#define RA_EDMAC_RD0_RFP0                 (1UL << 28)                      /* First fragment */
#define RA_EDMAC_RD0_RFE                  (1UL << 27)                      /* Error summary */
#define RA_EDMAC_RD0_RFS                  0x000003ffUL                     /* Error detail */
#define RA_EDMAC_RD0_RFS_RFOVER           (1 << 9)                         /* Rx FIFO overflow */
#define RA_EDMAC_RD0_RFS_RAD              (1 << 8)                         /* Rx abort detect */
#define RA_EDMAC_RD0_RFS_RMAF             (1 << 7)                         /* Multicast address */
#define RA_EDMAC_RD0_RFS_RRF              (1 << 4)                         /* Alignment error */
#define RA_EDMAC_RD0_RFS_RTLF             (1 << 3)                         /* Frame too long */
#define RA_EDMAC_RD0_RFS_RTSF             (1 << 2)                         /* Frame too short */
#define RA_EDMAC_RD0_RFS_PRE              (1 << 1)                         /* PHY-LSI receive error */
#define RA_EDMAC_RD0_RFS_CERF             (1 << 0)                         /* CRC error */

/* RD0 factors cleared when a consumed descriptor is handed back to the
 * DMA (the FSP R_ETHER_BufferRelease status mask, r_ether.c:451-464).
 */

#define RA_EDMAC_RD0_CONSUMED \
  (RA_EDMAC_RD0_RFP1 | RA_EDMAC_RD0_RFP0 | RA_EDMAC_RD0_RFE | \
   RA_EDMAC_RD0_RFS)

/* EDMAC.RMCR.RNR: continuous multi-frame reception (FSP
 * ETHER_EDMAC_RMCR_MULTIPLE_FRAMES_ENABLE).  EDMAC.TRSCER.RMAFCE: copy
 * the multicast flag into the descriptor (FSP
 * ETHER_EDMAC_TRSCER_MULTICAST_ENABLE).  EDMAC.TFTR keeps its reset
 * value 0 = store-and-forward (the FSP setting, never written).
 */

#define RA_EDMAC_RMCR_RNR                 (1 << 0)
#define RA_EDMAC_TRSCER_RMAFCE            (1 << 7)

/* ETHERC/EDMAC configuration values proven by the FSP reference stack
 * (ether_config_ethernet, r_ether.c:1387-1470; hal_data.c:313-365):
 * RFLR 1518 (1514 payload + CRC), IPGR 0x14 = 96-bit interpacket gap,
 * FDR 0x070F = TFD 00111 = 2048 B Tx, RFD 01111 = 4096 B Rx FIFO (HM
 * p.920; BSP_FEATURE_ETHER_FIFO_DEPTH, bsp_feature.h:205), MDC bit-bang
 * pacing loops (mii_bit_access_wait_time, hal_data.c:322).
 */

#define RA6M3_ETHER_RFLR                  1518UL
#define RA6M3_ETHER_IPGR                  0x14UL
#define RA6M3_ETHER_FDR                   0x0000070fUL
#define RA6M3_ETHER_MDC_WAIT              8

/* R_PMISC.PFENET (8-bit, R7FA6M3AH.h:13289-13301): bit 4 PHYMODE0
 * selects MII (1) or RMII (0) on channel 0.  FSP writes it once in
 * R_ETHER_PHY_Open (r_ether_phy.c:197-199); the reset value 0 is RMII,
 * written explicitly here for clarity.
 */

#define R_PMISC_PFENET                    (R_PMISC_BASE + 0x0000)
#define R_PMISC_PFENET_PHYMODE0           (1 << 4)

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ETHER_H */
