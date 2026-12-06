/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_usbfs.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_USBFS_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_USBFS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets (R_USB_FS0 @ 0x40090000, CMSIS R7FA6M3AH.h:18148-19202;
 * same layout as the RX65N USB module, rx65n_definitions.h:707-1099).
 */

#define RA_USBFS_SYSCFG_OFFSET               0x0000 /* System Configuration Control (16-bit) */
#define RA_USBFS_BUSWAIT_OFFSET              0x0002 /* CPU Bus Wait (16-bit) */
#define RA_USBFS_SYSSTS0_OFFSET              0x0004 /* System Configuration Status (16-bit) */
#define RA_USBFS_DVSTCTR0_OFFSET             0x0008 /* Device State Control 0 (16-bit) */
#define RA_USBFS_TESTMODE_OFFSET             0x000c /* USB Test Mode (16-bit) */
#define RA_USBFS_CFIFO_OFFSET                0x0014 /* CFIFO Port (16/8-bit windows) */
#define RA_USBFS_D0FIFO_OFFSET               0x0018 /* D0FIFO Port (16/8-bit windows) */
#define RA_USBFS_D1FIFO_OFFSET               0x001c /* D1FIFO Port (16/8-bit windows) */
#define RA_USBFS_CFIFOSEL_OFFSET             0x0020 /* CFIFO Port Select (16-bit) */
#define RA_USBFS_CFIFOCTR_OFFSET             0x0022 /* CFIFO Port Control (16-bit) */
#define RA_USBFS_D0FIFOSEL_OFFSET            0x0028 /* D0FIFO Port Select (16-bit) */
#define RA_USBFS_D0FIFOCTR_OFFSET            0x002a /* D0FIFO Port Control (16-bit) */
#define RA_USBFS_D1FIFOSEL_OFFSET            0x002c /* D1FIFO Port Select (16-bit) */
#define RA_USBFS_D1FIFOCTR_OFFSET            0x002e /* D1FIFO Port Control (16-bit) */
#define RA_USBFS_INTENB0_OFFSET              0x0030 /* Interrupt Enable 0 (16-bit) */
#define RA_USBFS_BRDYENB_OFFSET              0x0036 /* BRDY Enable, bit n = pipe n (16-bit) */
#define RA_USBFS_NRDYENB_OFFSET              0x0038 /* NRDY Enable (16-bit) */
#define RA_USBFS_BEMPENB_OFFSET              0x003a /* BEMP Enable (16-bit) */
#define RA_USBFS_SOFCFG_OFFSET               0x003c /* SOF Output Configuration (16-bit) */
#define RA_USBFS_INTSTS0_OFFSET              0x0040 /* Interrupt Status 0 (16-bit) */
#define RA_USBFS_BRDYSTS_OFFSET              0x0046 /* BRDY Status, write-0-to-clear (16-bit) */
#define RA_USBFS_NRDYSTS_OFFSET              0x0048 /* NRDY Status (16-bit) */
#define RA_USBFS_BEMPSTS_OFFSET              0x004a /* BEMP Status (16-bit) */
#define RA_USBFS_FRMNUM_OFFSET               0x004c /* Frame Number (16-bit) */
#define RA_USBFS_USBADDR_OFFSET              0x0050 /* USB Address, hardware-set (16-bit) */
#define RA_USBFS_USBREQ_OFFSET               0x0054 /* USB Request Type (16-bit) */
#define RA_USBFS_USBVAL_OFFSET               0x0056 /* USB Request Value (16-bit) */
#define RA_USBFS_USBINDX_OFFSET              0x0058 /* USB Request Index (16-bit) */
#define RA_USBFS_USBLENG_OFFSET              0x005a /* USB Request Length (16-bit) */
#define RA_USBFS_DCPCFG_OFFSET               0x005c /* DCP Configuration (16-bit) */
#define RA_USBFS_DCPMAXP_OFFSET              0x005e /* DCP Max Packet Size (16-bit) */
#define RA_USBFS_DCPCTR_OFFSET               0x0060 /* DCP Control (16-bit) */
#define RA_USBFS_PIPESEL_OFFSET              0x0064 /* Pipe Window Select (16-bit) */
#define RA_USBFS_PIPECFG_OFFSET              0x0068 /* Pipe Configuration (window) */
#define RA_USBFS_PIPEMAXP_OFFSET             0x006c /* Pipe Max Packet Size (window) */
#define RA_USBFS_PIPEPERI_OFFSET             0x006e /* Pipe Cycle Control (window) */
#define RA_USBFS_PIPECTR_OFFSET              0x0070 /* PIPE1-9CTR, stride 2 (window) */
#define RA_USBFS_PIPE1TRE_OFFSET             0x0090 /* PIPE1-5TRE, stride 4 (16-bit) */
#define RA_USBFS_PIPE1TRN_OFFSET             0x0092 /* PIPE1-5TRN, stride 4 (16-bit) */
#define RA_USBFS_PHYSLEW_OFFSET              0x00f0 /* PHY Cross Point Adjustment (32-bit) */
#define RA_USBFS_DPUSR0R_FS_OFFSET           0x0400 /* Deep Standby Transceiver Control (32-bit) */

/* Register addresses */

#define RA_USBFS_SYSCFG                      (R_USB_FS0_BASE + RA_USBFS_SYSCFG_OFFSET)
#define RA_USBFS_DVSTCTR0                    (R_USB_FS0_BASE + RA_USBFS_DVSTCTR0_OFFSET)
#define RA_USBFS_CFIFOSEL                    (R_USB_FS0_BASE + RA_USBFS_CFIFOSEL_OFFSET)
#define RA_USBFS_CFIFOCTR                    (R_USB_FS0_BASE + RA_USBFS_CFIFOCTR_OFFSET)
#define RA_USBFS_D0FIFOSEL                   (R_USB_FS0_BASE + RA_USBFS_D0FIFOSEL_OFFSET)
#define RA_USBFS_D0FIFOCTR                   (R_USB_FS0_BASE + RA_USBFS_D0FIFOCTR_OFFSET)
#define RA_USBFS_INTENB0                     (R_USB_FS0_BASE + RA_USBFS_INTENB0_OFFSET)
#define RA_USBFS_BRDYENB                     (R_USB_FS0_BASE + RA_USBFS_BRDYENB_OFFSET)
#define RA_USBFS_NRDYENB                     (R_USB_FS0_BASE + RA_USBFS_NRDYENB_OFFSET)
#define RA_USBFS_BEMPENB                     (R_USB_FS0_BASE + RA_USBFS_BEMPENB_OFFSET)
#define RA_USBFS_INTSTS0                     (R_USB_FS0_BASE + RA_USBFS_INTSTS0_OFFSET)
#define RA_USBFS_BRDYSTS                     (R_USB_FS0_BASE + RA_USBFS_BRDYSTS_OFFSET)
#define RA_USBFS_NRDYSTS                     (R_USB_FS0_BASE + RA_USBFS_NRDYSTS_OFFSET)
#define RA_USBFS_BEMPSTS                     (R_USB_FS0_BASE + RA_USBFS_BEMPSTS_OFFSET)
#define RA_USBFS_FRMNUM                      (R_USB_FS0_BASE + RA_USBFS_FRMNUM_OFFSET)
#define RA_USBFS_USBADDR                     (R_USB_FS0_BASE + RA_USBFS_USBADDR_OFFSET)
#define RA_USBFS_USBREQ                      (R_USB_FS0_BASE + RA_USBFS_USBREQ_OFFSET)
#define RA_USBFS_USBVAL                      (R_USB_FS0_BASE + RA_USBFS_USBVAL_OFFSET)
#define RA_USBFS_USBINDX                     (R_USB_FS0_BASE + RA_USBFS_USBINDX_OFFSET)
#define RA_USBFS_USBLENG                     (R_USB_FS0_BASE + RA_USBFS_USBLENG_OFFSET)
#define RA_USBFS_DCPCFG                      (R_USB_FS0_BASE + RA_USBFS_DCPCFG_OFFSET)
#define RA_USBFS_DCPMAXP                     (R_USB_FS0_BASE + RA_USBFS_DCPMAXP_OFFSET)
#define RA_USBFS_DCPCTR                      (R_USB_FS0_BASE + RA_USBFS_DCPCTR_OFFSET)
#define RA_USBFS_PIPESEL                     (R_USB_FS0_BASE + RA_USBFS_PIPESEL_OFFSET)
#define RA_USBFS_PIPECFG                     (R_USB_FS0_BASE + RA_USBFS_PIPECFG_OFFSET)
#define RA_USBFS_PIPEMAXP                    (R_USB_FS0_BASE + RA_USBFS_PIPEMAXP_OFFSET)
#define RA_USBFS_PIPECTR(pipe)               (R_USB_FS0_BASE + RA_USBFS_PIPECTR_OFFSET + \
                                             (((pipe) - 1) * 2))
#define RA_USBFS_PIPE1TRE                    (R_USB_FS0_BASE + RA_USBFS_PIPE1TRE_OFFSET)
#define RA_USBFS_PIPE1TRN                    (R_USB_FS0_BASE + RA_USBFS_PIPE1TRN_OFFSET)
#define RA_USBFS_PHYSLEW                     (R_USB_FS0_BASE + RA_USBFS_PHYSLEW_OFFSET)
#define RA_USBFS_DPUSR0R_FS                  (R_USB_FS0_BASE + RA_USBFS_DPUSR0R_FS_OFFSET)

/* FIFO port windows: 16-bit access at the base address; the 8-bit window
 * for the odd tail byte is the same base address after MBW=8 (RX65N
 * usb_pstd_write_fifo/read model; FSP pipe_write/read_packet).  Byte
 * reads are always at the base address.
 */

#define RA_USBFS_CFIFO16                     (R_USB_FS0_BASE + RA_USBFS_CFIFO_OFFSET)
#define RA_USBFS_CFIFO8                      (R_USB_FS0_BASE + RA_USBFS_CFIFO_OFFSET)
#define RA_USBFS_D0FIFO16                    (R_USB_FS0_BASE + RA_USBFS_D0FIFO_OFFSET)
#define RA_USBFS_D0FIFO8                     (R_USB_FS0_BASE + RA_USBFS_D0FIFO_OFFSET)

/* SYSCFG bits (CMSIS :18209-18235) */

#define RA_USBFS_SYSCFG_USBE                 (1 << 0)  /* USB operation enable */
#define RA_USBFS_SYSCFG_DMRPU                (1 << 3)  /* D- pull-up (LS) */
#define RA_USBFS_SYSCFG_DPRPU                (1 << 4)  /* D+ pull-up = device attach */
#define RA_USBFS_SYSCFG_DRPD                 (1 << 5)  /* D+/D- pull-down (host) */
#define RA_USBFS_SYSCFG_DCFM                 (1 << 6)  /* 1 = host, 0 = device */
#define RA_USBFS_SYSCFG_CNEN                 (1 << 8)  /* Single-ended receiver enable */
#define RA_USBFS_SYSCFG_SCKE                 (1 << 10) /* 48 MHz clock enable (read-back) */

/* DVSTCTR0 bits (CMSIS :18358) */

#define RA_USBFS_DVSTCTR0_RHST_SHIFT         (0)
#define RA_USBFS_DVSTCTR0_RHST_MASK          (7 << 0)  /* Reset-result speed */
#define RA_USBFS_DVSTCTR0_RHST_NONE          (0)
#define RA_USBFS_DVSTCTR0_RHST_LS            (1)
#define RA_USBFS_DVSTCTR0_RHST_FS            (2)
#define RA_USBFS_DVSTCTR0_WKUP               (1 << 8)  /* Remote wakeup output */

/* CFIFOSEL / DxFIFOSEL bits (CMSIS :18325) */

#define RA_USBFS_FIFOSEL_CURPIPE_MASK        (0x000f)  /* Pipe for this FIFO port */
#define RA_USBFS_FIFOSEL_ISEL                (1 << 5)  /* CFIFO/DCP direction: 1 = IN */
#define RA_USBFS_FIFOSEL_BIGEND              (1 << 8)
#define RA_USBFS_FIFOSEL_MBW_8               (0 << 10) /* Access width 8 bit */
#define RA_USBFS_FIFOSEL_MBW_16              (1 << 10)
#define RA_USBFS_FIFOSEL_MBW_32              (2 << 10)
#define RA_USBFS_FIFOSEL_MBW_MASK            (3 << 10)
#define RA_USBFS_FIFOSEL_DREQE               (1 << 12) /* DMA/DTC request enable */
#define RA_USBFS_FIFOSEL_DCLRM               (1 << 13) /* Auto buffer clear on DTLN=0 */
#define RA_USBFS_FIFOSEL_REW                 (1 << 14)
#define RA_USBFS_FIFOSEL_RCNT                (1 << 15) /* Read-count mode (pipe0 status) */

/* CFIFOCTR / DxFIFOCTR bits (CMSIS :18344) */

#define RA_USBFS_FIFOCTR_DTLN_MASK           (0x0fff)  /* Received data length */
#define RA_USBFS_FIFOCTR_FRDY                (1 << 13) /* FIFO port ready */
#define RA_USBFS_FIFOCTR_BCLR                (1 << 14) /* Write 1: clear buffer */
#define RA_USBFS_FIFOCTR_BVAL                (1 << 15) /* Write 1: buffer valid (short/zero packet) */

/* INTENB0 / INTSTS0 bits (CMSIS :18426 / :18563) */

#define RA_USBFS_INT_BRDYE                   (1 << 8)  /* Buffer ready */
#define RA_USBFS_INT_NRDYE                   (1 << 9)  /* Buffer not ready */
#define RA_USBFS_INT_BEMPE                   (1 << 10) /* Buffer empty */
#define RA_USBFS_INT_CTRE                    (1 << 11) /* Control stage transition */
#define RA_USBFS_INT_DVSE                    (1 << 12) /* Device state transition */
#define RA_USBFS_INT_SOFE                    (1 << 13) /* Frame number update */
#define RA_USBFS_INT_RSME                    (1 << 14) /* Resume */
#define RA_USBFS_INT_VBSE                    (1 << 15) /* VBUS */

#define RA_USBFS_INTSTS0_CTSQ_MASK           (7 << 0)  /* Control transfer stage */
#define RA_USBFS_INTSTS0_VALID               (1 << 3)  /* Setup packet pending */
#define RA_USBFS_INTSTS0_DVSQ_MASK           (7 << 4)  /* Device state */
#define RA_USBFS_INTSTS0_VBSTS               (1 << 7)  /* VBUS present */
#define RA_USBFS_INTSTS0_BRDY                (1 << 8)
#define RA_USBFS_INTSTS0_NRDY                (1 << 9)
#define RA_USBFS_INTSTS0_BEMP                (1 << 10)
#define RA_USBFS_INTSTS0_CTRT                (1 << 11)
#define RA_USBFS_INTSTS0_DVST                (1 << 12)
#define RA_USBFS_INTSTS0_SOFR                (1 << 13)
#define RA_USBFS_INTSTS0_RESM                (1 << 14)
#define RA_USBFS_INTSTS0_VBINT               (1 << 15)

/* INTSTS0.CTSQ control transfer stages (HW manual 32.2.22) */

#define RA_USBFS_CTSQ_IDST                   (0)       /* Idle or setup stage */
#define RA_USBFS_CTSQ_RDDS                   (1)       /* Control read data stage */
#define RA_USBFS_CTSQ_RDSS                   (2)       /* Control read status stage */
#define RA_USBFS_CTSQ_WRDS                   (3)       /* Control write data stage */
#define RA_USBFS_CTSQ_WRSS                   (4)       /* Control write status stage */
#define RA_USBFS_CTSQ_WRND                   (5)       /* Control write no-data status */
#define RA_USBFS_CTSQ_SQERR                  (6)       /* Control transfer error */

/* INTSTS0.DVSQ device states (HW manual 32.2.22) */

#define RA_USBFS_DVSQ_POWERED                (0)
#define RA_USBFS_DVSQ_DEFAULT                (1)       /* Bus reset done */
#define RA_USBFS_DVSQ_ADDRESS                (2)       /* Address set (USBADDR valid) */
#define RA_USBFS_DVSQ_CONFIGURED             (3)
#define RA_USBFS_DVSQ_SUSP_POWERED           (4)
#define RA_USBFS_DVSQ_SUSP_DEFAULT           (5)
#define RA_USBFS_DVSQ_SUSP_ADDRESS           (6)
#define RA_USBFS_DVSQ_SUSP_CONFIGURED        (7)

/* DCPCTR / PIPE_CTR bits (CMSIS :18728-18861) */

#define RA_USBFS_PIPECTR_PID_MASK            (3 << 0)  /* Pipe response state */
#define RA_USBFS_PIPECTR_PID_NAK             (0 << 0)
#define RA_USBFS_PIPECTR_PID_BUF             (1 << 0)
#define RA_USBFS_PIPECTR_PID_STALL           (2 << 0)
#define RA_USBFS_PIPECTR_CCPL                (1 << 2)  /* Write 1: complete status stage */
#define RA_USBFS_PIPECTR_SQMON               (1 << 6)  /* Data sequence monitor (RO) */
#define RA_USBFS_PIPECTR_SQSET               (1 << 7)  /* Write 1: set sequence DATA1 */
#define RA_USBFS_PIPECTR_SQCLR               (1 << 8)  /* Write 1: set sequence DATA0 */
#define RA_USBFS_PIPECTR_ACLRM               (1 << 9)  /* Write 1-0: clear pipe buffer */
#define RA_USBFS_PIPECTR_INBUFM              (1 << 14) /* IN buffer monitor (DCPCTR/PIPEnCTR) */
#define RA_USBFS_PIPECTR_BSTS                (1 << 15) /* BRDY response status */

/* PIPE_TR bits (CMSIS :18889; PIPE1TRN/TRE pairs, pipes 1-5) */

#define RA_USBFS_PIPETRE_TRENB               (1 << 9)  /* Transaction counter enable */
#define RA_USBFS_PIPETRE_TRCLR               (1 << 8)  /* Write 1: clear transaction counter */

/* PIPECFG bits (CMSIS :18798) */

#define RA_USBFS_PIPECFG_EPNUM_MASK          (0x000f)  /* Endpoint number */
#define RA_USBFS_PIPECFG_DIR_IN              (1 << 4)  /* 1 = IN, 0 = OUT */
#define RA_USBFS_PIPECFG_SHTNAK              (1 << 7)  /* NAK on short OUT packet */
#define RA_USBFS_PIPECFG_CNTMD               (1 << 8)  /* Continuous transfer mode */
#define RA_USBFS_PIPECFG_DBLB                (1 << 9)  /* Double buffer mode */
#define RA_USBFS_PIPECFG_BFRE                (1 << 10) /* BRDY on buffer ready (OUT) */
#define RA_USBFS_PIPECFG_TYPE_BULK           (1 << 14)
#define RA_USBFS_PIPECFG_TYPE_INT            (2 << 14)
#define RA_USBFS_PIPECFG_TYPE_ISO            (3 << 14)
#define RA_USBFS_PIPECFG_TYPE_MASK           (3 << 14)

/* DCPMAXP / PIPEMAXP */

#define RA_USBFS_MAXP_MXPS_MASK              (0x007f)  /* DCP max packet size */
#define RA_USBFS_PIPEMAXP_MXPS_MASK          (0x01ff)  /* Pipe max packet size */

/* PHYSLEW (32-bit) and DPUSR0R_FS (32-bit, FSP physical_init :1670-1673) */

#define RA_USBFS_PHYSLEW_VALUE               (0x5)     /* PHY cross-point trim */
#define RA_USBFS_DPUSR0R_FS_FIXPHY0          (1 << 4)  /* Transceiver output fix */

/* DCP */
#define RA_USBFS_PIPE0                       (0)
#define RA_USBFS_DCP_MXPS                    (64)      /* Control pipe max packet */

/* Pipe classes (HW manual 32.3.4.2: 1-2 bulk or iso, 3-5 bulk, 6-9
 * interrupt; FSP find_pipe r_usb_device.c:673-706).  Endpoint numbers
 * are free per pipe; the fixed pipe buffer RAM needs no PIPEBUF setup
 * on USBFS.
 */

#define RA_USBFS_NPIPES                      (10)      /* DCP + pipes 1-9 */
#define RA_USBFS_PIPE_BULK_FIRST             (1)
#define RA_USBFS_PIPE_BULK_LAST              (5)
#define RA_USBFS_PIPE_INT_FIRST              (6)
#define RA_USBFS_PIPE_INT_LAST               (9)
#define RA_USBFS_PIPE_ISO_FIRST              (1)
#define RA_USBFS_PIPE_ISO_LAST               (2)

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_USBFS_H */
