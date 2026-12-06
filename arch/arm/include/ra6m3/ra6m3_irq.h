/****************************************************************************
 * arch/arm/include/ra6m3/ra6m3_irq.h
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

/* This file should never be included directly but, rather,
 * only indirectly through nuttx/irq.h
 */

#ifndef __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H
#define __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <arch/ra6m3/chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The ICU.IELSRn register selects the peripheral event delivered on
 * external interrupt line n; the NVIC external interrupt number equals the
 * IELSR channel number.
 */

/* Total number of IRQ numbers */
#  define RA_IRQ_IELSR0       (RA_IRQ_FIRST + 0)   /* 0:  Event selected in the ICU.IELSR0 register */
#  define RA_IRQ_IELSR1       (RA_IRQ_FIRST + 1)   /* 1:  Event selected in the ICU.IELSR1 register */
#  define RA_IRQ_IELSR2       (RA_IRQ_FIRST + 2)   /* 2:  Event selected in the ICU.IELSR2 register */
#  define RA_IRQ_IELSR3       (RA_IRQ_FIRST + 3)   /* 3:  Event selected in the ICU.IELSR3 register */
#  define RA_IRQ_IELSR4       (RA_IRQ_FIRST + 4)   /* 4:  Event selected in the ICU.IELSR4 register */
#  define RA_IRQ_IELSR5       (RA_IRQ_FIRST + 5)   /* 5:  Event selected in the ICU.IELSR5 register */
#  define RA_IRQ_IELSR6       (RA_IRQ_FIRST + 6)   /* 6:  Event selected in the ICU.IELSR6 register */
#  define RA_IRQ_IELSR7       (RA_IRQ_FIRST + 7)   /* 7:  Event selected in the ICU.IELSR7 register */
#  define RA_IRQ_IELSR8       (RA_IRQ_FIRST + 8)   /* 8:  Event selected in the ICU.IELSR8 register */
#  define RA_IRQ_IELSR9       (RA_IRQ_FIRST + 9)   /* 9:  Event selected in the ICU.IELSR9 register */
#  define RA_IRQ_IELSR10      (RA_IRQ_FIRST + 10)  /* 10:  Event selected in the ICU.IELSR10 register */
#  define RA_IRQ_IELSR11      (RA_IRQ_FIRST + 11)  /* 11:  Event selected in the ICU.IELSR11 register */
#  define RA_IRQ_IELSR12      (RA_IRQ_FIRST + 12)  /* 12:  Event selected in the ICU.IELSR12 register */
#  define RA_IRQ_IELSR13      (RA_IRQ_FIRST + 13)  /* 13:  Event selected in the ICU.IELSR13 register */
#  define RA_IRQ_IELSR14      (RA_IRQ_FIRST + 14)  /* 14:  Event selected in the ICU.IELSR14 register */
#  define RA_IRQ_IELSR15      (RA_IRQ_FIRST + 15)  /* 15:  Event selected in the ICU.IELSR15 register */
#  define RA_IRQ_IELSR16      (RA_IRQ_FIRST + 16)  /* 16:  Event selected in the ICU.IELSR16 register */
#  define RA_IRQ_IELSR17      (RA_IRQ_FIRST + 17)  /* 17:  Event selected in the ICU.IELSR17 register */
#  define RA_IRQ_IELSR18      (RA_IRQ_FIRST + 18)  /* 18:  Event selected in the ICU.IELSR18 register */
#  define RA_IRQ_IELSR19      (RA_IRQ_FIRST + 19)  /* 19:  Event selected in the ICU.IELSR19 register */
#  define RA_IRQ_IELSR20      (RA_IRQ_FIRST + 20)  /* 20:  Event selected in the ICU.IELSR20 register */
#  define RA_IRQ_IELSR21      (RA_IRQ_FIRST + 21)  /* 21:  Event selected in the ICU.IELSR21 register */
#  define RA_IRQ_IELSR22      (RA_IRQ_FIRST + 22)  /* 22:  Event selected in the ICU.IELSR22 register */
#  define RA_IRQ_IELSR23      (RA_IRQ_FIRST + 23)  /* 23:  Event selected in the ICU.IELSR23 register */
#  define RA_IRQ_IELSR24      (RA_IRQ_FIRST + 24)  /* 24:  Event selected in the ICU.IELSR24 register */
#  define RA_IRQ_IELSR25      (RA_IRQ_FIRST + 25)  /* 25:  Event selected in the ICU.IELSR25 register */
#  define RA_IRQ_IELSR26      (RA_IRQ_FIRST + 26)  /* 26:  Event selected in the ICU.IELSR26 register */
#  define RA_IRQ_IELSR27      (RA_IRQ_FIRST + 27)  /* 27:  Event selected in the ICU.IELSR27 register */
#  define RA_IRQ_IELSR28      (RA_IRQ_FIRST + 28)  /* 28:  Event selected in the ICU.IELSR28 register */
#  define RA_IRQ_IELSR29      (RA_IRQ_FIRST + 29)  /* 29:  Event selected in the ICU.IELSR29 register */
#  define RA_IRQ_IELSR30      (RA_IRQ_FIRST + 30)  /* 30:  Event selected in the ICU.IELSR30 register */
#  define RA_IRQ_IELSR31      (RA_IRQ_FIRST + 31)  /* 31:  Event selected in the ICU.IELSR31 register */
#  define RA_IRQ_NEXTINT      (32)

/* SCI9: classic SCI, IELSR events 0x1AA-0x1AD (RXI/TXI/TEI/ERI) */

#if defined(CONFIG_RA_HAVE_SCI9_UART)
#define SCI9_RXI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive data full */
#define SCI9_TXI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit data empty */
#define SCI9_TEI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit end */
#define SCI9_ERI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive error */
#endif

/* SCI3: classic SCI, IELSR events 0x186-0x189 (RXI/TXI/TEI/ERI,
 * ra6m3_icu.h:77-80). Kept after the SCI9 block so SCI9's soft-allocated
 * IELSR channels stay stable when SCI3 is enabled; R3 polls, nothing
 * wires these yet.
 */

#if defined(CONFIG_RA_HAVE_SCI3_SPI)
#define SCI3_RXI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive data full */
#define SCI3_TXI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit data empty */
#define SCI3_TEI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit end */
#define SCI3_ERI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive error */
#endif

/* IIC0: the common ra_iic.c consumes these as .rxirq/.txirq/.teirq/.erirq
 * (events EVENT_IIC0_RXI..ERI, ra6m3_icu.h).  Kept after the SCI9/SCI3
 * blocks so existing soft-allocated IELSR channels stay stable.
 */

#if defined(CONFIG_RA_HAVE_IIC0)
#define IIC0_RXI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive data full */
#define IIC0_TXI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit data empty */
#define IIC0_TEI   (RA_IRQ_FIRST + __COUNTER__)  /* Transmit end */
#define IIC0_ERI   (RA_IRQ_FIRST + __COUNTER__)  /* Receive error */
#endif

/* SDHI1: single access event (0x1CB, ra6m3_icu.h) for the SD host
 * interrupt model: responses complete by register polling, the access
 * interrupt carries the data phase (buffer requests + access end).  The
 * IELSR slot is pinned, not __COUNTER__-allocated: a __COUNTER__ macro
 * expands at each use, so call sites in one translation unit would get
 * different slots (the ra_glcdc.c board-fixed-slot idiom).  Layout:
 * slots 0-3 SCI9, 4-7 SCI3, 8-11 IIC0 (soft-allocated); on rtt_hmi the
 * board-fixed slots are 12 touch CTP, 13 GLCDC line detect, 15 RW007,
 * so SDHI1_ACCS takes 14.
 */

#if defined(CONFIG_RA_HAVE_SDHI1)
#define SDHI1_ACCS (RA_IRQ_FIRST + 14)  /* Card access */
#endif

/* DMAC0: transfer-end event (0x020, ra6m3_icu.h) for the common DMAC
 * driver (ra_dmac.c).  The IELSR slot is pinned, not __COUNTER__-allocated
 * (see the SDHI1_ACCS note).  The DMA request itself costs NO slot: it
 * rides ICU.DELSRn, a private per-channel event selector.  Full slot map
 * on rtt_hmi: 0-3 SCI9, 4-7 SCI3, 8-11 IIC0 (soft-allocated); board-fixed
 * 12 touch CTP, 13 GLCDC line detect, 14 SDHI1_ACCS, 15 RW007 INT; first
 * free slot 16 goes to DMAC0_INT.
 */

#if defined(CONFIG_RA_DMAC)
#define DMAC0_INT  (RA_IRQ_FIRST + 16)  /* DMAC channel 0 transfer end */
#endif

/* ETHERC0/EDMAC0: the single EINT event (0x163, ra6m3_icu.h) coalesces
 * every EDMAC status (EESR) and ETHERC status (ECSR/ECI) factor, so the
 * whole driver costs one pinned IELSR slot.  The IELSR slot is pinned,
 * not __COUNTER__-allocated (see the SDHI1_ACCS note).  Full slot map on
 * rtt_hmi: 0-3 SCI9, 4-7 SCI3, 8-11 IIC0 (soft-allocated); board-fixed
 * 12 touch CTP, 13 GLCDC line detect, 14 SDHI1_ACCS, 15 RW007 INT,
 * 16 DMAC0_INT; first free slot 17 goes to EDMAC0_EINT.
 */

#if defined(CONFIG_RA_ETHER)
#define EDMAC0_EINT  (RA_IRQ_FIRST + 17)  /* ETHERC0/EDMAC0 status */
#endif

/* USBFS device controller: the main INTSTS0 interrupt (0x061,
 * ra6m3_icu.h) carries every device factor (VBINT/RESM/DVST/CTRT + the
 * BRDY/NRDY/BEMP per-pipe summaries), and the separate RESUME event
 * (0x062) is an optional wake line: FSP attaches both (usbd_cfg_t irq /
 * irq_r, r_usb_device_api.h:110-125).  The IELSR slots are pinned, not
 * __COUNTER__-allocated (see the SDHI1_ACCS note).  Full slot map on
 * rtt_hmi: 0-3 SCI9, 4-7 SCI3, 8-11 IIC0 (soft-allocated); board-fixed
 * 12 touch CTP, 13 GLCDC line detect, 14 SDHI1_ACCS, 15 RW007 INT,
 * 16 DMAC0_INT, 17 EDMAC0_EINT; first free slot 18 goes to USBFS_INT,
 * 19 to USBFS_RESUME.  Free after USBFS: 20-31.  The FIFO DMA/DTC
 * request events (0x05F/0x060) need no slot: they ride ICU.DELSRn.
 */

#if defined(CONFIG_RA_USBDEV)
#define USBFS_INT    (RA_IRQ_FIRST + 18)  /* USBFS INTSTS0 interrupt */
#if defined(CONFIG_RA_USBDEV_RESUME_IRQ)
#define USBFS_RESUME (RA_IRQ_FIRST + 19)  /* USBFS resume interrupt */
#endif
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__
#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif
#endif

#endif /* __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H */
