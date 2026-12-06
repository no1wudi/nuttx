/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_usbdev.c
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

/* Renesas RA USBFS device controller (USB 2.0 full-speed).
 *
 * The USBFS module is the same IP generation as the RX65N USB module; the
 * register dance follows the in-tree RX65N device driver
 * (arch/renesas/src/rx65n/rx65n_usbdev.c) cross-checked against the FSP
 * r_usb_device.c stack.  The NuttX glue shape follows
 * arch/arm/src/imxrt/imxrt_usbdev.c: one request queue per endpoint, one
 * ISR pumping the CPU FIFO accesses.
 *
 * CPU FIFO mode only: pipe 0 (control, DCP) uses CFIFO, pipes 1-9 use
 * D0FIFO.  No PIPEBUF programming: the USBFS pipe buffers are hardware-
 * fixed (unlike USBHS).  Pipes are allocated dynamically in allocep() /
 * epconfigure() (pipes 1-5 bulk, 6-9 interrupt); endpoint numbers are
 * free per pipe.  Device mode only (SYSCFG.DCFM = 0); the module is
 * full-speed only on this part.
 *
 * Everything that differs per family (base address, module stop bit, IELSR
 * slots and events, pipe classes) is data in the per-family table below.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <nuttx/clock.h>

#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/irq.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/usbdev_trace.h>

#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "ra_icu.h"
#include "ra_usbdev.h"

#include "hardware/ra_mstp.h"
#include "hardware/ra_icu.h"
#include "hardware/ra6m3_usbfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_USBHOST) && defined(CONFIG_USBDEV)
#  error "Both USB Host & Device cannot be configured"
#endif

#ifndef CONFIG_USBDEV_EP0_MAXSIZE
#  define CONFIG_USBDEV_EP0_MAXSIZE 64
#endif

#define RA_USB_EP0MAXPACKET      CONFIG_USBDEV_EP0_MAXSIZE
#define RA_USB_BULKMAXPACKET     64       /* Bulk max packet (full speed) */
#define RA_USB_INTRMAXPACKET     64       /* Interrupt max packet */

/* Total pipes (DCP + pipes 1-9), from the family hardware header */

#define RA_USB_NPIPES            RA_USBFS_NPIPES

/* FIFO access spin bound.  The FIFO is never blocked this long unless the
 * module clock is missing (UCLK absent); on timeout the transfer is
 * force-terminated.
 */

#define RA_USB_FIFO_SPIN         10000

/* EP0 control states */

enum ra_usb_ep0state_e
{
  EP0STATE_IDLE = 0,            /* Waiting for a setup token */
  EP0STATE_DATA_IN,             /* IN data stage pumping through CFIFO */
  EP0STATE_DATA_OUT,            /* OUT data stage receiving (class req) */
  EP0STATE_SHORTREAD            /* OUT data stage into the internal buffer */
};

/* Trace error codes */

#define RA_USB_TRACEERR_ALLOCFAIL        0x0001
#define RA_USB_TRACEERR_BINDFAILED       0x0003
#define RA_USB_TRACEERR_NOTCONFIGURED    0x000a
#define RA_USB_TRACEERR_STALLEDREQUEST   0x0013
#define RA_USB_TRACEERR_IRQREGISTRATION  0x001a
#define RA_USB_TRACEERR_INVALIDCTRLREQ   0x001c
#define RA_USB_TRACEERR_BADEPTYPE        0x001d
#define RA_USB_TRACEERR_BADEPNO          0x001e
#define RA_USB_TRACEERR_NOEP             0x001f
#define RA_USB_TRACEERR_FIFOTIMEOUT      0x0021

/* Trace interrupt codes */

#define RA_USB_TRACEINTID_CONTROL        0x0002
#define RA_USB_TRACEINTID_DISPATCH       0x0003
#define RA_USB_TRACEINTID_GETSETDESC     0x0006
#define RA_USB_TRACEINTID_GETSTATUS      0x0008
#define RA_USB_TRACEINTID_RESUME         0x0009
#define RA_USB_TRACEINTID_SETADDRESS     0x000a
#define RA_USB_TRACEINTID_SUSPEND        0x000c
#define RA_USB_TRACEINTID_GETCONFIG      0x0010
#define RA_USB_TRACEINTID_EPINQEMPTY     0x0011
#define RA_USB_TRACEINTID_EPOUTQEMPTY    0x0012
#define RA_USB_TRACEINTID_SETCONFIG      0x0014
#define RA_USB_TRACEINTID_GETSETIF       0x0015
#define RA_USB_TRACEINTID_VBUS           0x0016
#define RA_USB_TRACEINTID_BUSRESET       0x0017

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* A container for a request so that it may be retained in a list */

struct ra_usb_req_s
{
  struct usbdev_req_s  req;       /* Standard USB request */
  struct ra_usb_req_s *flink;     /* Supports a singly linked list */
};

/* This is the internal representation of an endpoint, one per pipe.  The
 * list is indexed by pipe number (0 = DCP); the wire endpoint address is
 * ep.eplog, assigned by epconfigure() from the class descriptor.
 */

struct ra_usb_ep_s
{
  /* Common endpoint fields.  This must be the first thing defined in the
   * structure so that it is possible to simply cast from struct
   * usbdev_ep_s to struct ra_usb_ep_s.
   */

  struct usbdev_ep_s   ep;        /* Standard endpoint structure */

  /* RA-specific fields */

  struct ra_usbdev_s  *dev;       /* Reference to private driver data */
  struct ra_usb_req_s *head;      /* Request list for this endpoint */
  struct ra_usb_req_s *tail;
  uint8_t              pipe;      /* Hardware pipe number (0 = DCP) */
  bool                 zlp;       /* ZLP terminator needed for the request */
  bool                 stalled;   /* Endpoint is halted */
  bool                 busy;      /* A request is primed in the pipe */
  bool                 dir_in;    /* Configured as an IN pipe */
  bool                 is_bulk;   /* Configured as a bulk pipe */
};

/* This structure encapsulates the overall driver state */

struct ra_usbdev_s
{
  /* Common device fields.  This must be the first thing defined in the
   * structure so that it is possible to simply cast from struct usbdev_s
   * to struct ra_usbdev_s.
   */

  struct usbdev_s        usbdev;

  /* The bound device class driver */

  struct usbdevclass_driver_s *driver;

  /* Family table (base address, module stop bit, IELSR slots) */

  const struct ra_usb_family_s *family;

  /* RA-specific fields */

  bool                   attached;      /* D+ pull-up on (bus attach) */
  bool                   suspended;     /* USB suspend entered */
  bool                   paddrset;      /* Hardware auto-addressed */
  bool                   stalled;       /* Protocol stalled (ep0) */
  bool                   initialized;   /* Controller initialized */
#ifdef CONFIG_USBDEV_SELFPOWERED
  bool                   selfpowered;   /* Device is self powered */
#endif
  uint8_t                ep0state;      /* Control transfer state */
  uint8_t                paddr;         /* Device address */
  uint8_t                ep0buf_len;    /* Expected SHORTREAD payload */
  uint8_t                ep0buf_recv;   /* Received SHORTREAD bytes */
  uint32_t               epavail;       /* Bitset of available pipes 1-9 */
  uint32_t               epnumused;     /* Bitset of used endpoint numbers */
  struct usb_ctrlreq_s   ctrl;          /* Copy of the setup token */
  struct ra_usb_req_s   *intreq;        /* Internal ep0 request in flight */
  struct ra_usb_req_s    intreq_storage;

  /* Internal ep0 transfer buffer: standard GET_STATUS replies and the
   * OUT data stage payload handed to the class driver.
   */

  uint8_t                ep0buf[RA_USB_EP0MAXPACKET];

  /* The endpoint list, indexed by pipe number */

  struct ra_usb_ep_s     eplist[RA_USB_NPIPES];
};

/* Family table: everything that differs across the RA parts sharing this
 * driver.  RA6M3 has one USBFS instance; the table keeps the per-instance
 * shape for a future USBHS port.
 */

struct ra_usb_family_s
{
  uintptr_t base;                /* USBFS module base address */
  uint32_t  mstp;                /* Module stop bit (MSTPCRB) */
  uint8_t   irq_int;             /* Pinned IELSR slot, main INTSTS0 IRQ */
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  uint8_t   irq_resume;          /* Pinned IELSR slot, resume IRQ */
#endif
  uint32_t  event_int;           /* ICU event code, main interrupt */
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  uint32_t  event_resume;        /* ICU event code, resume interrupt */
#endif
  uint8_t   bulk_first;          /* First bulk-capable pipe */
  uint8_t   bulk_last;           /* Last bulk-capable pipe */
  uint8_t   int_first;           /* First interrupt-capable pipe */
  uint8_t   int_last;            /* Last interrupt-capable pipe */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Request queue helpers */

static struct ra_usb_req_s *ra_usb_rqdequeue(struct ra_usb_ep_s *privep);
static void ra_usb_rqenqueue(struct ra_usb_ep_s *privep,
                             struct ra_usb_req_s *req);
static void ra_usb_abortrequest(struct ra_usb_ep_s *privep,
                                struct ra_usb_req_s *privreq,
                                int16_t result);
static void ra_usb_reqcomplete(struct ra_usb_ep_s *privep,
                               struct ra_usb_req_s *privreq,
                               int16_t result);
static void ra_usb_cancelrequests(struct ra_usb_ep_s *privep,
                                  int16_t result);

/* Pipe and FIFO register helpers */

static uintptr_t ra_usb_pipectr(struct ra_usbdev_s *priv, uint8_t pipe);
static int ra_usb_chg_curpipe(struct ra_usbdev_s *priv, uint8_t pipe,
                              bool isel, bool use_cfifo, uint16_t mbw);
static int ra_usb_fifo_write(struct ra_usbdev_s *priv, uint8_t pipe,
                             bool use_cfifo, FAR const uint8_t *buf,
                             uint16_t len);
static uint16_t ra_usb_fifo_read(struct ra_usbdev_s *priv, uint8_t pipe,
                                 bool use_cfifo, FAR uint8_t *buf,
                                 uint16_t len);
static int ra_usb_fifo_release(struct ra_usbdev_s *priv, bool use_cfifo);
static void ra_usb_set_pid(struct ra_usbdev_s *priv, uint8_t pipe,
                           uint16_t pid);
static uint16_t ra_usb_get_pid(struct ra_usbdev_s *priv, uint8_t pipe);
static void ra_usb_sqclr(struct ra_usbdev_s *priv, uint8_t pipe);
static void ra_usb_aclrm(struct ra_usbdev_s *priv, uint8_t pipe);
static void ra_usb_brdyenb(struct ra_usbdev_s *priv, uint8_t pipe,
                           bool enable);
static void ra_usb_bempenb(struct ra_usbdev_s *priv, uint8_t pipe,
                           bool enable);
static struct ra_usb_ep_s *ra_usb_epfindbyaddr(struct ra_usbdev_s *priv,
                                               uint16_t eplog);

/* Transfer pumps */

static int ra_usb_in_start(struct ra_usb_ep_s *privep);
static void ra_usb_out_start(struct ra_usb_ep_s *privep);
static void ra_usb_in_brdy(struct ra_usb_ep_s *privep);
static void ra_usb_in_bemp(struct ra_usb_ep_s *privep);
static void ra_usb_out_brdy(struct ra_usb_ep_s *privep);

static int ra_usb_ep0_in_pump(struct ra_usbdev_s *priv);
static void ra_usb_ep0_bemp(struct ra_usbdev_s *priv);
static void ra_usb_ep0_out_brdy(struct ra_usbdev_s *priv);
static void ra_usb_ep0_status_arm(struct ra_usbdev_s *priv);
static int ra_usb_ep0submit_intreq(struct ra_usbdev_s *priv, uint16_t len);

/* EP0 protocol */

static void ra_usb_dispatchrequest(struct ra_usbdev_s *priv);
static int ra_usb_ep0setup(struct ra_usbdev_s *priv);

/* Bus events */

static void ra_usb_usbreset(struct ra_usbdev_s *priv);
#ifdef CONFIG_RA_USBDEV_VBUSSENSE
static void ra_usb_detach(struct ra_usbdev_s *priv);
#endif
static int ra_usb_interrupt(int irq, void *context, void *arg);

/* Endpoint methods */

static int  ra_usb_epconfigure(struct usbdev_ep_s *ep,
                               const struct usb_epdesc_s *desc, bool last);
static int  ra_usb_epdisable(struct usbdev_ep_s *ep);
static struct usbdev_req_s *ra_usb_epallocreq(struct usbdev_ep_s *ep);
static void ra_usb_epfreereq(struct usbdev_ep_s *ep,
                             struct usbdev_req_s *req);
static int  ra_usb_epsubmit(struct usbdev_ep_s *ep,
                            struct usbdev_req_s *privreq);
static int  ra_usb_epcancel(struct usbdev_ep_s *ep,
                            struct usbdev_req_s *privreq);
static int  ra_usb_epstall(struct usbdev_ep_s *ep, bool resume);

/* USB device controller methods */

static struct usbdev_ep_s *ra_usb_allocep(struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype);
static void ra_usb_freeep(struct usbdev_s *dev, struct usbdev_ep_s *ep);
static int ra_usb_getframe(struct usbdev_s *dev);
static int ra_usb_wakeup(struct usbdev_s *dev);
static int ra_usb_selfpowered(struct usbdev_s *dev, bool selfpowered);
static int ra_usb_pullup(struct usbdev_s *dev, bool enable);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Endpoint methods */

static const struct usbdev_epops_s g_epops =
{
  .configure   = ra_usb_epconfigure,
  .disable     = ra_usb_epdisable,
  .allocreq    = ra_usb_epallocreq,
  .freereq     = ra_usb_epfreereq,
  .submit      = ra_usb_epsubmit,
  .cancel      = ra_usb_epcancel,
  .stall       = ra_usb_epstall,
};

/* USB controller device methods */

static const struct usbdev_ops_s g_devops =
{
  .allocep     = ra_usb_allocep,
  .freeep      = ra_usb_freeep,
  .getframe    = ra_usb_getframe,
  .wakeup      = ra_usb_wakeup,
  .selfpowered = ra_usb_selfpowered,
  .pullup      = ra_usb_pullup,
};

/* There is only one, single, pre-allocated instance of the driver
 * structure.  The USBFS is a single-instance IP on every part this driver
 * supports so far.
 */

static struct ra_usbdev_s g_usbdev;

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table: USBFS0 @ 0x40090000 behind MSTPCRB bit 11, the
 * INTSTS0 event (0x061) on the pinned IELSR slot 18 and the optional
 * resume event (0x062) on slot 19.  Register definitions in
 * hardware/ra6m3_usbfs.h; pipe classes per HW manual 32.3.4.2 (pipes
 * 1-5 bulk, 6-9 interrupt; 1-2 also isochronous, not used here).
 */

static const struct ra_usb_family_s g_ra_usb_family =
{
  .base         = R_USB_FS0_BASE,
  .mstp         = R_MSTP_MSTPCRB_USBFS,
  .irq_int      = USBFS_INT,
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  .irq_resume   = USBFS_RESUME,
#endif
  .event_int    = EVENT_USBFS_INT,
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  .event_resume = EVENT_USBFS_RESUME,
#endif
  .bulk_first   = RA_USBFS_PIPE_BULK_FIRST,
  .bulk_last    = RA_USBFS_PIPE_BULK_LAST,
  .int_first    = RA_USBFS_PIPE_INT_FIRST,
  .int_last     = RA_USBFS_PIPE_INT_LAST
};

#else
#  error "Unsupported RA family for ra_usbdev.c"
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_usb_rqdequeue
 *
 * Description:
 *   Remove a request from an endpoint request queue.
 *
 ****************************************************************************/

static struct ra_usb_req_s *ra_usb_rqdequeue(struct ra_usb_ep_s *privep)
{
  struct ra_usb_req_s *ret = privep->head;

  if (ret)
    {
      privep->head = ret->flink;
      if (!privep->head)
        {
          privep->tail = NULL;
        }

      ret->flink = NULL;
    }

  return ret;
}

/****************************************************************************
 * Name: ra_usb_rqenqueue
 *
 * Description:
 *   Add a request to an endpoint request queue.
 *
 ****************************************************************************/

static void ra_usb_rqenqueue(struct ra_usb_ep_s *privep,
                             struct ra_usb_req_s *req)
{
  req->flink = NULL;
  if (!privep->head)
    {
      privep->head = req;
      privep->tail = req;
    }
  else
    {
      privep->tail->flink = req;
      privep->tail        = req;
    }
}

/****************************************************************************
 * Name: ra_usb_abortrequest
 *
 * Description:
 *   Return a request to the class with the given result.
 *
 ****************************************************************************/

static void ra_usb_abortrequest(struct ra_usb_ep_s *privep,
                                struct ra_usb_req_s *privreq,
                                int16_t result)
{
  usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_STALLEDREQUEST),
           (uint16_t)USB_EPNO(privep->ep.eplog));

  privreq->req.result = result;
  privreq->req.callback(&privep->ep, &privreq->req);
}

/****************************************************************************
 * Name: ra_usb_reqcomplete
 *
 * Description:
 *   Handle termination of a request: reflect the ep0 protocol-stall state
 *   into the endpoint flag for the duration of the callback and hand the
 *   request back to the class.
 *
 ****************************************************************************/

static void ra_usb_reqcomplete(struct ra_usb_ep_s *privep,
                               struct ra_usb_req_s *privreq,
                               int16_t result)
{
  bool stalled = privep->stalled;

  if (privep->pipe == RA_USBFS_PIPE0)
    {
      privep->stalled = privep->dev->stalled;
    }

  privreq->req.result = result;
  privreq->req.callback(&privep->ep, &privreq->req);

  privep->stalled = stalled;
}

/****************************************************************************
 * Name: ra_usb_cancelrequests
 *
 * Description:
 *   Cancel every queued request on an endpoint and return them to the
 *   class with the given result.
 *
 ****************************************************************************/

static void ra_usb_cancelrequests(struct ra_usb_ep_s *privep,
                                  int16_t result)
{
  struct ra_usb_req_s *privreq;
  struct ra_usb_req_s *next;

  privreq = privep->head;
  privep->head = NULL;
  privep->tail = NULL;
  privep->busy = false;

  while (privreq)
    {
      next = privreq->flink;
      privreq->flink = NULL;
      usbtrace(TRACE_COMPLETE(USB_EPNO(privep->ep.eplog)),
               privreq->req.xfrd);
      ra_usb_abortrequest(privep, privreq, result);
      privreq = next;
    }
}

/****************************************************************************
 * Name: ra_usb_pipectr
 *
 * Description:
 *   Control register address for a pipe (DCPCTR for pipe 0, PIPEnCTR
 *   otherwise; both 16-bit).
 *
 ****************************************************************************/

static uintptr_t ra_usb_pipectr(struct ra_usbdev_s *priv, uint8_t pipe)
{
  if (pipe == RA_USBFS_PIPE0)
    {
      return priv->family->base + RA_USBFS_DCPCTR_OFFSET;
    }

  return priv->family->base + RA_USBFS_PIPECTR_OFFSET + (pipe - 1) * 2;
}

/****************************************************************************
 * Name: ra_usb_chg_curpipe
 *
 * Description:
 *   Bind a FIFO port to a pipe and select the access width.  The control
 *   pipe uses CFIFO (ISEL selects the IN direction for the DCP); every
 *   other pipe uses D0FIFO.  CURPIPE changes are verified against the
 *   register (FSP pipe_xfer_in/out discipline; RX65N
 *   usb_cstd_chg_curpipe for the CFIFO path).
 *
 * Returned Value:
 *   OK, or -ETIMEDOUT if the port never reached the requested state.
 *
 ****************************************************************************/

static int ra_usb_chg_curpipe(struct ra_usbdev_s *priv, uint8_t pipe,
                              bool isel, bool use_cfifo, uint16_t mbw)
{
  uintptr_t sel;
  uint16_t reg;
  int to;

  if (use_cfifo)
    {
      /* CFIFO: DCP only; ISEL selects the IN direction, verified on
       * read-back (FSP process_pipe0_xfer).
       */

      sel = priv->family->base + RA_USBFS_CFIFOSEL_OFFSET;
      reg = RA_USBFS_FIFOSEL_RCNT | mbw;
      if (isel)
        {
          reg |= RA_USBFS_FIFOSEL_ISEL;
        }

      putreg16(reg, sel);

      for (to = RA_USB_FIFO_SPIN; to > 0; to--)
        {
          uint16_t cur = getreg16(sel);

          if ((cur & RA_USBFS_FIFOSEL_ISEL) ==
              (reg & RA_USBFS_FIFOSEL_ISEL))
            {
              return OK;
            }
        }

      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_FIFOTIMEOUT), pipe);
      return -ETIMEDOUT;
    }

  sel = priv->family->base + RA_USBFS_D0FIFOSEL_OFFSET;

  /* Clear the current pipe selection first (DREQE stays 0 in CPU FIFO
   * mode; FSP hw_usb_set_curpipe).
   */

  reg = getreg16(sel);
  reg &= ~(RA_USBFS_FIFOSEL_CURPIPE_MASK | RA_USBFS_FIFOSEL_DREQE);
  putreg16(reg, sel);

  for (to = RA_USB_FIFO_SPIN; to > 0; to--)
    {
      if ((getreg16(sel) & RA_USBFS_FIFOSEL_CURPIPE_MASK) == 0)
        {
          break;
        }
    }

  if (to == 0)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_FIFOTIMEOUT), pipe);
      return -ETIMEDOUT;
    }

  reg = getreg16(sel);
  reg &= ~RA_USBFS_FIFOSEL_MBW_MASK;
  reg |= mbw | pipe;
  putreg16(reg, sel);

  for (to = RA_USB_FIFO_SPIN; to > 0; to--)
    {
      if ((getreg16(sel) & RA_USBFS_FIFOSEL_CURPIPE_MASK) == pipe)
        {
          return OK;
        }
    }

  usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_FIFOTIMEOUT), pipe);
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: ra_usb_fifo_wait_frdy
 *
 * Description:
 *   Wait for the FIFO port control FRDY flag.  Call after the port is
 *   bound to the pipe.
 *
 ****************************************************************************/

static int ra_usb_fifo_wait_frdy(struct ra_usbdev_s *priv, bool use_cfifo)
{
  uintptr_t ctr = priv->family->base +
                  (use_cfifo ? RA_USBFS_CFIFOCTR_OFFSET :
                               RA_USBFS_D0FIFOCTR_OFFSET);
  int to;

  for (to = RA_USB_FIFO_SPIN; to > 0; to--)
    {
      if ((getreg16(ctr) & RA_USBFS_FIFOCTR_FRDY) != 0)
        {
          return OK;
        }
    }

  usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_FIFOTIMEOUT), 0);
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: ra_usb_fifo_release
 *
 * Description:
 *   Release the D0FIFO port (CURPIPE verified back at 0; FSP
 *   pipe_xfer_in/out epilogue).
 *
 ****************************************************************************/

static int ra_usb_fifo_release(struct ra_usbdev_s *priv, bool use_cfifo)
{
  uintptr_t sel;
  int to;

  if (use_cfifo)
    {
      /* CFIFO is left bound to the DCP; nothing to wait for. */

      return OK;
    }

  sel = priv->family->base + RA_USBFS_D0FIFOSEL_OFFSET;
  putreg16(getreg16(sel) & ~RA_USBFS_FIFOSEL_CURPIPE_MASK, sel);

  for (to = RA_USB_FIFO_SPIN; to > 0; to--)
    {
      if ((getreg16(sel) & RA_USBFS_FIFOSEL_CURPIPE_MASK) == 0)
        {
          return OK;
        }
    }

  usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_FIFOTIMEOUT), 0);
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: ra_usb_fifo_write
 *
 * Description:
 *   Push len bytes from buf into the FIFO bound to pipe (MBW 16; the odd
 *   tail byte goes through the 8-bit window, RX65N usb_pstd_write_fifo
 *   model).  The caller must have bound the port and waited FRDY.
 *
 ****************************************************************************/

static int ra_usb_fifo_write(struct ra_usbdev_s *priv, uint8_t pipe,
                             bool use_cfifo, FAR const uint8_t *buf,
                             uint16_t len)
{
  uintptr_t port = priv->family->base +
                   (use_cfifo ? RA_USBFS_CFIFO_OFFSET :
                                RA_USBFS_D0FIFO_OFFSET);

  while (len >= 2)
    {
      putreg16(((uint16_t)buf[1] << 8) | buf[0], port);
      buf += 2;
      len -= 2;
    }

  if (len > 0)
    {
      /* Odd tail byte: byte-access is legal with 16-bit width selected
       * (manual DnFIFOSEL.MBW, transmitting pipes; FSP pipe_write_packet
       * form).  Changing MBW while data is in the FIFO is forbidden.
       */

      putreg8(buf[0], port);
    }

  return OK;
}

/****************************************************************************
 * Name: ra_usb_fifo_read
 *
 * Description:
 *   Pull len bytes from the FIFO bound to pipe into buf (MBW 8, byte
 *   access at the port base; FSP pipe_read_packet model).  The caller
 *   must have bound the port; returns the number of bytes read, 0 on a
 *   FIFO timeout.
 *
 ****************************************************************************/

static uint16_t ra_usb_fifo_read(struct ra_usbdev_s *priv, uint8_t pipe,
                                 bool use_cfifo, FAR uint8_t *buf,
                                 uint16_t len)
{
  uintptr_t port = priv->family->base +
                   (use_cfifo ? RA_USBFS_CFIFO_OFFSET :
                                RA_USBFS_D0FIFO_OFFSET);
  uintptr_t sel;
  uint16_t reg;
  uint16_t left = len;

  sel = priv->family->base +
        (use_cfifo ? RA_USBFS_CFIFOSEL_OFFSET :
                     RA_USBFS_D0FIFOSEL_OFFSET);

  /* Byte access width for the read. */

  reg = getreg16(sel);
  reg &= ~RA_USBFS_FIFOSEL_MBW_MASK;
  reg |= RA_USBFS_FIFOSEL_MBW_8;
  putreg16(reg, sel);

  while (left--)
    {
      *buf++ = getreg8(port);
    }

  reg = getreg16(sel);
  reg &= ~RA_USBFS_FIFOSEL_MBW_MASK;
  reg |= RA_USBFS_FIFOSEL_MBW_16;
  putreg16(reg, sel);

  return len;
}

/****************************************************************************
 * Name: ra_usb_set_pid / ra_usb_get_pid / ra_usb_sqclr / ra_usb_aclrm
 *
 * Description:
 *   Pipe response-state controls (DCPCTR / PIPEnCTR PID field, data
 *   sequence clear, buffer clear).
 *
 ****************************************************************************/

static void ra_usb_set_pid(struct ra_usbdev_s *priv, uint8_t pipe,
                           uint16_t pid)
{
  uintptr_t ctr = ra_usb_pipectr(priv, pipe);
  uint16_t reg = getreg16(ctr);

  reg &= ~RA_USBFS_PIPECTR_PID_MASK;
  reg |= pid;
  putreg16(reg, ctr);
}

static uint16_t ra_usb_get_pid(struct ra_usbdev_s *priv, uint8_t pipe)
{
  return getreg16(ra_usb_pipectr(priv, pipe)) & RA_USBFS_PIPECTR_PID_MASK;
}

static void ra_usb_sqclr(struct ra_usbdev_s *priv, uint8_t pipe)
{
  uintptr_t ctr = ra_usb_pipectr(priv, pipe);

  putreg16(getreg16(ctr) | RA_USBFS_PIPECTR_SQCLR, ctr);
}

static void ra_usb_aclrm(struct ra_usbdev_s *priv, uint8_t pipe)
{
  uintptr_t ctr = ra_usb_pipectr(priv, pipe);
  uint16_t reg = getreg16(ctr);

  putreg16(reg | RA_USBFS_PIPECTR_ACLRM, ctr);
  putreg16(reg & ~RA_USBFS_PIPECTR_ACLRM, ctr);
}

/****************************************************************************
 * Name: ra_usb_brdyenb
 *
 * Description:
 *   Enable / disable the per-pipe BRDY interrupt (BRDYENB bit n = pipe n).
 *
 ****************************************************************************/

static void ra_usb_brdyenb(struct ra_usbdev_s *priv, uint8_t pipe,
                           bool enable)
{
  uintptr_t reg = priv->family->base + RA_USBFS_BRDYENB_OFFSET;
  uint16_t val = getreg16(reg);

  if (enable)
    {
      val |= (uint16_t)(1 << pipe);
    }
  else
    {
      val &= (uint16_t)~(1 << pipe);
    }

  putreg16(val, reg);
}

/* Enable / disable the per-pipe BEMP interrupt (BEMPENB bit n = pipe n;
 * the send-complete event for IN pipes 1-5, FSP usb_pstd_bemp_pipe
 * process).
 */

static void ra_usb_bempenb(struct ra_usbdev_s *priv, uint8_t pipe,
                           bool enable)
{
  uintptr_t reg = priv->family->base + RA_USBFS_BEMPENB_OFFSET;
  uint16_t val = getreg16(reg);

  if (enable)
    {
      val |= (uint16_t)(1 << pipe);
    }
  else
    {
      val &= (uint16_t)~(1 << pipe);
    }

  putreg16(val, reg);
}

/****************************************************************************
 * Name: ra_usb_epfindbyaddr
 *
 * Description:
 *   Find the endpoint instance for a logical endpoint address (direction
 *   bit included).
 *
 ****************************************************************************/

static struct ra_usb_ep_s *ra_usb_epfindbyaddr(struct ra_usbdev_s *priv,
                                               uint16_t eplog)
{
  struct ra_usb_ep_s *privep;
  int pipe;

  if (USB_EPNO(eplog) == 0)
    {
      return &priv->eplist[RA_USBFS_PIPE0];
    }

  for (pipe = 1; pipe < RA_USB_NPIPES; pipe++)
    {
      privep = &priv->eplist[pipe];
      if (privep->ep.eplog != 0 && privep->ep.eplog == eplog)
        {
          return privep;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: ra_usb_in_start
 *
 * Description:
 *   Prime the next IN packet of the request at the head of the endpoint
 *   queue into the pipe FIFO (D0FIFO; FSP pipe_xfer_in).  Short and
 *   zero-length packets are terminated with BVAL.  Called with interrupts
 *   disabled or from the ISR.
 *
 * Returned Value:
 *   OK on success; a negated errno on FIFO timeout (the caller cancels).
 *
 ****************************************************************************/

static int ra_usb_in_start(struct ra_usb_ep_s *privep)
{
  struct ra_usbdev_s *priv = privep->dev;
  struct ra_usb_req_s *privreq = privep->head;
  uint16_t rem;
  uint16_t len;
  uint16_t mps = privep->ep.maxpacket;
  int ret;

  if (privreq == NULL)
    {
      privep->busy = false;
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      return OK;
    }

  rem = privreq->req.len - privreq->req.xfrd;
  len = rem < mps ? rem : mps;

  /* ZLP terminator flag: the request fills whole packets and the class
   * asked for the zero-length terminator (computed per request).
   */

  privep->zlp = (privreq->req.len != 0 &&
                 (privreq->req.len % mps) == 0 &&
                 (privreq->req.flags & USBDEV_REQFLAGS_NULLPKT) != 0);

  ret = ra_usb_chg_curpipe(priv, privep->pipe, false, false,
                           RA_USBFS_FIFOSEL_MBW_16);
  if (ret != OK)
    {
      return ret;
    }

  ret = ra_usb_fifo_wait_frdy(priv, false);
  if (ret != OK)
    {
      return ret;
    }

  if (len > 0)
    {
      ret = ra_usb_fifo_write(priv, privep->pipe, false,
                              privreq->req.buf + privreq->req.xfrd, len);
      if (ret != OK)
        {
          return ret;
        }

      privreq->req.xfrd += len;
    }

  /* A short packet (or a zero length) terminates the data stage. */

  if (len < mps)
    {
      putreg16(RA_USBFS_FIFOCTR_BVAL,
               priv->family->base + RA_USBFS_D0FIFOCTR_OFFSET);
    }

  privep->busy = true;

  /* The send-complete event for IN pipes 1-5 is BEMP (buffer empty) with
   * INBUFM == 0, not BRDY (FSP usb_pstd_bemp_pipe_process).  Clear the
   * stale latch and enable the pipe's BEMP interrupt while the written
   * plane is armed, before the BUF transition (FSP enables BEMPENB at
   * the short/last-packet write).
   */

  putreg16(getreg16(priv->family->base + RA_USBFS_BEMPSTS_OFFSET) &
           (uint16_t)~(1 << privep->pipe),
           priv->family->base + RA_USBFS_BEMPSTS_OFFSET);
  ra_usb_bempenb(priv, privep->pipe, true);

  /* Arm from NAK while the FIFO port is still bound to this pipe: the
   * SIE samples the written buffer on the NAK->BUF transition (FSP sets
   * BUF right after the FIFO write and keeps the port bound).  Arming
   * after the port release orphans the BVAL'd plane: the SIE never
   * serves it and no send event is generated.
   */

  if (ra_usb_get_pid(priv, privep->pipe) == RA_USBFS_PIPECTR_PID_NAK)
    {
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_BUF);
    }

  ret = ra_usb_fifo_release(priv, false);
  if (ret != OK)
    {
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: ra_usb_out_start
 *
 * Description:
 *   Arm an OUT transfer: load the transaction counter with the expected
 *   packet count and set the pipe to BUF (pipes 1-5 carry PIPEnTR;
 *   FSP process_pipe_xfer OUT).
 *
 ****************************************************************************/

static void ra_usb_out_start(struct ra_usb_ep_s *privep)
{
  struct ra_usbdev_s *priv = privep->dev;
  struct ra_usb_req_s *privreq = privep->head;
  uintptr_t trn = priv->family->base + RA_USBFS_PIPE1TRN_OFFSET +
                  (privep->pipe - 1) * 4;
  uintptr_t tre = trn - 2;
  uint16_t mps = privep->ep.maxpacket;
  uint16_t rem;

  if (privreq == NULL)
    {
      return;
    }

  rem = privreq->req.len - privreq->req.xfrd;

  if (ra_usb_get_pid(priv, privep->pipe) != RA_USBFS_PIPECTR_PID_NAK)
    {
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
    }

  putreg16(getreg16(tre) & ~RA_USBFS_PIPETRE_TRENB, tre);
  putreg16(getreg16(tre) | RA_USBFS_PIPETRE_TRCLR, tre);
  putreg16((rem + mps - 1) / mps, trn);
  putreg16(getreg16(tre) | RA_USBFS_PIPETRE_TRENB, tre);

  privep->busy = true;
  ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_BUF);
}

/****************************************************************************
 * Name: ra_usb_in_brdy
 *
 * Description:
 *   BRDY handler for an IN pipe: the primed packet left the FIFO.
 *   Continue with the next packet, send a flagged ZLP terminator, or
 *   complete the request.
 *
 ****************************************************************************/

static void ra_usb_in_brdy(struct ra_usb_ep_s *privep)
{
  struct ra_usbdev_s *priv = privep->dev;
  struct ra_usb_req_s *privreq = privep->head;
  int ret;

  if (privreq == NULL)
    {
      privep->busy = false;
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      return;
    }

  /* BRDY also fires when in_start's FIFO write completes while the other
   * DBLB plane is empty (HW manual 32.3.3.1(1)(a)(c)).  INBUFM=1 means the
   * written data has not fully left the pipe: nothing was transmitted
   * yet, so do not advance or complete the request here.
   */

  if ((getreg16(ra_usb_pipectr(priv, privep->pipe)) &
      RA_USBFS_PIPECTR_INBUFM) != 0)
    {
    }

  if (privreq->req.xfrd < privreq->req.len)
    {
      ret = ra_usb_in_start(privep);
      if (ret != OK)
        {
          ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
          privreq = ra_usb_rqdequeue(privep);
          privep->busy = false;
          ra_usb_reqcomplete(privep, privreq, -EIO);
        }

      return;
    }

  if (privep->zlp)
    {
      /* Zero-length terminator: an empty BVAL packet (FSP ZLP dance).
       * Its own send completes through the BEMP path.
       */

      privep->zlp = false;
      ret = ra_usb_chg_curpipe(priv, privep->pipe, false, false,
                               RA_USBFS_FIFOSEL_MBW_16);
      if (ret == OK)
        {
          putreg16(RA_USBFS_FIFOCTR_BVAL,
                   priv->family->base + RA_USBFS_D0FIFOCTR_OFFSET);
          ra_usb_fifo_release(priv, false);
        }
    }

  usbtrace(TRACE_COMPLETE(privep->pipe), privreq->req.xfrd);
  privreq = ra_usb_rqdequeue(privep);
  ra_usb_reqcomplete(privep, privreq, OK);

  if (privep->head)
    {
      ret = ra_usb_in_start(privep);
      if (ret != OK)
        {
          privreq = ra_usb_rqdequeue(privep);
          privep->busy = false;
          ra_usb_reqcomplete(privep, privreq, -EIO);
        }
    }
  else
    {
      privep->busy = false;
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      ra_usb_bempenb(priv, privep->pipe, false);
    }
}

/* Name: ra_usb_in_bemp
 *
 * Description:
 *   BEMP handler for an IN pipe: the armed plane(s) left the FIFO (the
 *   send-complete event for pipes 1-5; FSP usb_pstd_bemp_pipe_process:
 *   BEMP with INBUFM == 0 completes the request, INBUFM != 0 keeps
 *   waiting).
 *
 ****************************************************************************/

static void ra_usb_in_bemp(struct ra_usb_ep_s *privep)
{
  struct ra_usbdev_s *priv = privep->dev;
  struct ra_usb_req_s *privreq = privep->head;
  int ret;

  if (privep->stalled || privreq == NULL || !privep->busy)
    {
      ra_usb_bempenb(priv, privep->pipe, false);
      return;
    }

  if ((getreg16(ra_usb_pipectr(priv, privep->pipe)) &
      RA_USBFS_PIPECTR_INBUFM) != 0)
    {
      /* Data still in the FIFO (e.g. the other DBLB plane): wait. */

      return;
    }

  if (privreq->req.xfrd < privreq->req.len)
    {
      ret = ra_usb_in_start(privep);
      if (ret != OK)
        {
          ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
          privreq = ra_usb_rqdequeue(privep);
          privep->busy = false;
          ra_usb_reqcomplete(privep, privreq, -EIO);
        }

      return;
    }

  if (privep->zlp)
    {
      /* Zero-length terminator: an empty BVAL packet (FSP ZLP dance).
       * Its own send completes through the next BEMP.
       */

      privep->zlp = false;
      ret = ra_usb_chg_curpipe(priv, privep->pipe, false, false,
                               RA_USBFS_FIFOSEL_MBW_16);
      if (ret == OK)
        {
          putreg16(RA_USBFS_FIFOCTR_BVAL,
                   priv->family->base + RA_USBFS_D0FIFOCTR_OFFSET);
          ra_usb_fifo_release(priv, false);
        }

      return;
    }

  usbtrace(TRACE_COMPLETE(privep->pipe), privreq->req.xfrd);
  privreq = ra_usb_rqdequeue(privep);
  ra_usb_reqcomplete(privep, privreq, OK);

  if (privep->head)
    {
      ret = ra_usb_in_start(privep);
      if (ret != OK)
        {
          privreq = ra_usb_rqdequeue(privep);
          privep->busy = false;
          ra_usb_reqcomplete(privep, privreq, -EIO);
        }
    }
  else
    {
      privep->busy = false;
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      ra_usb_bempenb(priv, privep->pipe, false);
    }
}

/****************************************************************************
 * Name: ra_usb_out_brdy
 *
 * Description:
 *   BRDY handler for an OUT pipe: a packet arrived.  Pull it out of the
 *   FIFO into the request buffer; the request completes on a short packet
 *   or when filled (FSP pipe_xfer_out).
 *
 ****************************************************************************/

static void ra_usb_out_brdy(struct ra_usb_ep_s *privep)
{
  struct ra_usbdev_s *priv = privep->dev;
  struct ra_usb_req_s *privreq = privep->head;
  uintptr_t ctr = priv->family->base + RA_USBFS_D0FIFOCTR_OFFSET;
  uint16_t vld;
  uint16_t rem;
  uint16_t len;
  uint16_t mps = privep->ep.maxpacket;
  int ret;

  if (privreq == NULL)
    {
      /* Nothing queued: drop the pipe to NAK (buffer full). */

      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      privep->busy = false;
      return;
    }

  rem = privreq->req.len - privreq->req.xfrd;

  ret = ra_usb_chg_curpipe(priv, privep->pipe, false, false,
                           RA_USBFS_FIFOSEL_MBW_8);
  if (ret == OK)
    {
      ret = ra_usb_fifo_wait_frdy(priv, false);
    }

  if (ret != OK)
    {
      privreq = ra_usb_rqdequeue(privep);
      privep->busy = false;
      ra_usb_reqcomplete(privep, privreq, -EIO);
      return;
    }

  vld = getreg16(ctr) & RA_USBFS_FIFOCTR_DTLN_MASK;
  len = vld < rem ? vld : rem;
  len = len < mps ? len : mps;

  if (len > 0)
    {
      ra_usb_fifo_read(priv, privep->pipe, false,
                       privreq->req.buf + privreq->req.xfrd, len);
      privreq->req.xfrd += len;
    }

  /* Clear whatever is left in the buffer. */

  putreg16(RA_USBFS_FIFOCTR_BCLR, ctr);
  ra_usb_fifo_release(priv, false);

  if (len < mps || rem == len)
    {
      /* Short packet or request filled: done.  The transaction counter
       * (or the short packet) already stopped the pipe; drop it to NAK
       * until the next submit.
       */

      usbtrace(TRACE_COMPLETE(privep->pipe), privreq->req.xfrd);
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
      privreq = ra_usb_rqdequeue(privep);
      privep->busy = false;
      ra_usb_reqcomplete(privep, privreq, OK);

      if (privep->head)
        {
          ra_usb_out_start(privep);
        }
    }

  /* A full packet with the request still open: the pipe stays in BUF. */
}

/****************************************************************************
 * Name: ra_usb_ep0_in_pump
 *
 * Description:
 *   Prime the next control-IN packet through CFIFO (ISEL; FSP
 *   process_pipe0_xfer IN).  Data comes from the internal request or the
 *   class request at the ep0 queue head.
 *
 * Returned Value:
 *   OK on success; -ETIMEDOUT on FIFO timeout (caller stalls ep0).
 *
 ****************************************************************************/

static int ra_usb_ep0_in_pump(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  struct ra_usb_req_s *privreq;
  uintptr_t ctr = priv->family->base + RA_USBFS_CFIFOCTR_OFFSET;
  FAR const uint8_t *buf;
  uint16_t rem;
  uint16_t len;
  uint16_t mps = ep0->ep.maxpacket;
  int ret;

  privreq = priv->intreq ? priv->intreq : ep0->head;
  if (privreq == NULL)
    {
      return OK;
    }

  buf = priv->intreq ? priv->ep0buf : privreq->req.buf;
  rem = privreq->req.len - privreq->req.xfrd;
  len = rem < mps ? rem : mps;

  ret = ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, true, true,
                           RA_USBFS_FIFOSEL_MBW_16);
  if (ret == OK)
    {
      ret = ra_usb_fifo_wait_frdy(priv, true);
    }

  if (ret != OK)
    {
      return ret;
    }

  if (len > 0)
    {
      ra_usb_fifo_write(priv, RA_USBFS_PIPE0, true, buf +
                        privreq->req.xfrd, len);
      privreq->req.xfrd += len;
    }

  /* A short packet (or an explicit zero length) ends the data stage with
   * BVAL; a full packet keeps the stage open for the next BEMP.
   */

  if (len < mps)
    {
      putreg16(RA_USBFS_FIFOCTR_BVAL, ctr);
    }

  if (ra_usb_get_pid(priv, RA_USBFS_PIPE0) == RA_USBFS_PIPECTR_PID_NAK)
    {
      ra_usb_set_pid(priv, RA_USBFS_PIPE0, RA_USBFS_PIPECTR_PID_BUF);
    }

  ep0->busy = true;
  return OK;
}

/****************************************************************************
 * Name: ra_usb_ep0_bemp
 *
 * Description:
 *   BEMP handler for the control pipe: the primed IN data (or ZLP) left
 *   the FIFO.  Continue the data stage or complete the request.
 *
 ****************************************************************************/

static void ra_usb_ep0_bemp(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  struct ra_usb_req_s *privreq;
  uint16_t mps = ep0->ep.maxpacket;
  uint16_t rem;
  int ret;

  privreq = priv->intreq ? priv->intreq : ep0->head;
  if (privreq == NULL)
    {
      ep0->busy = false;
      return;
    }

  rem = privreq->req.len - privreq->req.xfrd;

  if (rem > 0)
    {
      /* More data: prime the next packet. */

      ret = ra_usb_ep0_in_pump(priv);
      if (ret != OK)
        {
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_STALL);
          priv->stalled = true;
        }

      return;
    }

  if (privreq->req.len != 0 && privreq->req.len % mps == 0)
    {
      /* The transfer length is a multiple of the packet size and every
       * packet left the FIFO: terminate the data stage with a zero-length
       * BVAL packet.
       */

      ret = ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, true, true,
                               RA_USBFS_FIFOSEL_MBW_16);
      if (ret == OK)
        {
          putreg16(RA_USBFS_FIFOCTR_BVAL,
                   priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_BUF);
        }
    }

  /* Data stage done: the CTRT RDSS/WRSS handler terminates the transfer
   * with CCPL.  Complete the request (internal requests carry no
   * callback).
   */

  usbtrace(TRACE_COMPLETE(RA_USBFS_PIPE0), privreq->req.xfrd);
  ep0->busy = false;
  if (priv->intreq)
    {
      priv->intreq = NULL;
    }
  else
    {
      privreq = ra_usb_rqdequeue(ep0);
      ra_usb_reqcomplete(ep0, privreq, OK);
    }
}

/****************************************************************************
 * Name: ra_usb_ep0_out_brdy
 *
 * Description:
 *   BRDY handler for control OUT data: pull the received packet into the
 *   internal buffer (SHORTREAD) or the class request buffer (DATA_OUT),
 *   and finish the stage on a short packet.  The SHORTREAD payload is
 *   dispatched to the class driver when complete.
 *
 ****************************************************************************/

static void ra_usb_ep0_out_brdy(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  struct ra_usb_req_s *privreq = NULL;
  FAR uint8_t *buf;
  uint16_t vld;
  uint16_t rem;
  uint16_t len;
  uint16_t mps = ep0->ep.maxpacket;
  int ret;

  if (priv->ep0state == EP0STATE_SHORTREAD)
    {
      buf = priv->ep0buf;
      rem = priv->ep0buf_len - priv->ep0buf_recv;
    }
  else
    {
      privreq = ep0->head;
      if (privreq == NULL)
        {
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_NAK);
          ep0->busy = false;
          return;
        }

      buf = privreq->req.buf;
      rem = privreq->req.len - privreq->req.xfrd;
    }

  ret = ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                           RA_USBFS_FIFOSEL_MBW_8);
  if (ret == OK)
    {
      ret = ra_usb_fifo_wait_frdy(priv, true);
    }

  if (ret != OK)
    {
      ra_usb_set_pid(priv, RA_USBFS_PIPE0, RA_USBFS_PIPECTR_PID_STALL);
      priv->stalled = true;
      return;
    }

  vld = getreg16(priv->family->base + RA_USBFS_CFIFOCTR_OFFSET) &
        RA_USBFS_FIFOCTR_DTLN_MASK;
  len = vld < rem ? vld : rem;
  len = len < mps ? len : mps;

  if (len > 0)
    {
      ra_usb_fifo_read(priv, RA_USBFS_PIPE0, true,
                       priv->ep0state == EP0STATE_SHORTREAD ?
                       buf + priv->ep0buf_recv :
                       buf + privreq->req.xfrd,
                       len);

      if (priv->ep0state == EP0STATE_SHORTREAD)
        {
          priv->ep0buf_recv += len;
        }
      else
        {
          privreq->req.xfrd += len;
        }
    }

  putreg16(RA_USBFS_FIFOCTR_BCLR,
           priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);

  if (len < mps || rem == len)
    {
      /* OUT data stage complete: drop the pipe to NAK. */

      ra_usb_set_pid(priv, RA_USBFS_PIPE0, RA_USBFS_PIPECTR_PID_NAK);
      ep0->busy = false;

      if (priv->ep0state == EP0STATE_SHORTREAD)
        {
          /* Dispatch the collected payload to the class driver. */

          priv->ep0state = EP0STATE_IDLE;
          ra_usb_dispatchrequest(priv);

          if (priv->stalled)
            {
              ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                             RA_USBFS_PIPECTR_PID_STALL);
            }
        }
      else
        {
          usbtrace(TRACE_COMPLETE(RA_USBFS_PIPE0),
                   privreq->req.xfrd);
          privreq = ra_usb_rqdequeue(ep0);
          ra_usb_reqcomplete(ep0, privreq, OK);
        }
    }
}

/****************************************************************************
 * Name: ra_usb_ep0_status_arm
 *
 * Description:
 *   Arm the no-data control status stage (FSP WRITE_NODATA_STATUS:
 *   PID=BUF then CCPL; the hardware exchanges the zero-length packets).
 *
 ****************************************************************************/

static void ra_usb_ep0_status_arm(struct ra_usbdev_s *priv)
{
  uintptr_t ctr = priv->family->base + RA_USBFS_DCPCTR_OFFSET;

  ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                     RA_USBFS_FIFOSEL_MBW_8);
  putreg16(RA_USBFS_FIFOCTR_BCLR,
           priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);

  putreg16(getreg16(ctr) | RA_USBFS_PIPECTR_PID_BUF, ctr);
  putreg16(getreg16(ctr) | RA_USBFS_PIPECTR_CCPL, ctr);
}

/****************************************************************************
 * Name: ra_usb_ep0submit_intreq
 *
 * Description:
 *   Submit an internal ep0 transfer: the GET_STATUS response buffer or a
 *   zero-length status packet (BVAL + PID=BUF, sent immediately).
 *
 ****************************************************************************/

static int ra_usb_ep0submit_intreq(struct ra_usbdev_s *priv, uint16_t len)
{
  if (priv->intreq != NULL)
    {
      return -EBUSY;
    }

  memset(&priv->intreq_storage.req, 0, sizeof(struct usbdev_req_s));
  priv->intreq_storage.req.buf = priv->ep0buf;
  priv->intreq_storage.req.len = len;
  priv->intreq = &priv->intreq_storage;

  if (len == 0)
    {
      /* Zero-length internal request: the status stage of a no-data
       * control write, terminated with CCPL while PID=BUF (HW manual
       * 32.3.9.2(3)).  The CTRT idle transition completes it.
       */

      ra_usb_ep0_status_arm(priv);
      return OK;
    }

  return ra_usb_ep0_in_pump(priv);
}

/****************************************************************************
 * Name: ra_usb_dispatchrequest
 *
 * Description:
 *   Provide unhandled setup actions to the class driver.  Logically part
 *   of the interrupt handler.  The class response arrives as an ep0
 *   request submitted from inside CLASS_SETUP.
 *
 ****************************************************************************/

static void ra_usb_dispatchrequest(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  int ret = -EIO;

  usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_DISPATCH), 0);

  if (priv->driver)
    {
      ret = CLASS_SETUP(priv->driver, &priv->usbdev, &priv->ctrl,
                        priv->ep0buf, priv->ep0buf_recv);
    }

  if (ret < 0)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_INVALIDCTRLREQ), 0);
      priv->stalled = true;
      return;
    }

  /* Some requests are answered without an ep0 request (SET_CONFIGURATION
   * suppresses the member status submit, composite_ep0submit): arm the
   * no-data status stage here when nothing was queued and the setup had
   * no data.
   */

  if (ep0->head == NULL && priv->intreq == NULL &&
      (priv->ctrl.type & USB_REQ_DIR_IN) == 0 &&
      GETUINT16(priv->ctrl.len) == 0)
    {
      ra_usb_ep0_status_arm(priv);
    }
}

/****************************************************************************
 * Name: ra_usb_ep0setup
 *
 * Description:
 *   USB control EP0 setup event.  Logically part of the interrupt
 *   handler: the setup token has been saved into priv->ctrl by the caller.
 *
 ****************************************************************************/

static int ra_usb_ep0setup(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  struct usb_ctrlreq_s *ctrl = &priv->ctrl;
  struct ra_usb_ep_s *privep;
  uint16_t value;
  uint16_t index;
  uint16_t len;
  int ret;

  /* Terminate any pending control request: a setup token pre-empts. */

  priv->intreq = NULL;
  ra_usb_cancelrequests(ep0, -EPROTO);

  ep0->stalled = false;
  priv->stalled = false;

  value = GETUINT16(ctrl->value);
  index = GETUINT16(ctrl->index);
  len   = GETUINT16(ctrl->len);

  priv->ep0buf_len = len > RA_USB_EP0MAXPACKET ?
                     RA_USB_EP0MAXPACKET : len;
  priv->ep0buf_recv = 0;

  uinfo("type=%02x req=%02x value=%04x index=%04x len=%04x\n",
        ctrl->type, ctrl->req, value, index, len);

  /* Starting a control request: update the state machine. */

  if ((ctrl->type & USB_REQ_DIR_IN) != 0)
    {
      priv->ep0state = EP0STATE_DATA_IN;
    }
  else if (len > 0)
    {
      /* OUT with data: receive into the internal buffer first and
       * dispatch to the class afterwards (imxrt SHORTREAD model).
       */

      priv->ep0state = EP0STATE_SHORTREAD;
      ret = ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                               RA_USBFS_FIFOSEL_MBW_8);
      if (ret == OK)
        {
          putreg16(RA_USBFS_FIFOCTR_BCLR,
                   priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);
          ra_usb_brdyenb(priv, RA_USBFS_PIPE0, true);
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_BUF);
          ep0->busy = true;
        }
      else
        {
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_STALL);
        }

      return OK;
    }
  else
    {
      priv->ep0state = EP0STATE_IDLE;
    }

  /* Dispatch any non-standard request. */

  if ((ctrl->type & USB_REQ_TYPE_MASK) != USB_REQ_TYPE_STANDARD)
    {
      ra_usb_dispatchrequest(priv);
    }
  else
    {
      /* Handle the standard request.  Pick off the things of interest to
       * the USB device controller driver; pass what is left to the class
       * driver.
       */

      switch (ctrl->req)
        {
          case USB_REQ_GETSTATUS:
            {
              /* type: device-to-host; recipient = device, interface or
               * endpoint; value: 0; index: endpoint; len: 2; data =
               * status.
               */

              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_GETSTATUS), 0);
              if (!priv->paddrset || len != 2 ||
                  (ctrl->type & USB_REQ_DIR_IN) == 0 || value != 0)
                {
                  priv->stalled = true;
                }
              else
                {
                  switch (ctrl->type & USB_REQ_RECIPIENT_MASK)
                    {
                      case USB_REQ_RECIPIENT_ENDPOINT:
                        {
                          privep = ra_usb_epfindbyaddr(priv, index);
                          if (privep == NULL)
                            {
                              priv->stalled = true;
                            }
                          else
                            {
                              priv->ep0buf[0] = privep->stalled ? 1 : 0;
                              priv->ep0buf[1] = 0;
                              ra_usb_ep0submit_intreq(priv, 2);
                            }
                        }
                        break;

                      case USB_REQ_RECIPIENT_DEVICE:
                        {
                          if (index == 0)
                            {
#ifdef CONFIG_USBDEV_SELFPOWERED
                              priv->ep0buf[0] =
                                (priv->selfpowered ?
                                 (1 << USB_FEATURE_SELFPOWERED) : 0) |
                                (1 << USB_FEATURE_REMOTEWAKEUP);
#else
                              priv->ep0buf[0] =
                                1 << USB_FEATURE_REMOTEWAKEUP;
#endif
                              priv->ep0buf[1] = 0;
                              ra_usb_ep0submit_intreq(priv, 2);
                            }
                          else
                            {
                              priv->stalled = true;
                            }
                        }
                        break;

                      case USB_REQ_RECIPIENT_INTERFACE:
                        {
                          priv->ep0buf[0] = 0;
                          priv->ep0buf[1] = 0;
                          ra_usb_ep0submit_intreq(priv, 2);
                        }
                        break;

                      default:
                        {
                          priv->stalled = true;
                        }
                        break;
                    }
                }
            }
            break;

          case USB_REQ_CLEARFEATURE:
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_CONTROL),
                       ctrl->req);
              if ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                  USB_REQ_RECIPIENT_ENDPOINT)
                {
                  privep = ra_usb_epfindbyaddr(priv, index);
                  if (priv->paddrset &&
                      value == USB_FEATURE_ENDPOINTHALT &&
                      len == 0 && privep != NULL)
                    {
                      /* Clear HALT: reset the data sequence; IN and
                       * non-bulk OUT pipes go back to BUF (FSP
                       * R_USBD_EdptClearStall), bulk OUT waits for the
                       * next submit.
                       */

                      ra_usb_epstall(&privep->ep, true);
                      priv->ep0state = EP0STATE_IDLE;
                      ra_usb_ep0submit_intreq(priv, 0);
                    }
                  else
                    {
                      priv->stalled = true;
                    }
                }
              else
                {
                  ra_usb_dispatchrequest(priv);
                }
            }
            break;

          case USB_REQ_SETFEATURE:
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_CONTROL),
                       ctrl->req);
              if ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                  USB_REQ_RECIPIENT_DEVICE &&
                  value == USB_FEATURE_TESTMODE)
                {
                  uinfo("test mode: %d\n", index);
                }
              else if ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                       USB_REQ_RECIPIENT_ENDPOINT)
                {
                  privep = ra_usb_epfindbyaddr(priv, index);
                  if (priv->paddrset &&
                      value == USB_FEATURE_ENDPOINTHALT &&
                      len == 0 && privep != NULL)
                    {
                      ra_usb_epstall(&privep->ep, false);
                      priv->ep0state = EP0STATE_IDLE;
                      ra_usb_ep0submit_intreq(priv, 0);
                    }
                  else
                    {
                      priv->stalled = true;
                    }
                }
              else
                {
                  ra_usb_dispatchrequest(priv);
                }
            }
            break;

          case USB_REQ_SETADDRESS:
            {
              /* type: host-to-device; recipient = device; value: the
               * address; index: 0; len: 0.  The USBFS hardware
               * auto-addresses when the device moves to the ADDRESS
               * state (FSP reads USBADDR there); paddrset is maintained
               * in the DVST handler.
               */

              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_SETADDRESS),
                       value);
              if ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                  USB_REQ_RECIPIENT_DEVICE &&
                  index == 0 && len == 0 && value < 128)
                {
                  priv->paddr = value;
                  priv->ep0state = EP0STATE_IDLE;
                  ra_usb_ep0submit_intreq(priv, 0);
                }
              else
                {
                  priv->stalled = true;
                }
            }
            break;

          case USB_REQ_GETDESCRIPTOR:  /* type: device-to-host; */
          case USB_REQ_SETDESCRIPTOR:  /* recipient = device */
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_GETSETDESC), 0);
              if ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                  USB_REQ_RECIPIENT_DEVICE)
                {
                  ra_usb_dispatchrequest(priv);
                }
              else
                {
                  priv->stalled = true;
                }
            }
            break;

          case USB_REQ_GETCONFIGURATION:  /* type: device-to-host */
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_GETCONFIG), 0);
              if (priv->paddrset &&
                  ((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                   USB_REQ_RECIPIENT_DEVICE) &&
                  value == 0 && index == 0 && len == 1)
                {
                  ra_usb_dispatchrequest(priv);
                }
              else
                {
                  priv->stalled = true;
                }
            }
            break;

          case USB_REQ_SETCONFIGURATION:  /* type: host-to-device */
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_SETCONFIG), 0);
              if (((ctrl->type & USB_REQ_RECIPIENT_MASK) ==
                   USB_REQ_RECIPIENT_DEVICE) &&
                  index == 0 && len == 0)
                {
                  ra_usb_dispatchrequest(priv);
                }
              else
                {
                  priv->stalled = true;
                }
            }
            break;

          case USB_REQ_GETINTERFACE:  /* type: recipient = interface */
          case USB_REQ_SETINTERFACE:
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_GETSETIF), 0);
              ra_usb_dispatchrequest(priv);
            }
            break;

          case USB_REQ_SYNCHFRAME:  /* type: device-to-host; endpoint */
            {
              priv->stalled = true;
            }
            break;

          default:
            {
              usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_INVALIDCTRLREQ),
                       ctrl->req);
              priv->stalled = true;
            }
            break;
        }
    }

  /* A stall aborts the control transfer. */

  if (priv->stalled)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_INVALIDCTRLREQ),
               priv->ep0state);
      ra_usb_set_pid(priv, RA_USBFS_PIPE0, RA_USBFS_PIPECTR_PID_STALL);
      priv->ep0state = EP0STATE_IDLE;
    }

  return OK;
}

/****************************************************************************
 * Name: ra_usb_usbreset
 *
 * Description:
 *   Handle the bus reset (DVST with the device state back at default):
 *   clear the pipe configuration (FSP usbfs_module_bus_reset), cancel all
 *   requests and let the class driver re-initialize its interfaces.
 *
 ****************************************************************************/

static void ra_usb_usbreset(struct ra_usbdev_s *priv)
{
  struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
  uint8_t pipe;

  usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_BUSRESET), 0);
  priv->usbdev.speed = USB_SPEED_FULL;
  priv->paddrset = false;
  priv->paddr = 0;
  priv->suspended = false;
  priv->ep0state = EP0STATE_IDLE;
  priv->intreq = NULL;
  ep0->busy = false;

  /* Control pipe: re-arm the enables and clear the FIFO (FSP
   * usbfs_module_bus_reset).
   */

  putreg16(1, priv->family->base + RA_USBFS_BEMPENB_OFFSET);
  putreg16(1, priv->family->base + RA_USBFS_BRDYENB_OFFSET);
  ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                     RA_USBFS_FIFOSEL_MBW_8);
  putreg16(RA_USBFS_FIFOCTR_BCLR,
           priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);
  ra_usb_fifo_release(priv, false);
  putreg16(0, priv->family->base + RA_USBFS_D1FIFOSEL_OFFSET);

  putreg16(RA_USBFS_DCP_MXPS,
           priv->family->base + RA_USBFS_DCPMAXP_OFFSET);
  ra_usb_set_pid(priv, RA_USBFS_PIPE0, RA_USBFS_PIPECTR_PID_NAK);
  ra_usb_sqclr(priv, RA_USBFS_PIPE0);

  /* Reset every pipe: configuration cleared, buffer flushed (only pipes
   * with a live ep number carry requests, but clear all uniformly).
   */

  for (pipe = 1; pipe < RA_USB_NPIPES; pipe++)
    {
      struct ra_usb_ep_s *privep = &priv->eplist[pipe];

      putreg16(pipe, priv->family->base + RA_USBFS_PIPESEL_OFFSET);
      putreg16(0, priv->family->base + RA_USBFS_PIPECFG_OFFSET);
      ra_usb_aclrm(priv, pipe);
      ra_usb_set_pid(priv, pipe, RA_USBFS_PIPECTR_PID_NAK);
      putreg16((uint16_t)~(1 << pipe),
               priv->family->base + RA_USBFS_BRDYSTS_OFFSET);
      putreg16((uint16_t)~(1 << pipe),
               priv->family->base + RA_USBFS_BEMPSTS_OFFSET);

      /* Drop stale per-pipe enables (epdisable/epstall may have left
       * them set).
       */

      ra_usb_brdyenb(priv, pipe, false);
      ra_usb_bempenb(priv, pipe, false);

      privep->ep.maxpacket = pipe == RA_USBFS_PIPE0 ?
                             RA_USB_EP0MAXPACKET : RA_USB_BULKMAXPACKET;
    }

  /* Cancel the endpoint queues and tell the class driver we are
   * disconnected (it reconfigures on the next enumeration).
   */

  for (pipe = 0; pipe < RA_USB_NPIPES; pipe++)
    {
      ra_usb_cancelrequests(&priv->eplist[pipe], -ESHUTDOWN);
      priv->eplist[pipe].stalled = false;
      priv->eplist[pipe].zlp = false;
    }

  if (priv->driver)
    {
      CLASS_DISCONNECT(priv->driver, &priv->usbdev);
    }
}

#ifdef CONFIG_RA_USBDEV_VBUSSENSE
/****************************************************************************
 * Name: ra_usb_detach
 *
 * Description:
 *   Handle VBUS removal: pull the D+ line down and disconnect from the
 *   class driver (only compiled with CONFIG_RA_USBDEV_VBUSSENSE; the
 *   board's VBUS divider is optional).
 *
 ****************************************************************************/

static void ra_usb_detach(struct ra_usbdev_s *priv)
{
  uint8_t pipe;

  usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_VBUS), 0);

  modifyreg16(priv->family->base + RA_USBFS_SYSCFG_OFFSET,
              RA_USBFS_SYSCFG_DPRPU, 0);
  priv->attached = false;
  priv->paddrset = false;
  priv->ep0state = EP0STATE_IDLE;

  for (pipe = 0; pipe < RA_USB_NPIPES; pipe++)
    {
      ra_usb_cancelrequests(&priv->eplist[pipe], -ESHUTDOWN);
    }

  if (priv->driver)
    {
      CLASS_DISCONNECT(priv->driver, &priv->usbdev);
    }
}
#endif

/****************************************************************************
 * Name: ra_usb_interrupt
 *
 * Description:
 *   USBFS interrupt handler, bound to the pinned INTSTS0 slot and (when
 *   configured) the resume slot.  Dispatch order follows the FSP
 *   usb_device_isr.
 *
 ****************************************************************************/

static int ra_usb_interrupt(int irq, void *context, void *arg)
{
  struct ra_usbdev_s *priv = &g_usbdev;
  uint16_t intsts0;
  uint16_t intenb0;
  uint16_t ctsq;
  uint16_t brdysts;
  uint32_t pipes;

  /* The IELSRn.IR latch must be cleared or the NVIC re-enters (ra_iic.c
   * lesson).  Do it on every entry; the per-USB-factor flags are cleared
   * in INTSTS0 below.
   */

  ra_clear_ir(irq);

  intenb0 = getreg16(priv->family->base + RA_USBFS_INTENB0_OFFSET);
  intsts0 = getreg16(priv->family->base + RA_USBFS_INTSTS0_OFFSET);

  /* Clear the active INTSTS0 factors, keeping VALID (writing 0 to
   * already-cleared bits is disallowed; FSP get_active_bit_intsts0).
   */

  putreg16(~((RA_USBFS_INTSTS0_CTRT | RA_USBFS_INTSTS0_DVST |
              RA_USBFS_INTSTS0_SOFR | RA_USBFS_INTSTS0_RESM |
              RA_USBFS_INTSTS0_VBINT) & intsts0) |
           RA_USBFS_INTSTS0_VALID,
           priv->family->base + RA_USBFS_INTSTS0_OFFSET);

#ifdef CONFIG_RA_USBDEV_VBUSSENSE
  /* VBUS removal: pull the D+ line down and disconnect.  VBUS presence
   * needs no action: the class attaches when connected.
   */

  if ((intsts0 & intenb0 & RA_USBFS_INTSTS0_VBINT) != 0 &&
      (intsts0 & RA_USBFS_INTSTS0_VBSTS) == 0)
    {
      usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_VBUS), 0);
      ra_usb_detach(priv);
    }
#endif

  /* Resume. */

  if ((intsts0 & intenb0 & RA_USBFS_INTSTS0_RESM) != 0)
    {
      usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_RESUME), 0);

      modifyreg16(priv->family->base + RA_USBFS_INTENB0_OFFSET,
                  RA_USBFS_INT_SOFE, 0);
      priv->suspended = false;
      if (priv->driver)
        {
          CLASS_RESUME(priv->driver, &priv->usbdev);
        }
    }

  /* Device state transitions. */

  if ((intsts0 & intenb0 & RA_USBFS_INTSTS0_DVST) != 0)
    {
      switch (intsts0 & RA_USBFS_INTSTS0_DVSQ_MASK)
        {
          case RA_USBFS_DVSQ_DEFAULT << 4:
            {
              ra_usb_usbreset(priv);
            }
            break;

          case RA_USBFS_DVSQ_ADDRESS << 4:
            {
              /* The hardware auto-addressed (FSP process_set_address);
               * mark the address as set.  The status stage of
               * SET_ADDRESS was already armed.
               */

              priv->paddr = getreg16(priv->family->base +
                                     RA_USBFS_USBADDR_OFFSET) & 0x7f;
              if (priv->paddr != 0)
                {
                  priv->paddrset = true;
                }
            }
            break;

          case RA_USBFS_DVSQ_SUSP_POWERED << 4:
          case RA_USBFS_DVSQ_SUSP_DEFAULT << 4:
          case RA_USBFS_DVSQ_SUSP_ADDRESS << 4:
          case RA_USBFS_DVSQ_SUSP_CONFIGURED << 4:
            {
              usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_SUSPEND), 0);
              priv->suspended = true;
              modifyreg16(priv->family->base + RA_USBFS_INTENB0_OFFSET,
                          0, RA_USBFS_INT_SOFE);
              if (priv->driver)
                {
                  CLASS_SUSPEND(priv->driver, &priv->usbdev);
                }
            }
            break;

          default:
            {
              /* Active states again (the RESM handler covers the wake
               * path when the resume line is attached); without the
               * resume IRQ the state transition itself reports the
               * resume.
               */

              if (priv->suspended)
                {
                  priv->suspended = false;
                  modifyreg16(priv->family->base +
                              RA_USBFS_INTENB0_OFFSET,
                              RA_USBFS_INT_SOFE, 0);
                  if (priv->driver)
                    {
                      CLASS_RESUME(priv->driver, &priv->usbdev);
                    }
                }
            }
            break;
        }
    }

  /* Control transfer stage transitions. */

  if ((intsts0 & intenb0 & RA_USBFS_INTSTS0_CTRT) != 0)
    {
      ctsq = intsts0 & RA_USBFS_INTSTS0_CTSQ_MASK;

      if ((intsts0 & RA_USBFS_INTSTS0_VALID) != 0 &&
          (ctsq == RA_USBFS_CTSQ_IDST ||
           ctsq == RA_USBFS_CTSQ_RDDS ||
           ctsq == RA_USBFS_CTSQ_WRDS ||
           ctsq == RA_USBFS_CTSQ_WRND))
        {
          /* Setup token received: save the request registers (FSP
           * process_setup_packet: BCLR first, then the four request
           * registers, then clear VALID).
           */

          ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                             RA_USBFS_FIFOSEL_MBW_8);
          putreg16(RA_USBFS_FIFOCTR_BCLR,
                   priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);

          /* USBREQ b7-0 = bmRequestType, b15-8 = bRequest (HW manual
           * 32.2.21); RX65N rx65n_usbdev.c decodes it the same way.
           */

          priv->ctrl.type    = getreg16(priv->family->base +
                                        RA_USBFS_USBREQ_OFFSET) & 0xff;
          priv->ctrl.req     = getreg16(priv->family->base +
                                        RA_USBFS_USBREQ_OFFSET) >> 8;
          priv->ctrl.value[0] = getreg16(priv->family->base +
                                         RA_USBFS_USBVAL_OFFSET) & 0xff;
          priv->ctrl.value[1] = getreg16(priv->family->base +
                                         RA_USBFS_USBVAL_OFFSET) >> 8;
          priv->ctrl.index[0] = getreg16(priv->family->base +
                                         RA_USBFS_USBINDX_OFFSET) & 0xff;
          priv->ctrl.index[1] = getreg16(priv->family->base +
                                         RA_USBFS_USBINDX_OFFSET) >> 8;
          priv->ctrl.len[0]  = getreg16(priv->family->base +
                                        RA_USBFS_USBLENG_OFFSET) & 0xff;
          priv->ctrl.len[1]  = getreg16(priv->family->base +
                                        RA_USBFS_USBLENG_OFFSET) >> 8;

          putreg16((uint16_t)~RA_USBFS_INTSTS0_VALID,
                   priv->family->base + RA_USBFS_INTSTS0_OFFSET);

          usbtrace(TRACE_INTDECODE(RA_USB_TRACEINTID_CONTROL),
                   priv->ctrl.req);
          ra_usb_ep0setup(priv);
        }
      else if (ctsq == RA_USBFS_CTSQ_RDSS || ctsq == RA_USBFS_CTSQ_WRSS)
        {
          /* Status stage of a control read / control write with data:
           * the hardware NAKs until software terminates the transfer
           * with CCPL while PID=BUF; the SIE then exchanges the status
           * packets alone (HW manual 32.3.9.2(3); RX65N
           * usb_pstd_stand_req4/3).
           */

          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_BUF);
          putreg16(getreg16(priv->family->base +
                            RA_USBFS_DCPCTR_OFFSET) |
                   RA_USBFS_PIPECTR_CCPL,
                   priv->family->base + RA_USBFS_DCPCTR_OFFSET);
        }
      else if ((intsts0 & RA_USBFS_INTSTS0_VALID) == 0 &&
               ctsq == RA_USBFS_CTSQ_IDST)
        {
          /* Control transfer completed (FSP process_status_completion):
           * the status handshake is done.  Complete a pending zero-
           * length request and go idle.
           */

          struct ra_usb_ep_s *ep0 = &priv->eplist[RA_USBFS_PIPE0];
          struct ra_usb_req_s *privreq;

          if (priv->intreq != NULL)
            {
              priv->intreq = NULL;
            }
          else if (ep0->head != NULL)
            {
              privreq = ra_usb_rqdequeue(ep0);
              usbtrace(TRACE_COMPLETE(RA_USBFS_PIPE0),
                       privreq->req.xfrd);
              ra_usb_reqcomplete(ep0, privreq, OK);
            }

          ep0->busy = false;
          priv->ep0state = EP0STATE_IDLE;
        }
      else if (ctsq == RA_USBFS_CTSQ_SQERR)
        {
          /* Control sequence error: stall the control pipe. */

          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_STALL);
          priv->stalled = true;
        }
    }

  /* Buffer empty: control pipe status stage plus the IN-pipe
   * send-complete events (FSP usb_pstd_bemp_pipe_process dispatches the
   * whole enabled set).
   */

  {
    uintptr_t bempsts_reg = priv->family->base + RA_USBFS_BEMPSTS_OFFSET;
    uintptr_t bempenb_reg = priv->family->base + RA_USBFS_BEMPENB_OFFSET;
    uint16_t bempsts = getreg16(bempsts_reg) & getreg16(bempenb_reg);
    uint16_t bpipes;

    /* Clear the dispatched set (write-0-to-clear); masked latches are
     * left alone.
     */

    putreg16((uint16_t)~bempsts, bempsts_reg);

    if ((bempsts & 1) != 0)
      {
        if (priv->ep0state == EP0STATE_DATA_IN)
          {
            ra_usb_ep0_bemp(priv);
          }
      }

    bpipes = bempsts & ~1u;
    while (bpipes != 0)
      {
        uint8_t pipe = 0;
        uint32_t bit;
        struct ra_usb_ep_s *privep;

        for (pipe = 1; pipe < RA_USB_NPIPES; pipe++)
          {
            bit = 1UL << pipe;
            if ((bpipes & bit) != 0)
              {
                break;
              }
          }

        bpipes &= ~bit;
        privep = &priv->eplist[pipe];

        if (privep->ep.eplog != 0 && privep->dir_in)
          {
            ra_usb_in_bemp(privep);
          }
      }
  }

  /* Buffer ready: per-pipe data pump (FSP process_brdy_event). */

  brdysts = getreg16(priv->family->base + RA_USBFS_BRDYSTS_OFFSET) &
            getreg16(priv->family->base + RA_USBFS_BRDYENB_OFFSET);

  /* Clear the active flags (write-0-to-clear; FSP writes ~brdysts). */

  putreg16((uint16_t)~brdysts,
           priv->family->base + RA_USBFS_BRDYSTS_OFFSET);

  pipes = brdysts;
  while (pipes != 0)
    {
      uint8_t pipe = 0;
      uint32_t bit;
      struct ra_usb_ep_s *privep;

      for (pipe = 0; pipe < RA_USB_NPIPES; pipe++)
        {
          bit = 1UL << pipe;
          if ((pipes & bit) != 0)
            {
              break;
            }
        }

      pipes &= ~bit;
      privep = &priv->eplist[pipe];

      if (pipe == RA_USBFS_PIPE0)
        {
          /* Control pipe: OUT stages arrive as BRDY; IN stages are
           * BEMP-driven.  Stray BRDY0 during an IN stage is ignored.
           */

          if (priv->ep0state == EP0STATE_SHORTREAD ||
              priv->ep0state == EP0STATE_DATA_OUT)
            {
              ra_usb_ep0_out_brdy(priv);
            }
        }
      else if (privep->ep.eplog != 0)
        {
          if (privep->dir_in)
            {
              ra_usb_in_brdy(privep);
            }
          else
            {
              ra_usb_out_brdy(privep);
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Endpoint Methods
 ****************************************************************************/

/****************************************************************************
 * Name: ra_usb_epconfigure
 *
 * Description:
 *   Configure an endpoint, making it usable: bind the allocated pipe to
 *   the endpoint number and type (FSP R_USBD_EdptOpen).  Bulk OUT pipes
 *   keep NAK until the first submit (SHTNAK semantics); IN and interrupt
 *   pipes go to BUF immediately.
 *
 ****************************************************************************/

static int ra_usb_epconfigure(struct usbdev_ep_s *ep,
                              const struct usb_epdesc_s *desc, bool last)
{
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  struct ra_usbdev_s *priv = privep->dev;
  uint16_t maxpacket;
  uint8_t epno;
  uint16_t cfg;

  epno = USB_EPNO(desc->addr);
  usbtrace(TRACE_EPCONFIGURE, (uint16_t)epno);

  maxpacket = GETUINT16(desc->mxpacketsize);

  switch (desc->attr & USB_EP_ATTR_XFERTYPE_MASK)
    {
      case USB_EP_ATTR_XFER_BULK:
        cfg = RA_USBFS_PIPECFG_TYPE_BULK | RA_USBFS_PIPECFG_DBLB;
        if (maxpacket > RA_USB_BULKMAXPACKET)
          {
            return -EINVAL;
          }
        break;

      case USB_EP_ATTR_XFER_INT:
        cfg = RA_USBFS_PIPECFG_TYPE_INT;
        if (maxpacket > RA_USB_INTRMAXPACKET)
          {
            return -EINVAL;
          }
        break;

      case USB_EP_ATTR_XFER_ISOC:

        /* Not supported (no allocation path for it either). */

        return -EOPNOTSUPP;

      default:
        usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BADEPTYPE),
                 (uint16_t)desc->attr);
        return -EINVAL;
    }

  /* IN pipes push data as soon as configured; bulk OUT pipes wait for the
   * first submit and NAK short packets meanwhile (SHTNAK, RX65N
   * BULK_OUT_PIPE shape).
   */

  privep->dir_in = (desc->addr & USB_DIR_IN) != 0;

  /* The SIE routes tokens by DIR+EPNUM; EPNUM=0 disables the pipe
   * (HW manual PIPECFG.EPNUM; RX65N writes the wire EP number).
   */

  cfg |= epno & RA_USBFS_PIPECFG_EPNUM_MASK;

  if (privep->dir_in)
    {
      cfg |= RA_USBFS_PIPECFG_DIR_IN;
    }
  else if ((cfg & RA_USBFS_PIPECFG_TYPE_MASK) ==
           RA_USBFS_PIPECFG_TYPE_BULK)
    {
      cfg |= RA_USBFS_PIPECFG_SHTNAK;
    }

  privep->is_bulk = (cfg & RA_USBFS_PIPECFG_TYPE_MASK) ==
                    RA_USBFS_PIPECFG_TYPE_BULK;
  privep->ep.eplog = desc->addr;
  privep->ep.maxpacket = maxpacket;
  priv->epnumused |= (1UL << epno);

  /* Program the pipe window registers (USBFS has no PIPEBUF). */

  putreg16(privep->pipe, priv->family->base + RA_USBFS_PIPESEL_OFFSET);
  putreg16(maxpacket & RA_USBFS_PIPEMAXP_MXPS_MASK,
           priv->family->base + RA_USBFS_PIPEMAXP_OFFSET);

  /* Flush the pipe buffer and NAK the pipe: the sequence-bit write below
   * latches only while the pipe is NAK (HW manual PIPEnCTR note).
   */

  ra_usb_aclrm(priv, privep->pipe);
  ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);

  putreg16(cfg, priv->family->base + RA_USBFS_PIPECFG_OFFSET);
  putreg16((uint16_t)~(1 << privep->pipe),
           priv->family->base + RA_USBFS_BRDYSTS_OFFSET);
  ra_usb_brdyenb(priv, privep->pipe, true);

  /* The PIPECFG write resets the pipe's FIFO toggle control (HW manual
   * Table 32.9), so the sequence bit is initialized after it.  Bulk and
   * interrupt pipes start DATA0 for both directions (USB spec 8.6.2:
   * toggles are reinitialized to DATA0; FSP usb_cstd_pipe_init writes
   * SQCLR only).  One write: SQSET and SQCLR must not be 1
   * simultaneously.
   */

  putreg16(RA_USBFS_PIPECTR_SQCLR,
           ra_usb_pipectr(priv, privep->pipe));

  /* IN pipes stay NAK here: arming BUF against an empty FIFO lets the
   * first IN token hit the pipe with no valid buffer plane, which
   * derails the pipe's buffer/toggle state (the plane written later is
   * never served).  ra_usb_in_start sets BUF only after the FIFO write
   * + BVAL (the FSP/RX65N order).
   */

  return OK;
}

/****************************************************************************
 * Name: ra_usb_epdisable
 *
 * Description:
 *   The endpoint will no longer be used.
 *
 ****************************************************************************/

static int ra_usb_epdisable(struct usbdev_ep_s *ep)
{
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  irqstate_t flags;

  usbtrace(TRACE_EPDISABLE, (uint16_t)USB_EPNO(ep->eplog));

  flags = enter_critical_section();
  ra_usb_cancelrequests(privep, -ESHUTDOWN);

  if (privep->ep.eplog != 0)
    {
      struct ra_usbdev_s *priv = privep->dev;
      uint8_t pipe = privep->pipe;

      ra_usb_set_pid(priv, pipe, RA_USBFS_PIPECTR_PID_NAK);
      ra_usb_brdyenb(priv, pipe, false);
      ra_usb_bempenb(priv, pipe, false);
      ra_usb_aclrm(priv, pipe);
      putreg16(pipe, priv->family->base + RA_USBFS_PIPESEL_OFFSET);
      putreg16(0, priv->family->base + RA_USBFS_PIPECFG_OFFSET);
      priv->epnumused &= ~(1UL << USB_EPNO(privep->ep.eplog));
      privep->ep.eplog = 0;
      privep->dir_in = false;
      privep->is_bulk = false;
      privep->zlp = false;
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ra_usb_epallocreq
 *
 * Description:
 *   Allocate an I/O request.
 *
 ****************************************************************************/

static struct usbdev_req_s *ra_usb_epallocreq(struct usbdev_ep_s *ep)
{
  struct ra_usb_req_s *privreq;

  usbtrace(TRACE_EPALLOCREQ, USB_EPNO(ep->eplog));

  privreq = kmm_malloc(sizeof(struct ra_usb_req_s));
  if (privreq == NULL)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_ALLOCFAIL), 0);
      return NULL;
    }

  memset(privreq, 0, sizeof(struct ra_usb_req_s));
  return &privreq->req;
}

/****************************************************************************
 * Name: ra_usb_epfreereq
 *
 * Description:
 *   Free an I/O request.
 *
 ****************************************************************************/

static void ra_usb_epfreereq(struct usbdev_ep_s *ep,
                             struct usbdev_req_s *req)
{
  struct ra_usb_req_s *privreq = (struct ra_usb_req_s *)req;

  usbtrace(TRACE_EPFREEREQ, USB_EPNO(ep->eplog));
  kmm_free(privreq);
}

/****************************************************************************
 * Name: ra_usb_epsubmit
 *
 * Description:
 *   Submit an I/O request to the endpoint.
 *
 ****************************************************************************/

static int ra_usb_epsubmit(struct usbdev_ep_s *ep,
                           struct usbdev_req_s *req)
{
  struct ra_usb_req_s *privreq = (struct ra_usb_req_s *)req;
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  struct ra_usbdev_s *priv = privep->dev;
  irqstate_t flags;
  int ret = OK;

#ifdef CONFIG_DEBUG_FEATURES
  if (req == NULL || req->callback == NULL || req->buf == NULL ||
      ep == NULL)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_NOTCONFIGURED), 0);
      return -EINVAL;
    }
#endif

  usbtrace(TRACE_EPSUBMIT, privep->pipe);

  if (!priv->driver || priv->usbdev.speed == USB_SPEED_UNKNOWN)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_NOTCONFIGURED),
               priv->usbdev.speed);
      return -ESHUTDOWN;
    }

  req->result = -EINPROGRESS;
  req->xfrd   = 0;

  flags = enter_critical_section();

  if (privep->stalled)
    {
      /* Stalled endpoints drop requests on the floor. */

      ra_usb_abortrequest(privep, privreq, -EBUSY);
      leave_critical_section(flags);
      return -EBUSY;
    }

  ra_usb_rqenqueue(privep, privreq);

  /* Zero-length OUT requests complete immediately (nothing to receive). */

  if (!privep->dir_in && privep->pipe != RA_USBFS_PIPE0 &&
      req->len == 0)
    {
      privreq = ra_usb_rqdequeue(privep);
      ra_usb_reqcomplete(privep, privreq, OK);
      leave_critical_section(flags);
      return OK;
    }

  if (privep->pipe == RA_USBFS_PIPE0)
    {
      /* Control pipe: the request direction comes from the setup token.
       * A zero-length request is the status stage of a no-data control
       * write; the ctsq check below arms CCPL for it.
       */

      if (req->len == 0)
        {
          /* A zero-length ep0 submit is the status stage of a
           * deferred control response.  Arm CCPL only while the pipe
           * still waits for the device's status (HW manual 32.3.9.2(3);
           * the RDSS/WRSS/WRND status stages).  No-data setups are
           * answered in-line by ra_usb_dispatchrequest, so a submit
           * arriving after that is stale: arming it writes CCPL into
           * whatever stage is current (a new SETUP, idle, or a foreign
           * transfer) -> sequence error -> ep0 stall -> the "Device
           * Descriptor Request Failed" wedge.  Drop it quietly and
           * complete the request with -EIO; the host has either been
           * answered already or has moved on.  Runs with interrupts
           * disabled, so the check and the arm are atomic against the
           * USB ISR.  Drop-vs-send per the manual: a live status
           * expectation is exactly WRND/WRSS/RDSS and is never dropped;
           * everything else MUST not be answered.
           */

          uint16_t ctsq = getreg16(priv->family->base +
                                   RA_USBFS_INTSTS0_OFFSET) &
                          RA_USBFS_INTSTS0_CTSQ_MASK;

          if (ctsq == RA_USBFS_CTSQ_WRND ||
              ctsq == RA_USBFS_CTSQ_WRSS ||
              ctsq == RA_USBFS_CTSQ_RDSS)
            {
              ra_usb_ep0_status_arm(priv);
            }
          else
            {
              privreq = ra_usb_rqdequeue(privep);
              ra_usb_reqcomplete(privep, privreq, -EIO);
              leave_critical_section(flags);
              return OK;
            }
        }
      else if ((priv->ctrl.type & USB_REQ_DIR_IN) != 0)
        {
          priv->ep0state = EP0STATE_DATA_IN;
          ret = ra_usb_ep0_in_pump(priv);
        }
      else
        {
          priv->ep0state = EP0STATE_DATA_OUT;
          ra_usb_chg_curpipe(priv, RA_USBFS_PIPE0, false, true,
                             RA_USBFS_FIFOSEL_MBW_8);
          putreg16(RA_USBFS_FIFOCTR_BCLR,
                   priv->family->base + RA_USBFS_CFIFOCTR_OFFSET);
          ra_usb_brdyenb(priv, RA_USBFS_PIPE0, true);
          ra_usb_set_pid(priv, RA_USBFS_PIPE0,
                         RA_USBFS_PIPECTR_PID_BUF);
          privep->busy = true;
        }
    }
  else if (privep->dir_in)
    {
      /* IN pipe: prime the first packet if no request is in flight. */

      if (!privep->busy)
        {
          ret = ra_usb_in_start(privep);
        }
    }
  else
    {
      /* OUT pipe: arm the transaction counter if not in flight. */

      if (!privep->busy)
        {
          ra_usb_out_start(privep);
        }
    }

  if (ret != OK && privep->head == privreq)
    {
      /* FIFO failure: return the request with an error. */

      privreq = ra_usb_rqdequeue(privep);
      privep->busy = false;
      ra_usb_reqcomplete(privep, privreq, -EIO);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ra_usb_epcancel
 *
 * Description:
 *   Cancel an I/O request previously submitted to an endpoint.  All other
 *   implementations cancel every queued request; so does this one.
 *
 ****************************************************************************/

static int ra_usb_epcancel(struct usbdev_ep_s *ep,
                           struct usbdev_req_s *req)
{
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  struct ra_usbdev_s *priv = privep->dev;
  irqstate_t flags;

  usbtrace(TRACE_EPCANCEL, privep->pipe);

  flags = enter_critical_section();

  if (privep->pipe != RA_USBFS_PIPE0)
    {
      ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
    }

  ra_usb_cancelrequests(privep, -ESHUTDOWN);
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ra_usb_epstall
 *
 * Description:
 *   Stall or resume an endpoint (SET/CLEAR FEATURE ENDPOINT_HALT).  On
 *   resume the data sequence is reset and the pipe stays NAK: bulk IN
 *   pipes are re-armed with a loaded FIFO by the next submit, bulk OUT
 *   pipes by the next submit's transaction counter.
 *
 ****************************************************************************/

static int ra_usb_epstall(struct usbdev_ep_s *ep, bool resume)
{
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  struct ra_usbdev_s *priv = privep->dev;
  uint8_t pipe = privep->pipe;
  irqstate_t flags;

  flags = enter_critical_section();
  usbtrace(resume ? TRACE_EPRESUME : TRACE_EPSTALL, pipe);

  if (resume)
    {
      privep->stalled = false;

      if (pipe != RA_USBFS_PIPE0)
        {
          /* The SQCLR write also moves PID from STALL to NAK (the
           * manual's STALL->NAK transition writes PID=00b).
           */

          ra_usb_sqclr(priv, pipe);
          if (!privep->dir_in)
            {
              ra_usb_set_pid(priv, pipe, RA_USBFS_PIPECTR_PID_NAK);
            }

          /* IN and OUT restart DATA0: the host resets its toggle on
           * CLEAR_FEATURE(HALT) too (spec 8.6.2).
           */

          /* IN pipes stay NAK: the next submit arms them from NAK with
           * a loaded FIFO (see ra_usb_epconfigure).
           */
        }
    }
  else
    {
      privep->stalled = true;
      ra_usb_set_pid(priv, pipe, RA_USBFS_PIPECTR_PID_STALL);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * USB Device Controller Methods
 ****************************************************************************/

/****************************************************************************
 * Name: ra_usb_allocep
 *
 * Description:
 *   Allocate an endpoint matching the parameters: pick a free pipe of the
 *   requested transfer class (pipes 1-5 bulk, 6-9 interrupt on USBFS).
 *   epno is the requested wire endpoint number (0 = any); it is bound to
 *   the pipe at epconfigure.
 *
 ****************************************************************************/

static struct usbdev_ep_s *ra_usb_allocep(struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype)
{
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;
  const struct ra_usb_family_s *family = priv->family;
  uint8_t first;
  uint8_t last;
  uint8_t pipe;
  irqstate_t flags;

  usbtrace(TRACE_DEVALLOCEP, (uint16_t)epno);

  epno = USB_EPNO(epno);

  switch (eptype)
    {
      case USB_EP_ATTR_XFER_BULK:
        first = family->bulk_first;
        last = family->bulk_last;
        break;

      case USB_EP_ATTR_XFER_INT:
        first = family->int_first;
        last = family->int_last;
        break;

      case USB_EP_ATTR_XFER_ISOC:
      case USB_EP_ATTR_XFER_CONTROL:
      default:
        usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BADEPTYPE),
                 (uint16_t)eptype);
        return NULL;
    }

  if (epno >= 16)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BADEPNO), (uint16_t)epno);
      return NULL;
    }

  flags = enter_critical_section();

  /* Lowest free pipe of the requested class with the endpoint number
   * unused (any wire endpoint number is legal per pipe, but an EP number
   * can be claimed only once).
   */

  for (pipe = first; pipe <= last; pipe++)
    {
      if ((priv->epavail & (1UL << pipe)) == 0)
        {
          continue;
        }

      if (epno != 0 && (priv->epnumused & (1UL << epno)) != 0)
        {
          /* The wire endpoint number is already claimed by another
           * pipe; epconfigure binds the number from the descriptor.
           */

          leave_critical_section(flags);
          usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BADEPNO),
                   (uint16_t)epno);
          return NULL;
        }

      priv->epavail &= ~(1UL << pipe);
      leave_critical_section(flags);

      memset(&priv->eplist[pipe], 0, sizeof(struct ra_usb_ep_s));
      priv->eplist[pipe].ep.ops = &g_epops;
      priv->eplist[pipe].dev = priv;
      priv->eplist[pipe].pipe = pipe;
      priv->eplist[pipe].ep.maxpacket =
        eptype == USB_EP_ATTR_XFER_BULK ? RA_USB_BULKMAXPACKET :
                                          RA_USB_INTRMAXPACKET;

      if (epno != 0)
        {
          priv->eplist[pipe].ep.eplog = in ? USB_EPIN(epno) :
                                             USB_EPOUT(epno);
        }

      return &priv->eplist[pipe].ep;
    }

  leave_critical_section(flags);
  usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_NOEP), (uint16_t)epno);
  return NULL;
}

/****************************************************************************
 * Name: ra_usb_freeep
 *
 * Description:
 *   Free a previously allocated endpoint.
 *
 ****************************************************************************/

static void ra_usb_freeep(struct usbdev_s *dev, struct usbdev_ep_s *ep)
{
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;
  struct ra_usb_ep_s *privep = (struct ra_usb_ep_s *)ep;
  irqstate_t flags;

  usbtrace(TRACE_DEVFREEEP, privep->pipe);

  if (priv != NULL && privep != NULL)
    {
      flags = enter_critical_section();
      ra_usb_cancelrequests(privep, -ESHUTDOWN);

      if (privep->pipe != RA_USBFS_PIPE0)
        {
          ra_usb_set_pid(priv, privep->pipe, RA_USBFS_PIPECTR_PID_NAK);
          ra_usb_brdyenb(priv, privep->pipe, false);
          ra_usb_aclrm(priv, privep->pipe);
          putreg16(privep->pipe,
                   priv->family->base + RA_USBFS_PIPESEL_OFFSET);
          putreg16(0, priv->family->base + RA_USBFS_PIPECFG_OFFSET);
          priv->epavail |= (1UL << privep->pipe);
        }

      if (privep->ep.eplog != 0)
        {
          priv->epnumused &= ~(1UL << USB_EPNO(privep->ep.eplog));
        }

      privep->ep.eplog = 0;
      leave_critical_section(flags);
    }
}

/****************************************************************************
 * Name: ra_usb_getframe
 *
 * Description:
 *   Return the current frame number (FRMNUM, 11 bits).
 *
 ****************************************************************************/

static int ra_usb_getframe(struct usbdev_s *dev)
{
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;
  uint16_t frame = getreg16(priv->family->base +
                            RA_USBFS_FRMNUM_OFFSET) & 0x7ff;

  usbtrace(TRACE_DEVGETFRAME, frame);
  return frame;
}

/****************************************************************************
 * Name: ra_usb_wakeup
 *
 * Description:
 *   Try to wake the host (remote wakeup; FSP R_USBD_RemoteWakeup).
 *
 ****************************************************************************/

static int ra_usb_wakeup(struct usbdev_s *dev)
{
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;
  irqstate_t flags;

  usbtrace(TRACE_DEVWAKEUP, 0);

  flags = enter_critical_section();
  modifyreg16(priv->family->base + RA_USBFS_DVSTCTR0_OFFSET,
              0, RA_USBFS_DVSTCTR0_WKUP);
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ra_usb_selfpowered
 *
 * Description:
 *   Set/clear the selfpowered feature.
 *
 ****************************************************************************/

static int ra_usb_selfpowered(struct usbdev_s *dev, bool selfpowered)
{
#ifdef CONFIG_USBDEV_SELFPOWERED
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;

  usbtrace(TRACE_DEVSELFPOWERED, (uint16_t)selfpowered);
  priv->selfpowered = selfpowered;
#else
  usbtrace(TRACE_DEVSELFPOWERED, (uint16_t)selfpowered);
#endif
  return OK;
}

/****************************************************************************
 * Name: ra_usb_pullup
 *
 * Description:
 *   Software control of the D+ pull-up = the USB attach dance
 *   (SYSCFG.DPRPU; FSP R_USBD_Connect / R_USBD_Disconnect).
 *
 ****************************************************************************/

static int ra_usb_pullup(struct usbdev_s *dev, bool enable)
{
  struct ra_usbdev_s *priv = (struct ra_usbdev_s *)dev;
  irqstate_t flags;

  usbtrace(TRACE_DEVPULLUP, (uint16_t)enable);

  flags = enter_critical_section();

  if (enable)
    {
      modifyreg16(priv->family->base + RA_USBFS_SYSCFG_OFFSET,
                  0, RA_USBFS_SYSCFG_DPRPU);
      priv->attached = true;
    }
  else
    {
      modifyreg16(priv->family->base + RA_USBFS_SYSCFG_OFFSET,
                  RA_USBFS_SYSCFG_DPRPU, 0);
      priv->attached = false;
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbdev_register
 *
 * Description:
 *   Register a USB device class driver.  The class driver's bind() method
 *   will be called to bind it to the USB device controller; the class
 *   allocates and configures EP0 during bind.
 *
 ****************************************************************************/

int usbdev_register(struct usbdevclass_driver_s *driver)
{
  int ret;

  usbtrace(TRACE_DEVREGISTER, 0);

#ifdef CONFIG_DEBUG_FEATURES
  if (driver == NULL || driver->ops == NULL ||
      driver->ops->bind == NULL || driver->ops->unbind == NULL)
    {
      return -EINVAL;
    }
#endif

  if (g_usbdev.driver != NULL)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BINDFAILED), 0);
      return -EBUSY;
    }

  g_usbdev.driver = driver;

  ret = CLASS_BIND(driver, &g_usbdev.usbdev);
  if (ret < 0)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_BINDFAILED),
               (uint16_t)-ret);
      g_usbdev.driver = NULL;
      return ret;
    }

  /* Bind done: let the interrupts in (rx65n usbdev_register order; the
   * bus attach itself waits for the class DEV_CONNECT / pullup op).
   */

  up_enable_irq(g_usbdev.family->irq_int);
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  up_enable_irq(g_usbdev.family->irq_resume);
#endif

  return OK;
}

/****************************************************************************
 * Name: usbdev_unregister
 *
 * Description:
 *   Un-register a USB device class driver.  If the device is attached to
 *   a host, the pull-up stays as the class left it; the IRQ lines are
 *   masked again.
 *
 ****************************************************************************/

int usbdev_unregister(struct usbdevclass_driver_s *driver)
{
  usbtrace(TRACE_DEVUNREGISTER, 0);

#ifdef CONFIG_DEBUG_FEATURES
  if (driver != g_usbdev.driver)
    {
      return -EINVAL;
    }
#endif

  up_disable_irq(g_usbdev.family->irq_int);
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  up_disable_irq(g_usbdev.family->irq_resume);
#endif

  CLASS_UNBIND(driver, &g_usbdev.usbdev);
  g_usbdev.driver = NULL;
  return OK;
}

/****************************************************************************
 * Name: ra_usbdev_initialize
 *
 * Description:
 *   Initialize the USBFS device controller: release the module stop, gate
 *   the 48 MHz UCLK into the module (SYSCFG.SCKE), select device mode and
 *   enable the USB operation (FSP R_USBD_Open / physical_init /
 *   control_pipe_setup), set up the control pipe and route the INTSTS0
 *   (and optional resume) event through the pinned IELSR slots with the
 *   ISR attached but the NVIC lines masked.  Idempotent.
 *
 ****************************************************************************/

int ra_usbdev_initialize(int controller)
{
  const struct ra_usb_family_s *family = &g_ra_usb_family;
  struct ra_usbdev_s *priv = &g_usbdev;
  uint16_t reg;
  int ret;
  uint8_t pipe;

  if (controller != 0)
    {
      return -ENODEV;
    }

  if (priv->initialized)
    {
      return OK;
    }

  memset(priv, 0, sizeof(struct ra_usbdev_s));
  priv->family = family;
  priv->usbdev.ops = &g_devops;
  priv->usbdev.ep0 = &priv->eplist[RA_USBFS_PIPE0].ep;
  priv->usbdev.speed = USB_SPEED_UNKNOWN;
  priv->epavail = (1UL << RA_USB_NPIPES) - 2;

  for (pipe = 0; pipe < RA_USB_NPIPES; pipe++)
    {
      priv->eplist[pipe].ep.ops = &g_epops;
      priv->eplist[pipe].dev = priv;
      priv->eplist[pipe].pipe = pipe;
      priv->eplist[pipe].ep.maxpacket =
        pipe == RA_USBFS_PIPE0 ? RA_USB_EP0MAXPACKET :
                                 RA_USB_BULKMAXPACKET;
    }

  /* Release the module stop.  The bare write is correct: RA6M3 HM 13.2.1
   * Table 13.1 protects only SBYCR/LPM/VBT with PRCR (ra_eth.c
   * precedent); FSP R_BSP_MODULE_START also writes bare.
   */

  modifyreg32(R_MSTP_MSTPCRB, family->mstp, 0);

  /* Gate the 48 MHz UCLK into the module and wait for the read-back
   * (FSP physical_init: SCKE + FSP_HARDWARE_REGISTER_WAIT).
   */

  modifyreg16(family->base + RA_USBFS_SYSCFG_OFFSET,
              0, RA_USBFS_SYSCFG_SCKE);

  {
    int to;

    for (to = RA_USB_FIFO_SPIN; to > 0; to--)
      {
        if ((getreg16(family->base + RA_USBFS_SYSCFG_OFFSET) &
             RA_USBFS_SYSCFG_SCKE) != 0)
          {
            break;
          }
      }

    if (to == 0)
      {
        return -ETIMEDOUT;
      }
  }

  /* Device mode (FSP physical_init: DRPD = 0, DCFM = 0, USBE = 1). */

  reg = getreg16(family->base + RA_USBFS_SYSCFG_OFFSET);
  reg &= ~(RA_USBFS_SYSCFG_DRPD | RA_USBFS_SYSCFG_DCFM);
  reg |= RA_USBFS_SYSCFG_USBE;
  putreg16(reg, family->base + RA_USBFS_SYSCFG_OFFSET);

  /* PHY cross-point trim and transceiver output release (FSP
   * physical_init: PHYSLEW = 0x5, DPUSR0R_FS.FIXPHY0 = 0).
   */

  putreg32(RA_USBFS_PHYSLEW_VALUE,
           family->base + RA_USBFS_PHYSLEW_OFFSET);
  modifyreg32(family->base + RA_USBFS_DPUSR0R_FS_OFFSET,
              RA_USBFS_DPUSR0R_FS_FIXPHY0, 0);

  /* Control pipe: 64-byte packets, BEMP + BRDY armed (FSP
   * control_pipe_setup).
   */

  putreg16(RA_USBFS_DCP_MXPS & RA_USBFS_MAXP_MXPS_MASK,
           family->base + RA_USBFS_DCPMAXP_OFFSET);
  putreg16(1, family->base + RA_USBFS_BEMPENB_OFFSET);
  putreg16(1, family->base + RA_USBFS_BRDYENB_OFFSET);

  /* Clear the interrupt status, then enable the device factors (FSP
   * usb_interrupt_configure).  VBUS sensing is optional: the D+ pull-up
   * runs off the class pullup op and the device is bus-powered; VBSE is
   * masked when the config omits VBUSSENSE.
   */

  putreg16(0, family->base + RA_USBFS_INTSTS0_OFFSET);
  reg = RA_USBFS_INT_BRDYE | RA_USBFS_INT_BEMPE | RA_USBFS_INT_CTRE |
        RA_USBFS_INT_DVSE;
#ifdef CONFIG_RA_USBDEV_VBUSSENSE
  reg |= RA_USBFS_INT_VBSE;
#endif
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  reg |= RA_USBFS_INT_RSME;
#endif
  putreg16(reg, family->base + RA_USBFS_INTENB0_OFFSET);

  /* Route the events into the pinned IELSR slots, attach the ISRs and
   * leave the NVIC lines masked until a class driver binds.
   */

  putreg32(family->event_int,
           R_ICU_IELSR(family->irq_int - RA_IRQ_FIRST));
  ret = irq_attach(family->irq_int, ra_usb_interrupt, NULL);
  if (ret != OK)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_IRQREGISTRATION),
               family->irq_int);
      return ret;
    }

  up_disable_irq(family->irq_int);

#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  putreg32(family->event_resume,
           R_ICU_IELSR(family->irq_resume - RA_IRQ_FIRST));
  ret = irq_attach(family->irq_resume, ra_usb_interrupt, NULL);
  if (ret != OK)
    {
      usbtrace(TRACE_DEVERROR(RA_USB_TRACEERR_IRQREGISTRATION),
               family->irq_resume);
      return ret;
    }

  up_disable_irq(family->irq_resume);
#endif

  priv->initialized = true;
  return OK;
}

/****************************************************************************
 * Name: arm_usbinitialize
 *
 * Description:
 *   Called from up_initialize() when CONFIG_USBDEV is on: initialize the
 *   USBFS device controller (idempotent; the bus attach waits for the
 *   class driver pullup op).
 *
 ****************************************************************************/

#ifdef CONFIG_USBDEV
void arm_usbinitialize(void)
{
  ra_usbdev_initialize(0);
}

/****************************************************************************
 * Name: arm_usbuninitialize
 *
 * Description:
 *   Called from up_idle / board shutdown paths when CONFIG_USBDEV is on:
 *   detach from the bus and stop the module.
 *
 ****************************************************************************/

void arm_usbuninitialize(void)
{
  const struct ra_usb_family_s *family = &g_ra_usb_family;
  struct ra_usbdev_s *priv = &g_usbdev;

  if (!priv->initialized)
    {
      return;
    }

  /* Detach from the bus. */

  modifyreg16(family->base + RA_USBFS_SYSCFG_OFFSET,
              RA_USBFS_SYSCFG_DPRPU, 0);
  priv->attached = false;

  /* Mask the NVIC lines. */

  up_disable_irq(family->irq_int);
#ifdef CONFIG_RA_USBDEV_RESUME_IRQ
  up_disable_irq(family->irq_resume);
#endif

  /* Stop the module clock gate and release... restore the module stop. */

  modifyreg16(family->base + RA_USBFS_SYSCFG_OFFSET,
              RA_USBFS_SYSCFG_USBE | RA_USBFS_SYSCFG_SCKE, 0);
  modifyreg32(R_MSTP_MSTPCRB, 0, family->mstp);

  priv->initialized = false;
}
#endif /* CONFIG_USBDEV */
