/****************************************************************************
 * arch/arm/src/common/renesas/ra/ra_dtc.c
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

/* Data Transfer Controller (DTC), shared by the RA families.  Everything
 * that differs per family (the DTC block base, the TrustZone DTCVBR_SEC
 * alias, the shared DMAC/DTC module-stop register and the IELSR slot count)
 * is data in one g_ra_dtc_family table, assembled below from the family
 * hardware headers.
 *
 * The vector table is a plain array of 32-bit words in SRAM (RA8M1 User's
 * Manual, figure 17.3), one per IELSR slot, pointed to by DTCVBR (and, on
 * TrustZone families, by DTCVBR_SEC too -- both are programmed with the
 * same address as a belt-and-braces measure: which one a given vector's
 * DTC activation actually reads depends on that IELSR slot's security
 * attribution, in ICU.ICUSARG/H/I, which this port does not currently
 * touch, so its reset state is what decides).  Each entry's bits 31:2 are
 * the start address of that vector's transfer information block (struct
 * dtc_transfer_info_s, see ra_dtc.h); bit 0 selects privileged/
 * unprivileged access -- always privileged here.
 *
 * DTC and DMAC share one module-stop bit (FSP bsp_module_stop.h has a
 * single entry for both IPs): MSTPCRA.MSTPA22 on RA8M1, bit 22 of
 * R_SYSTEM MSTPCRA on RA6M3.  On RA6M3 that register sits behind the PRCR
 * write key (same unlock discipline as ra_dmac.c); the RA8M1 MSTP block is
 * written bare, as this driver always did.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <stdint.h>
#include <string.h>

#include <arch/barriers.h>

#include <nuttx/cache.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "ra_dtc.h"
#include "ra_icu.h"
#include "hardware/ra_dtc.h"
#include "hardware/ra_mstp.h"

#ifdef CONFIG_RA8M1_FAMILY
#  include "hardware/ra8m1_dtc.h"
#endif

#ifdef CONFIG_RA6M3_FAMILY
#  include "hardware/ra_memorymap.h"
#  include "hardware/ra_system.h"
#endif

#ifdef CONFIG_RA_DTC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_RA8M1_FAMILY
#  define RA_DTC_NSLOTS RA8M1_DTC_NSLOTS
#endif

#ifdef CONFIG_RA6M3_FAMILY
#  define RA_DTC_NSLOTS 96  /* CMSIS IELSR[96]; BSP_ICU_VECTOR_MAX_ENTRIES */
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_RA8M1_FAMILY

/* RA8M1 family table (facts from ra8m1_dtc.h/ra8m1_mstp.h): the flat,
 * no-TrustZone image keeps DTCVBR and DTCVBR_SEC programmed with the same
 * table address.
 */

static const struct ra_dtc_family_s g_ra_dtc_family =
{
  .nslots     = RA8M1_DTC_NSLOTS,
  .dtc_base   = R_DTC_BASE,
  .dtcvbr_sec = R_DTC_BASE + R_DTC_DTCVBR_SEC_OFFSET,
  .mstp_reg   = R_MSTP_MSTPCRA,
  .mstp_mask  = R_MSTP_MSTPCRA_MSTPA22
};

#endif /* CONFIG_RA8M1_FAMILY */

#ifdef CONFIG_RA6M3_FAMILY

/* RA6M3 family table (facts from ra6m3_memorymap.h/ra6m3_mstp.h): no
 * TrustZone, so no DTCVBR_SEC alias.  DTCADMOD exists on this family but
 * is left at its reset value (full-address mode), like DTCCR.RRS below.
 */

static const struct ra_dtc_family_s g_ra_dtc_family =
{
  .nslots     = RA_DTC_NSLOTS,
  .dtc_base   = R_DTC_BASE,
  .dtcvbr_sec = 0,
  .mstp_reg   = R_SYSTEM_MSTPCRA,
  .mstp_mask  = R_MSTP_MSTPCRA_DMAC_DTC
};

#endif /* CONFIG_RA6M3_FAMILY */

/* One 32-bit entry per IELSR slot.  1024-byte aligned, per RA8M1 User's
 * Manual 17.3.1; this is also the alignment DTCVBR(_SEC) itself is shifted
 * for.
 */

static uint32_t g_dtc_vectbl[RA_DTC_NSLOTS]
  aligned_data(R_DTC_VECTBL_ALIGN);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dtc_module_start
 *
 * Description:
 *   Release the shared DMAC/DTC module-stop bit.  On RA6M3 the MSTPCRA
 *   register sits behind the PRCR write key; on RA8M1 the MSTP block is
 *   written bare.
 *
 ****************************************************************************/

static void dtc_module_start(void)
{
#ifdef CONFIG_RA6M3_FAMILY
  putreg16(R_SYSTEM_PRCR_S_PRKEY_V0XA5 | R_SYSTEM_PRCR_S_PRC1,
           R_SYSTEM_PRCR_S);
  modifyreg32(g_ra_dtc_family.mstp_reg, g_ra_dtc_family.mstp_mask, 0);
  getreg32(g_ra_dtc_family.mstp_reg);
  putreg16(R_SYSTEM_PRCR_S_PRKEY_V0XA5, R_SYSTEM_PRCR_S);
#else
  modifyreg32(g_ra_dtc_family.mstp_reg, g_ra_dtc_family.mstp_mask, 0);
  getreg32(g_ra_dtc_family.mstp_reg);
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra8m1_dtc_vectbl_entry
 ****************************************************************************/

uint32_t *ra8m1_dtc_vectbl_entry(uint32_t vectbl_base, uint8_t vector)
{
  return (uint32_t *)(vectbl_base + ((uint32_t)vector << 2));
}

/****************************************************************************
 * Name: ra8m1_dtc_vectbl_set
 ****************************************************************************/

void ra8m1_dtc_vectbl_set(uint32_t vectbl_base, uint8_t vector,
                          FAR struct dtc_transfer_info_s *info)
{
  DEBUGASSERT(((uintptr_t)info & 3) == 0);

  *ra8m1_dtc_vectbl_entry(vectbl_base, vector) =
    ((uint32_t)info) & R_DTC_VECTBL_ADDR_MASK;
}

/****************************************************************************
 * Name: ra8m1_dtc_transfer_info
 ****************************************************************************/

FAR struct dtc_transfer_info_s *
ra8m1_dtc_transfer_info(uint32_t vectbl_base, uint8_t vector)
{
  uint32_t entry = *ra8m1_dtc_vectbl_entry(vectbl_base, vector);

  return (FAR struct dtc_transfer_info_s *)(entry & R_DTC_VECTBL_ADDR_MASK);
}

/****************************************************************************
 * Name: ra_dtc_initialize
 ****************************************************************************/

void ra_dtc_initialize(void)
{
  uint32_t vectbl_addr = (uint32_t)g_dtc_vectbl;

  DEBUGASSERT((vectbl_addr & (R_DTC_VECTBL_ALIGN - 1)) == 0);

  /* Release the shared DMAC/DTC module-stop bit */

  dtc_module_start();

  /* Every entry starts unset (0): no vector activates the DTC until
   * ra_dtc_configure() points it at a real transfer information block.
   */

  memset(g_dtc_vectbl, 0, sizeof(g_dtc_vectbl));
  up_clean_dcache(vectbl_addr, vectbl_addr + sizeof(g_dtc_vectbl));

  /* Program the vector table base.  See the file header comment on why
   * both DTCVBR and DTCVBR_SEC get the same address on TrustZone families.
   */

  putreg32(vectbl_addr, g_ra_dtc_family.dtc_base + R_DTC_DTCVBR_OFFSET);

  if (g_ra_dtc_family.dtcvbr_sec != 0)
    {
      putreg32(vectbl_addr, g_ra_dtc_family.dtcvbr_sec);
    }

  /* Leave DTCCR.RRS (read-skip) at its reset value of 0: with read-skip
   * enabled the DTC would reuse the previous transfer information instead
   * of re-reading what ra_dtc_configure() just wrote.
   */

  UP_DSB();

  putreg8(R_DTC_DTCST_DTCST,
          g_ra_dtc_family.dtc_base + R_DTC_DTCST_OFFSET);
}

/****************************************************************************
 * Name: ra_dtc_configure
 ****************************************************************************/

void ra_dtc_configure(uint8_t vector, FAR struct dtc_transfer_info_s *info)
{
  uint32_t vectbl_addr = (uint32_t)g_dtc_vectbl;
  uintptr_t info_addr = (uintptr_t)info;

  DEBUGASSERT(vector < g_ra_dtc_family.nslots);

  ra8m1_dtc_vectbl_set(vectbl_addr, vector, info);

  up_clean_dcache(info_addr, info_addr + sizeof(*info));
  up_clean_dcache(vectbl_addr + ((uint32_t)vector << 2),
                  vectbl_addr + ((uint32_t)vector << 2) + sizeof(uint32_t));

  UP_DSB();
}

/****************************************************************************
 * Name: ra_dtc_enable
 ****************************************************************************/

void ra_dtc_enable(uint8_t vector)
{
  DEBUGASSERT(vector < g_ra_dtc_family.nslots);

  modifyreg32(R_ICU_IELSR(vector), 0, R_ICU_IELSR_DTCE);
}

/****************************************************************************
 * Name: ra_dtc_disable
 ****************************************************************************/

void ra_dtc_disable(uint8_t vector)
{
  DEBUGASSERT(vector < g_ra_dtc_family.nslots);

  modifyreg32(R_ICU_IELSR(vector), R_ICU_IELSR_DTCE, 0);
}

#endif /* CONFIG_RA_DTC */
