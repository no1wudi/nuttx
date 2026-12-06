# ##############################################################################
# arch/arm/src/ra6m3/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

set(SRCS ra_start.c ra_clockconfig.c ra_lowputc.c)

# The SCI pair lives in the common layer; ra6m3 consumes it by path (see
# common/renesas/ra).

list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_icu.c
     ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_sci_serial.c)

if(CONFIG_RA_IIC0)
  # The IIC driver lives in the common layer; ra6m3 consumes it by path (see
  # common/renesas/ra)
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_iic.c)
endif()

if(CONFIG_RA_PWM)
  # The GPT PWM lower half lives in the common layer; ra6m3 consumes it by path
  # (see common/renesas/ra).  The CONFIG_RA_PWM gate comes from this family's
  # Kconfig; on ra4 the same name is the legacy driver's gate.
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_pwm.c)
endif()

if(CONFIG_RA_SDHI)
  # The SDHI host controller lives in the common layer; ra6m3 consumes it by
  # path (see common/renesas/ra)
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_sdio.c)
endif()

if(CONFIG_RA_DMAC)
  # The DMAC driver lives in the common layer; ra6m3 consumes it by path (see
  # common/renesas/ra).  The CONFIG_RA_DMAC gate comes from this family's
  # Kconfig (RA_SDHI1_DMA selects it).
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_dmac.c)
endif()

if(CONFIG_RA_ETHER0)
  # The ETHERC/EDMAC driver lives in the common layer; ra6m3 consumes it by path
  # (see common/renesas/ra).  CONFIG_RA_ETHER0 comes from the shared
  # Kconfig.have (RA6M3 selects RA_HAVE_ETHER).
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_eth.c)
endif()

if(CONFIG_RA_DTC)
  # The DTC driver lives in the common layer; ra6m3 consumes it by path (see
  # common/renesas/ra).  The CONFIG_RA_DTC gate comes from this family's
  # Kconfig; nothing selects it yet.
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_dtc.c)
endif()

if(CONFIG_RA_USBDEV)
  # The USBFS device controller driver lives in the common layer; ra6m3 consumes
  # it by path (see common/renesas/ra).  CONFIG_RA_USBDEV comes from this
  # family's Kconfig (device mode only; selects USBDEV).
  list(APPEND SRCS ${NUTTX_DIR}/arch/arm/src/common/renesas/ra/ra_usbdev.c)
endif()

target_sources(arch PRIVATE ${SRCS})

add_subdirectory(${NUTTX_DIR}/arch/arm/src/common/renesas/ra ra_common)
