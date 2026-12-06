# ##############################################################################
# boards/arm/ra6m3/rtt_hmi/src/CMakeLists.txt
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

set(SRCS ra6m3_boot.c ra6m3_bringup.c)

if(CONFIG_INPUT_GT9XX)
  list(APPEND SRCS ra6m3_touch.c)
endif()

if(CONFIG_PWM)
  list(APPEND SRCS ra6m3_pwm.c)
endif()

if(CONFIG_BOARDCTL_USBDEVCTRL)
  # USB device glue: composite (conn) + standalone MSC (msconn) init path
  list(APPEND SRCS rtt_hmi_usbdev.c)
endif()

target_sources(board PRIVATE ${SRCS})

# Board sources include arch headers directly ("ra_gpio.h", "ra_sci_spi.h",
# "arm_internal.h"); list the arch include dirs here instead of relying on
# global propagation.

target_include_directories(
  board PRIVATE ${NUTTX_CHIP_ABS_DIR} ${NUTTX_CHIP_ABS_DIR}/common/renesas/ra)

set_property(GLOBAL PROPERTY LD_SCRIPT "${NUTTX_BOARD_DIR}/scripts/rtt_hmi.ld")
