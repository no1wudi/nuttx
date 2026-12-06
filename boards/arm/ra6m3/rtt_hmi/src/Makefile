############################################################################
# boards/arm/ra6m3/rtt_hmi/src/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################

include $(TOPDIR)/Make.defs

# Board glue reaches the family/common arch headers (ra_gpio.h, ra_sci_spi.h,
# pinmap defs) directly; am67 t3-gem-o1/src/Makefile precedent.

CFLAGS += ${INCDIR_PREFIX}$(TOPDIR)$(DELIM)arch$(DELIM)arm$(DELIM)src$(DELIM)ra6m3
CFLAGS += ${INCDIR_PREFIX}$(TOPDIR)$(DELIM)arch$(DELIM)arm$(DELIM)src$(DELIM)common$(DELIM)renesas$(DELIM)ra

CSRCS = ra6m3_boot.c ra6m3_bringup.c

ifeq ($(CONFIG_INPUT_GT9XX),y)
CSRCS += ra6m3_touch.c
endif

ifeq ($(CONFIG_PWM),y)
CSRCS += ra6m3_pwm.c
endif

ifeq ($(CONFIG_BOARDCTL_USBDEVCTRL),y)
# USB device glue: composite (conn) + standalone MSC (msconn) init path
CSRCS += rtt_hmi_usbdev.c
endif

include $(TOPDIR)/boards/Board.mk
