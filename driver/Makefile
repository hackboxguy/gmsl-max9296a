# SPDX-License-Identifier: GPL-2.0
# Out-of-tree build of the MAX9296A deserializer hub driver.
#
#   make                      native build against the running kernel
#   make KERNEL_SRC=<dir> ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-

obj-m := gmsl_max9296a.o
ccflags-y += -I$(src)/../include

KERNEL_SRC ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules

modules_install:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules_install

clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) clean

.PHONY: all modules_install clean
