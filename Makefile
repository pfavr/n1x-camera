# SPDX-License-Identifier: GPL-2.0-only
KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

install: all
	rm -f /lib/modules/$(KVER)/updates/n1x_cam.ko
	install -D -m 644 n1x_cam.ko /lib/modules/$(KVER)/extra/n1x_cam.ko
	depmod -a $(KVER)

uninstall:
	rm -f /lib/modules/$(KVER)/updates/n1x_cam.ko
	rm -f /lib/modules/$(KVER)/extra/n1x_cam.ko
	depmod -a $(KVER)

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
