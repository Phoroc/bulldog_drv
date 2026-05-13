KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build
INSTALL_MOD_DIR := updates

.PHONY: all modules clean install-etc uninstall-etc install uninstall

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install-etc:
	install -D -m 644 ./etc/bulldog.fw /lib/firmware/bulldog.fw
	install -D -m 644 ./etc/99-bulldog.rules /etc/udev/rules.d/99-bulldog.rules

uninstall-etc:
	rm -f /lib/firmware/bulldog.fw
	rm -f /etc/udev/rules.d/99-bulldog.rules

install: install-etc
	$(MAKE) INSTALL_MOD_DIR=$(INSTALL_MOD_DIR) -C $(KDIR) M=$(CURDIR) modules_install
	depmod -a $(KVER)
	modprobe bulldog

uninstall: uninstall-etc
	modprobe -r bulldog
	rm -f /lib/modules/$(KVER)/$(INSTALL_MOD_DIR)/bulldog.ko*
	depmod -a $(KVER)
