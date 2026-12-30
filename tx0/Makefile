obj-m := rpitx_tx0.o
KDIR ?= /lib/modules/$(shell uname -r)/build
.PHONY: all clean load

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

load: all
	@test -e /dev/rpitx-tx0 || sudo /sbin/insmod "$(CURDIR)/rpitx_tx0.ko"
	sudo setfacl -m u:$$(id -un):w /dev/rpitx-tx0

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
