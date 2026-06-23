obj-m += ov9281_tegra.o

KDIR  := /lib/modules/$(shell uname -r)/build
OOT   := /usr/src/nvidia/nvidia-oot

ccflags-y += -I$(OOT)/include
KBUILD_EXTRA_SYMBOLS := $(OOT)/Module.symvers

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
