CFLAGS ?= -Wall -O3 -Wno-unused-variable
CFLAGS += -std=c++11 -fPIC -MMD -MP
CXXFLAGS ?= -std=c++11 -Wall -O3 -Wno-unused-variable -I /opt/vc/include 
CXXFLAGS += -std=c++11 -Wall -O3 -Wno-unused-variable -fPIC -MMD -MP
KERNEL_DIR := /lib/modules/$(shell uname -r)
PIOFM_INC := $(patsubst %/linux/pio_rp1.h,%,$(firstword $(wildcard $(KERNEL_DIR)/source/include/linux/pio_rp1.h $(KERNEL_DIR)/build/include/linux/pio_rp1.h)))
ifneq ($(strip $(PIOFM_INC)),)
CFLAGS += -idirafter $(PIOFM_INC)
CXXFLAGS += -idirafter $(PIOFM_INC)
else
ifneq ($(wildcard /dev/pio0),)
ifeq ($(origin PIOFM_INC),file)
$(error Install the running kernel's RP1 headers or set PIOFM_INC to the target kernel include directory)
endif
endif
# No rp1-pio kernel headers (not a Raspberry Pi 5): compile a stub for the
# /dev/pio0 helper so librpitx and rpitx stay linkable on other boards.
CFLAGS += -DPIO_RP1_STUB
endif
LDFLAGS ?= -lm -lrt -lpthread  
LDFLAGS += -fPIC
CXX ?= c++
CC ?= cc
PREFIX ?= /usr/local/
SRCCC=$(wildcard *.c)
SRCXX=$(wildcard *.cpp)
OBJS=$(SRCCC:.c=.o)
OBJS+=$(SRCXX:.cpp=.o)

all: librpitx.a librpitx.so

# $< not $^: with -MMD the .d files add every header as a prerequisite, and
# $^ would hand those headers to the compiler too, which silently builds .gch
# precompiled headers that then shadow the real ones on later builds.
%.o: %.c
	$(CXX) $(CFLAGS) -c $< -o $@

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# the /dev/pio0 helper must be plain C (the kernel PIO header is not C++-safe)
pio_rp1_helper.o: pio_rp1_helper.c $(firstword $(MAKEFILE_LIST))
	$(CC) $(filter-out -std=c++11,$(CFLAGS)) -c $< -o $@

.PHONY: internal-pio
internal-pio: pio_rp1_helper.c
	test -n "$(PIOFM_INC)" && test -n "$(INTERNAL_OBJ)"
	$(CC) $(filter-out -std=c++11,$(CFLAGS)) -DRP1_INTERNAL_TEST -c $< -o "$(INTERNAL_OBJ)"

librpitx.a: $(OBJS)
	$(AR) rc $@ $^

librpitx.so: $(OBJS)
	$(CXX) -fPIC -shared -o $@ $^ $(LDFLAGS) 

install: librpitx.a
	mkdir -p $(PREFIX)/include/librpitx
	install *.h $(PREFIX)/include/librpitx
	mkdir -p $(PREFIX)/lib
	install librpitx.a $(PREFIX)/lib

clean:
	rm -f $(OBJS) *.a *.so *.d

-include $(OBJS:.o=.d)
