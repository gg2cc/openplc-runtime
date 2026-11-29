SDK_ROOT_PATH ?= /home/ld/RK3562/rk3562_linux_sdk_release_v1.2.0
SYSROOT ?= /home/ld/RK3562/sysroots/armv8a-linux
CROSS_COMPILE ?= $(SDK_ROOT_PATH)/prebuilts/gcc/linux-x86/aarch64/gcc-arm-10.3-2021.07-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-

CC = $(CROSS_COMPILE)gcc

CPPFLAGS += -I.. -I../../.. -I../cjson
CFLAGS += -O2 -std=gnu11 -fPIC -Wall -Wextra
LDFLAGS += -shared
LDLIBS += -pthread

ifneq ($(strip $(SYSROOT)),)
CPPFLAGS += -I$(SYSROOT)/usr/include
LDFLAGS += -L$(SYSROOT)/usr/lib -L$(SYSROOT)/usr/lib64 -Wl,-rpath-link,$(SYSROOT)/usr/lib -Wl,-rpath-link,$(SYSROOT)/usr/lib64
endif

TARGET ?= libserial_plugin.so
SOURCES = serial_plugin.c ../plugin_logger.c ../cjson/cJSON.c
HEADERS = ../plugin_logger.h ../cjson/cJSON.h ../../../plugin_types.h ../../../../lib/plc_image_types.h

all: $(TARGET)

$(TARGET): $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(CFLAGS) -o "$@" $(SOURCES) $(LDFLAGS) $(LDLIBS)

clean:
	rm -f "$(TARGET)"

.PHONY: all clean

# make -C core/src/drivers/plugins/native/serial
