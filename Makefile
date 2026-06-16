PORT     ?= $(shell ls /dev/cu.usbserial-* /dev/cu.wchusbserial-* 2>/dev/null | head -1)
VARIANT  ?= default
BAUD     ?= 460800
IDF      = . ~/Projects/ESP32/esp-idf/export.sh 2>/dev/null && idf.py

.DEFAULT_GOAL := build

build:
	$(IDF) -DVARIANT=$(VARIANT) build

flash:
	$(IDF) -DVARIANT=$(VARIANT) -p $(PORT) -b $(BAUD) flash

monitor:
	$(IDF) -p $(PORT) monitor

flash-monitor:
	$(IDF) -DVARIANT=$(VARIANT) -p $(PORT) -b $(BAUD) flash monitor

menuconfig:
	$(IDF) menuconfig

clean:
	$(IDF) fullclean

.PHONY: build flash monitor flash-monitor menuconfig clean
