TARGET = midi_acid_monitor
CPP_SOURCES = midi_acid_monitor.cpp $(wildcard vendor/open303/*.cpp)
# Keep the full native Open303 adapter within the Seed's internal 128 KB flash.
OPT ?= -Os -fno-unroll-loops -fno-inline-functions -fno-ipa-cp -fno-partial-inlining
-include local.mk
LIBDAISY_DIR ?= ../libDaisy
DAISYSP_DIR ?= ../DaisySP
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
# This firmware initializes its one shared Open303 voice before audio starts;
# thread-safe local-static guards and atexit destructors are unnecessary.
CPPFLAGS += -fno-threadsafe-statics -fno-use-cxa-atexit
LDFLAGS += -Wl,--defsym=USART3_IRQHandler=AcidMidiRxIrq -Wl,--undefined=AcidMidiRxIrq
LDFLAGS += -Wl,--relax
