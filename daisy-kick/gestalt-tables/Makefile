# One-time loader: writes GESTALT's 512 wave tables into a Kick Seed's QSPI
# flash. See gestalt_tables.cpp.
TARGET = gestalt_tables
CPP_SOURCES = gestalt_tables.cpp
OPT = -Os

-include ../local.mk
LIBDAISY_DIR ?= ../../libDaisy
DAISYSP_DIR ?= ../../DaisySP

SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
