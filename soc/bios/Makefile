# The LiteX BIOS without its command handlers (the console is disabled, see soc/ulx3s_sampler.py)
# and, with SDCARD_BOOT_DISABLE, without SD-card boot (FatFs): it boots from flash or serial and
# needs 8 block RAMs instead of 14. The sources and the rules are LiteX's own.
include ../include/generated/variables.mak
override BIOS_DIRECTORY := $(SOC_DIRECTORY)/software/bios
override OBJECTS := boot-helper.o boot.o helpers.o main.o crt0.o
include $(BIOS_DIRECTORY)/Makefile
