# The LiteX BIOS without its command handlers (the console is disabled, see soc/ulx3s_sampler.py)
# and, with SDCARD_BOOT_DISABLE and CONFIG_BIOS_NO_PROMPT, without SD-card boot (FatFs) and the
# banner: it boots from flash or serial in 7 block RAMs instead of 13. The sources and the rules
# are LiteX's own.
include ../include/generated/variables.mak
override BIOS_DIRECTORY := $(SOC_DIRECTORY)/software/bios
override OBJECTS := boot-helper.o boot.o helpers.o main.o crt0.o
include $(BIOS_DIRECTORY)/Makefile
