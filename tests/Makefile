# SPDX-License-Identifier: GPL-3.0-or-later
# XMBflac host tests: the pure modules (no PSP calls), built with the host
# compiler and sanitizers.
#
#   make -C tests          build and run

CC      ?= cc
BUILD   := ../build/tests
SRCDIR  := ../src

UNIT_SRCS := test_main.c test_path.c test_flac_meta.c test_meta_cache.c test_wav.c test_cover.c \
             test_xmb.c test_clock.c test_hrir.c mips_sim.c host_mem.c $(SRCDIR)/path.c \
             $(SRCDIR)/meta_cache.c $(SRCDIR)/flac_meta.c $(SRCDIR)/wav.c \
             $(SRCDIR)/cpu_clock.c $(SRCDIR)/jpeg.c $(SRCDIR)/cover.c $(SRCDIR)/xmb_tramp.c \
             $(SRCDIR)/flac_names.c $(SRCDIR)/rco_icon.c $(SRCDIR)/flac_icon_data.c \
             $(SRCDIR)/hrir.c $(SRCDIR)/vfpu_worker.c

# Round trip through ffmpeg; skipped without it (see test_decoder.c).
DECODER_SRCS := test_decoder.c host_mem.c $(SRCDIR)/flac_decoder.c \
                $(SRCDIR)/drflac_impl.c $(SRCDIR)/hrir.c $(SRCDIR)/vfpu_worker.c \
                $(SRCDIR)/flac_meta.c $(SRCDIR)/wav.c \
                $(SRCDIR)/cover.c $(SRCDIR)/jpeg.c

# vfile.c, over a PSP and a file made up by the test.
VFILE_SRCS := test_vfile.c host_mem.c $(SRCDIR)/vfile.c $(SRCDIR)/meta_cache.c \
              $(SRCDIR)/flac_meta.c $(SRCDIR)/flac_decoder.c $(SRCDIR)/drflac_impl.c \
              $(SRCDIR)/hrir.c $(SRCDIR)/vfpu_worker.c $(SRCDIR)/wav.c \
              $(SRCDIR)/cover.c $(SRCDIR)/jpeg.c

CFLAGS  := -std=gnu11 -O1 -g -Wall -Wextra -Werror -I$(SRCDIR) -Ipsp \
           -isystem ../third_party/dr_flac \
           -fsanitize=address,undefined -fno-sanitize-recover=all

HEADERS := $(wildcard *.h) $(wildcard psp/*.h) $(wildcard $(SRCDIR)/*.h)

.PHONY: all run clean

all: run

run: $(BUILD)/run_tests $(BUILD)/run_vfile_tests $(BUILD)/run_decoder_tests
	$(BUILD)/run_tests
	$(BUILD)/run_vfile_tests
	$(BUILD)/run_decoder_tests $(BUILD)

$(BUILD)/run_tests: $(UNIT_SRCS) $(HEADERS)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(UNIT_SRCS) -lm -o $@

# kernel_util.h takes addresses for 32-bit numbers, as they are on the PSP.
$(BUILD)/run_vfile_tests: $(VFILE_SRCS) $(HEADERS)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -Wno-pointer-to-int-cast $(VFILE_SRCS) -lm -o $@

$(BUILD)/run_decoder_tests: $(DECODER_SRCS) $(HEADERS)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(DECODER_SRCS) -lm -o $@

clean:
	rm -rf $(BUILD)
