# Verilator RTL-vs-model regression.  make && ./obj_dir/Vsampler_engine [scenario]
VERILATOR ?= verilator
RTL = ../rtl/sampler_engine.v ../rtl/pv_unit.v ../rtl/reverb_unit.v
all: obj_dir/Vsampler_engine

obj_dir/Vsampler_engine: $(RTL) tb_engine.cpp ../model/sampler_model.cpp ../model/sampler_model.h ../model/pv_model.cpp ../model/pv_model.h ../include/sampler_regs.h ../model/reverb_model.cpp ../fw/reverb_ctl.c
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --top-module sampler_engine \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM \
	  -GHANN_HEX='"../rtl/hann.hex"' -GEXP2_HEX='"../rtl/exp2.hex"' \
	  -GPV_SIN_HEX='"../rtl/pv_sin.hex"' -GPV_ATAN_HEX='"../rtl/pv_atan.hex"' -GPV_WIN_HEX='"../rtl/pv_win.hex"' \
	  -GRV_T0_HEX='"../rtl/rv_t0.hex"' -GRV_T1_HEX='"../rtl/rv_t1.hex"' \
	  -CFLAGS "-std=c++20 -O2 -I../fw" $(RTL) tb_engine.cpp ../model/sampler_model.cpp ../model/pv_model.cpp \
	  ../model/reverb_model.cpp ../fw/reverb_ctl.c

run: all
	./obj_dir/Vsampler_engine

clean:
	rm -rf obj_dir
.PHONY: all run clean

# phase-vocoder unit vs model, job by job:  make pv && ./obj_pv/Vpv_unit [file.wav]
PV_RTL = ../rtl/pv_unit.v
obj_pv/Vpv_unit: $(PV_RTL) tb_pv.cpp ../model/pv_model.cpp ../model/pv_model.h ../include/sampler_regs.h
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_pv \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM \
	  -GSIN_HEX='"../rtl/pv_sin.hex"' -GATAN_HEX='"../rtl/pv_atan.hex"' -GWIN_HEX='"../rtl/pv_win.hex"' \
	  --public-flat-rw -CFLAGS "-std=c++20 -O2" $(PV_RTL) tb_pv.cpp ../model/pv_model.cpp
pv: obj_pv/Vpv_unit
pvrun: pv
	./obj_pv/Vpv_unit
.PHONY: pv pvrun

# plate reverb unit vs model, sample by sample:  make reverb && ./obj_rv/Vreverb_unit [seconds]
RV_RTL = ../rtl/reverb_unit.v
obj_rv/Vreverb_unit: $(RV_RTL) tb_reverb.cpp ../model/reverb_model.cpp ../model/reverb_model.h ../fw/reverb_ctl.c ../fw/reverb_ctl.h
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_rv \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM \
	  -GT0_HEX='"../rtl/rv_t0.hex"' -GT1_HEX='"../rtl/rv_t1.hex"' \
	  --public-flat-rw -CFLAGS "-std=c++20 -O2 -I../fw" $(RV_RTL) tb_reverb.cpp ../model/reverb_model.cpp ../fw/reverb_ctl.c
reverb: obj_rv/Vreverb_unit
reverbrun: reverb
	./obj_rv/Vreverb_unit
.PHONY: reverb reverbrun

# synth oscillator unit vs the synth model's float read:  make synthosc && ./obj_so/Vsynth_osc [scenario]
SO_RTL = ../rtl/synth_osc.v
obj_so/Vsynth_osc: $(SO_RTL) tb_synth_osc.cpp ../model/synth_osc.h ../model/synth_warp.h ../model/wt_tables.cpp ../model/wt_tables.h
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_so \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-BLKSEQ \
	  -GSINC_HEX='"../rtl/sy_sinc.hex"' -GFN_HEX='"../rtl/sy_fn.hex"' \
	  -CFLAGS "-std=c++20 -O2" $(SO_RTL) tb_synth_osc.cpp ../model/wt_tables.cpp
synthosc: obj_so/Vsynth_osc
synthoscrun: synthosc
	./obj_so/Vsynth_osc
.PHONY: synthosc synthoscrun

# synth filter engine vs a float interpreter of its microcode:  make synthfilt && ./obj_sf/Vsynth_filt
SF_RTL = ../rtl/synth_filt.v
obj_sf/Vsynth_filt: $(SF_RTL) tb_synth_filt.cpp ../model/synth_ucode.h ../rtl/sy_ucode.hex ../rtl/sy_ffn.hex
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_sf \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-BLKSEQ \
	  -GUCODE_HEX='"../rtl/sy_ucode.hex"' -GFFN_HEX='"../rtl/sy_ffn.hex"' \
	  -CFLAGS "-std=c++20 -O2" $(SF_RTL) tb_synth_filt.cpp
synthfilt: obj_sf/Vsynth_filt
synthfiltrun: synthfilt
	./obj_sf/Vsynth_filt
.PHONY: synthfilt synthfiltrun

# synth top end to end (oscillators -> filter engine -> mixer -> decimator):  make synthtop && ./obj_st/Vsynth_top
ST_RTL = ../rtl/synth_top.v ../rtl/synth_osc.v ../rtl/synth_filt.v
obj_st/Vsynth_top: $(ST_RTL) tb_synth_top.cpp ../model/synth_ucode.h ../model/wt_tables.cpp ../model/synth_analysis.h
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_st --top-module synth_top \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-BLKSEQ \
	  -GSINC_HEX='"../rtl/sy_sinc.hex"' -GFN_HEX='"../rtl/sy_fn.hex"' -GUCODE_HEX='"../rtl/sy_ucode.hex"' \
	  -GFFN_HEX='"../rtl/sy_ffn.hex"' -GHB_HEX='"../rtl/sy_hb.hex"' \
	  -CFLAGS "-std=c++20 -O2" $(ST_RTL) tb_synth_top.cpp ../model/wt_tables.cpp
synthtop: obj_st/Vsynth_top
# the same with 2 voices (synth_top NV = 2):  make synthtop2 && ./obj_st2/Vsynth_top
obj_st2/Vsynth_top: $(ST_RTL) tb_synth_top.cpp ../model/synth_ucode.h ../model/wt_tables.cpp ../model/synth_analysis.h
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_st2 --top-module synth_top \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-BLKSEQ -GNV=2 \
	  -GSINC_HEX='"../rtl/sy_sinc.hex"' -GFN_HEX='"../rtl/sy_fn.hex"' -GUCODE_HEX='"../rtl/sy_ucode.hex"' \
	  -GFFN_HEX='"../rtl/sy_ffn.hex"' -GHB_HEX='"../rtl/sy_hb.hex"' \
	  -CFLAGS "-std=c++20 -O2" $(ST_RTL) tb_synth_top.cpp ../model/wt_tables.cpp
synthtop2: obj_st2/Vsynth_top
.PHONY: synthtop synthtop2

# the synth firmware (fw/synth_ctl.c ...) driving rtl/synth_top.v:  make synthfw && ./obj_sfw/Vsynth_top
# (+ the ESP's generators, esp/gen: the harness stands in for the ESP's side of the generator LFOs)
SFW_C = synth_ctl.c synth_filt_ctl.c synth_wt.c scales.c synth_preset.c jsonp.c
SFW_GEN = gen.c genlink.c
obj_sfwlib/libsfw.a: $(addprefix ../fw/,$(SFW_C)) $(addprefix ../esp/gen/,$(SFW_GEN)) ../esp/gen/gen.h ../esp/gen/genlink.h ../fw/synth_preset.h ../fw/jsonp.h ../fw/synth_ctl.h ../fw/synth_wt.h ../fw/scales.h ../fw/synth_ucode.h ../fw/dmath.h ../include/synth_params.h
	mkdir -p obj_sfwlib && cd obj_sfwlib && gcc -O2 -std=gnu11 -Wall -Wextra $(SFW_CFLAGS) -c $(addprefix ../../fw/,$(SFW_C)) $(addprefix ../../esp/gen/,$(SFW_GEN)) && ar rcs libsfw.a $(SFW_C:.c=.o) $(SFW_GEN:.c=.o)
obj_sfw/Vsynth_top: $(ST_RTL) tb_synth_fw.cpp obj_sfwlib/libsfw.a ../model/wt_tables.cpp ../model/wav.h
	rm -f $@   # verilator's own check doesn't see the library: link again
	$(VERILATOR) --cc --exe --build -O3 -j 8 --x-assign 0 --x-initial 0 --Mdir obj_sfw --top-module synth_top \
	  -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-BLKSEQ \
	  -GSINC_HEX='"../rtl/sy_sinc.hex"' -GFN_HEX='"../rtl/sy_fn.hex"' -GUCODE_HEX='"../rtl/sy_ucode.hex"' \
	  -GFFN_HEX='"../rtl/sy_ffn.hex"' -GHB_HEX='"../rtl/sy_hb.hex"' \
	  -CFLAGS "-std=c++20 -O2" -LDFLAGS "$(CURDIR)/obj_sfwlib/libsfw.a" $(ST_RTL) tb_synth_fw.cpp ../model/wt_tables.cpp
synthfw: obj_sfw/Vsynth_top
.PHONY: synthfw

