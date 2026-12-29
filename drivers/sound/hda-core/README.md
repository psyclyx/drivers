# halos-hda-core

The register-level logic the Intel HD Audio hosts share: `halos-hda` (the
HD Audio controller and codec driver) and `halos-sof` (the Sound Open
Firmware host, which drives the same controller in BAR 0 to load its DSP
firmware). Linux shares this as `include/sound/hda_register.h` and the
`hdac_ext` code in `sound/hda/core/ext/`; SOF keeps `SOF_HDA_*` copies of
the layouts in `sound/soc/sof/intel/hda.h`. A *family* crate: `no_std`, no
`unsafe`, no allocation, depends on `hw` and `hda-spec` only, and only
those two drivers (and their models) depend on it.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `regs` | `Gcap`, `Gctl`, `Intctl`/`Intsts` and `INT_CTRL_EN`/`INT_GLOBAL_EN`; the stream descriptor block: `SD_BASE`, `SD_STRIDE`, `sd_base`, `SdCtl`, `SdSts`, `SD_INT_MASK`/`SD_INT_COMPLETE`, and `sd::SD`, a `hw::regs!` map of one block (`CTL`, `CTL_B`, `CTL_3B`, `STS`, `LPIB`, `CBL`, `LVI`, `FIFOW`, `FIFOSIZE`, `FORMAT` typed `hda_spec::StreamFormat`, `FIFOL`, `BDLPL`, `BDLPU`); `CapHdr` and the capability ids; the processing pipe (`Ppctl`, `pp`), SPIB (`spb`, `spb::spib(n)`), DMA resume (`drsm`) and multi-link (`ml`, `MlLctl`) registers; the Intel vendor-specific offsets (`vs`), `Em2`, `D0i3c` | `hda_register.h` (`AZX_REG_*`, `SD_*`, `AZX_*_CAP_ID`, `AZX_REG_VS_*`), `hda.h` (`SOF_HDA_*`) |
| `caps` | `Caps` and `Caps::walk`: the `LLCH` linked list, at most `MAX_CAPS + 2` headers, stopping at an all-ones header | `hda_dsp_ctrl_get_caps()`, `snd_hdac_bus_parse_capabilities()` |
| `stream` | the stream descriptor steps both hosts take with the same register traffic: `set_bdl`, `clear_bdl`, `clear_status`, `cleanup` | `snd_hdac_stream_setup()`/`_cleanup()`, `azx_int_clear()`; `hda_dsp_stream_hw_params()`, `hda_dsp_ctrl_init_chip()`, `hda_data_stream_cleanup()` |

Each driver keeps its own BAR 0 `hw::regs!` map, under its own Linux names
(`GCAP`, `SD_CTL` in `halos-hda`; `SOF_HDA_GCAP` in `halos-sof`), typed with
these layouts, so a trace of either reads as its Linux source. The drivers
re-export the items they use from their `regs` modules, so their public
paths (`hda::regs::SdCtl`, `sof::regs::Ppctl`, `sof::Caps`) are unchanged.

### Not here, and why

* **Stream reset, run, stop and `hw_params`; the link reset; interrupt
  enable/disable loops.** Linux implements each twice
  (`snd_hdac_stream_reset()` / `hda_dsp_stream_reset()`,
  `snd_hdac_bus_enter_link_reset()` / `hda_dsp_ctrl_link_reset()`,
  `azx_int_disable()` / `hda_dsp_ctrl_stop_chip()`), and the two differ in
  what reaches the bus: `halos-hda` updates `SD_CTL`/`GCTL` a byte at a time
  (a dword only with `AZX_DCAPS_SDNCTL_DWORD`) and always rewrites;
  `halos-sof` updates the dword and skips an unchanged write; the waits
  look at different widths and conditions, SOF sleeps between the two
  `SRST` waits, and a timeout is logged and ignored in one and fails the
  boot in the other. One shared sequence would change at least one
  driver's register trace, which this pass forbids, and a sequence
  parameterised over all of it would read worse than either original.
* **SPIB and DPIB position handling.** Only `halos-sof` programs SPIB
  (`hda_dsp_stream_spib_config()`), over `spb::spib(n)`; nobody reads
  DPIB yet. The register layouts are here for the first second user.
* **`INT_ALL_STREAM`, `MAX_STREAMS`, `STATESTS`/`WAKESTS` masks.** The
  drivers' Linux constants differ (`AZX_INT_ALL_STREAM` is 30 bits,
  `SOF_HDA_INT_ALL_STREAM` 8), so each keeps its own.
* **Codecs (CORB/RIRB, verbs).** Only `halos-hda` has them.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `regs` | T1 | bit positions and offsets against `hda_register.h` and `hda.h`; `sd::SD` lookups name the status byte inside `CTL` |
| `caps` | T3 | Kani `caps_walk_is_bounded` (whatever every register read returns, the walk ends within 12 header reads, the unwinding bound checked, and never records offset 0), `caps_record_one_slot`; proptest `walk_is_bounded` over random header chains; the Skylake-shaped list, an all-ones header and a cycle; exercised by every `halos-sof` probe against its model |
| `stream` | T2 | unit test that each step touches only its descriptor; every `halos-hda` stream test and every `halos-sof` boot runs them, with `probe::audit::{fences, sync}` clean and the drivers' traces unchanged |
| `regs::sd_base`, `spb::spib` | T3 | Kani `stream_offsets_disjoint` |
| everything | T0 | `forbid(unsafe_code)`, clippy clean, `wasm32-unknown-unknown` and `x86_64-unknown-none` builds in `scripts/check.sh` |

Counts: 6 unit tests (1 proptest), 3 Kani harnesses
(`scripts/kani.sh -p hda-core`).

## Known gaps

* No model of its own: `halos-hda-model` and `halos-sof-model` emulate the
  controller and decode with these layouts through their drivers' `regs`.
* The multi-link (`ml`) and GTS registers are layouts only; no driver
  powers links or reads the wall-clock capture yet.
