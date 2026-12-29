# halos-qcom-tpg

Qualcomm top CSI-2 test pattern generator v1.0.1 and v1.0.4.

## Scope and Linux files covered

The offsets and fields follow `cam_top_tpg101.h`. RAW precision codes
come from `cam_top_tpg_get_format` in `cam_top_tpg_core.c`. The shared
virtual channel, four slot-count encodings, default blanking, LFSR seed,
TOP mux, color mode and start and stop sequence follow
`cam_top_tpg_ver1.c`. Mainline `camss-csid.c` and `camss-csid-gen2.c`
give the payload mode names and user byte field.

The v1 start loop uses a 16-byte stride from each of three base offsets.
With the 1.0.1 register header that would overwrite the first slot's
other fields. This driver uses the individually named offsets in the
header, spaced four bytes apart within each bank. Multi-slot operation
and patterned output beyond the first data type need a hardware check.

The `v14` module is revision 1.0.4, the generators 13 to 15 of SM8850
(OnePlus 15). It follows `tpg_hw_v_1_4.c` and `tpg_hw_v_1_4_0.h`, with the
framework order of `tpg_hw.c`. The register model is another one, with
four virtual channel slots of four data types, an interrupt, a counted run
and an update at the frame boundary, but the stream description
(`Slot`) is shared, so it is a module here. There is no TOP mux: the
decoder selects the generator by PHY number.

## Layout and ownership

`wire` validates the complete plan including packet lengths and channel
fields. `regs` describes the two separate mappings. `ctrl` owns generator
programming and a single bit in the TOP mux. The source emits a continuous
stream of frame headers and RAW packets without DMA or interrupts.

## Integrating

Power and clock both blocks and supply their separate mappings. Set
`Config::new(index, lanes, vc, first)` with the hardware mux bit, active
lanes and first image slot. Supply up to three further distinct data types
in `slots`. Configure the downstream decoder for the same source, channel
and data types. Exclude other writers of the shared TOP word during
`start` and `stop`. The driver preserves unrelated bits and restores the
initial mux selection. Retry `stop` after a cancelled transition or failed
readback. A disconnected mapping requires platform recovery.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Fields | T3 | Three properties and three Kani harnesses cover packet sizing, blanking, source and lane encoding |
| Control | T2 | Six scenarios cover four-slot programming, C-PHY packetized RAW10 through a CSID decoder, fault injection, cancellation and ownership |
| Revision 1.0.4 | T3 | Eight tests against its own model: slots, counted run, update at the frame boundary, stuck update, refused programs, `Send`, clean audits and removal at every access. One Kani proof and one property |
| Integration | T2 | Three tests cover `Send`, fence and sync audits and removal over 30 accesses spanning both mappings |

On x86-64 debug with `NopHal` and `ZeroMmio` the start and stop futures
use 488 and 456 B. `qcom_tpg_wasm_demo` generates and unpacks RAW12.
The Criterion target covers four-slot preparation. No measurements.

## Known gaps

Revision 1.0.4 has run only against its model. The free colour filter
arrays (`xcfa`), the overlapped SHDR switch, the look-up table upload and
raw register lists (`tpg_hw_write_settings`) are not implemented. A zero
frame count is taken to mean an endless run, as the framework uses it.

The model derives dimensions and data types from MMIO and emits packed
samples. Random, complex and color patterns are illustrative. Frame
cadence, blanking, exact sample sequences and analog effects require
hardware validation. Only the Bayer RAW 6, 8, 10, 12, 14 and 16 modes
are exposed. Physical routing and power policy stay with the caller.
