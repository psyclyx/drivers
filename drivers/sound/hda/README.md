# halos-hda

A pure, verified, `no_std` driver for Intel High Definition Audio controllers
and the codecs behind them. It is the hardware knowledge of Linux
`sound/hda/` (the core controller and stream helpers, the Intel PCI driver,
the codec core, the auto-parser and the generic codec driver) expressed as
state machines over plain data, with every effect on the world behind a trait
the caller implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the HDA model under `wasmtime`
(`drivers/sound/hda/model/examples/hda_wasm_demo.rs`) and QEMU's
`-device intel-hda` + `hda-duplex` on bare-metal aarch64 (`harness/boot-qemu`,
scenario `hda_playback`).

## Scope

| Implemented | Where |
|-------------|-------|
| Register map with Linux names, declared with `hw::regs!` (`regs::HDA` for BAR0 with the stream blocks as arrays, `regs::sd::SD` for one block), which the model and `probe` decode with: `GCAP VMIN VMAJ OUTPAY INPAY GCTL WAKEEN STATESTS GSTS GCAP2 LLCH OUTSTRMPAY INSTRMPAY INTCTL INTSTS WALLCLK OLD_SSYNC SSYNC CORB* RIRB* RINTCNT IC IR IRS DPLBASE DPUBASE`, the stream descriptor block (`SD_CTL/CTL_3B/STS/LPIB/CBL/LVI/FIFOW/FIFOSIZE/FORMAT/FIFOL/BDLPL/BDLPU`) at `0x80 + 0x20·n` as a `Window`, the Skylake capability list (`SPB`, `ML`, `GTS`, `PP`, `DRSM` offsets, `MlLctl`) and the `VS_*` registers as constants. The layouts `halos-sof` programs too (`Gcap`, `Gctl`, `Intctl`, `SdCtl`, `SdSts`, the `sd::SD` block, `CapHdr` and the capability registers, `vs`) are `hda-core`'s, re-exported here; the `HDA` map and the CORB/RIRB/immediate-command/position-buffer registers are this crate's | `regs.rs` |
| CORB verbs (12/8 and 4/16 forms, every `AC_VERB_*`, `AC_PAR_*`), RIRB responses with codec address and the unsolicited tag/subtag layout, BDL entries and the stream format word with Linux's `rate_bits[]` (both `hda-spec`'s, re-exported), every codec parameter decoder (`NODE_COUNT`, `FUNCTION_TYPE`, `AUDIO_FG_CAP`, `AUDIO_WIDGET_CAP` + widget types, `PCM`, `STREAM`, `PIN_CAP`, `AMP_IN/OUT_CAP`, `CONNLIST_LEN`, `POWER_STATE`, `PROC_CAP`, `GPIO_CAP`, `VOL_KNB_CAP`), pin default configurations (device, location, connectivity, color, association/sequence, `snd_hda_get_input_pin_attr`), control payloads (amp gain/mute set and get, pin widget control with `snd_hda_correct_pin_ctl` and `snd_hda_get_default_vref`, EAPD/BTL, power state, converter stream/channel, pin sense, unsolicited enable, connection list entry forms) | `wire/` |
| The CORB producer (`snd_hdac_bus_send_cmd_corb`: `CORBWP`/`CORBRP` full check, 4-byte entry, fence, 16-bit `CORBWP` store), the RIRB consumer with per-codec response matching and spurious detection (`snd_hdac_bus_update_rirb`), the 64-entry unsolicited queue, the immediate command interface | `cmd.rs` |
| Control path: `Controller::new` (`GCAP`, stream counts with Linux's per-chip fallbacks, 64-bit, `SEPARATE_STREAM_TAG` forcing), `snd_hdac_bus_reset_link` with its 100 ms `CRST` waits, PLL settle and codec init delays, `snd_hdac_bus_init_cmd_io` (sizes, the `CORBRP` reset dance or `CORBRP_SELF_CLEAR`, `RIRBWP` reset, `RINTCNT = 1`, DMA + IRQ enables, `GCTL.UNSOL`), `azx_int_clear/enable/disable`, `DPLBASE` programming and enable, the CTX `RINTCNT = 0xc0`, `snd_hdac_bus_stop_chip`, `azx_probe_codecs` (`detect_codecs`) with the chip reset on a dead slot, verbs as sync primitives (`submit_verb`: `azx_send_cmd`/`azx_single_send_cmd`; `poll_verb`: one look at the RIRB or `IRS`; `escalate`: the next rung of `azx_rirb_get_response`'s ladder as an `Escalation` value with the response counter reset; `recover`: its I/O) under the `async` `exec_verb` (`snd_hdac_bus_exec_verb_unlocked` + `codec_exec_verb`: CORB-full drain, 1 s response bound, fast/slow polling, polling mode, the one bus reset, single-command mode, climbed automatically or one step at a time per `Config::verb_recovery`), `IrqHandle::take_irq` / `Controller::on_irq` / `Stream::on_irq` (the halves of `azx_interrupt`), `azx_pcm_prepare`/`azx_pcm_trigger` with `snd_hdac_stream_sync_trigger`/`snd_hdac_stream_sync` over `SSYNC`/`OLD_SSYNC`, `__azx_shutdown_chip` | `ctrl.rs` |
| Streams: `snd_hdac_stream_setup_bdle` (IOC per period, `bdl_pos_adj` scaled to the rate, the 4 KiB rule), `snd_hdac_stream_reset` (SRST dance, `dma_stop_delay`, position buffer zeroing), `snd_hdac_stream_setup` (tag, `TP`, `CBL`, `FMT`, `LVI`, `BDLPL/U`, interrupt enables, `FIFOSIZE` poll, `period_wallclk`, the LPIB negative threshold), start/stop/cleanup, `ack_irq`/`on_irq`, positions by `LPIB`, position buffer, `azx_via_get_position`, `azx_get_pos_fifo`, `azx_get_delay_from_lpib` with its self-disabling, the hardware half of `azx_position_ok` | `stream.rs` |
| Codec: `snd_hdac_device_init` enumeration (root ids, function groups, `snd_hdac_refresh_widgets`, per-widget caps, pin caps/configs, `AMP_OVRD`/`FORMAT_OVRD` inheritance, `snd_hdac_get_connections` with ranges and the null rule), `snd_hda_get_conn_index` recursive, `is_jack_detectable`, the vendor name table | `codec/mod.rs` |
| `snd_hda_parse_pin_defcfg`: line-out/speaker/HP sorting by association and sequence, the Fixed-connectivity line-out → speaker rule, pin-cap validity, the HP → line-out and speaker/HP → primary fix-ups, `reorder_outputs`, input sorting by kind and boost, digital I/O, mono out; `snd_hda_gen_parse_auto_config`'s HP-as-primary swap | `codec/parser.rs` |
| Paths: `struct nid_path`, `__parse_nid_path`/`snd_hda_parse_nid_path`/`snd_hda_add_new_path` (anchor semantics, "any unused DAC"), `is_reachable_path`, `look_for_dac`, `get_dac_if_single`, `map_singles`, `try_assign_dacs` (shared primary DAC, DAC stealing, mixer avoidance then mixer), `fill_adc_nids` + `parse_capture_source` | `codec/path.rs` |
| Init: `snd_hda_activate_path` (connection selects, `init_amp`/`activate_amp_in/out` with `get_amp_val_to_activate`, the "still used by another path" rule), `path_power_update`, `hda_set_power_state` with the EPSS de-pop delay and `snd_hdac_sync_power_state`, `snd_hda_codec_setup_stream` / `really_cleanup_stream`, `set_pin_eapd`, `snd_hda_jack_pin_sense`, `check_auto_mute_availability`, `snd_hda_gen_update_outputs`/`do_automute` as a pure decision plus its pin writes | `codec/init.rs` |
| Fixup table shape (`struct hda_fixup`, `hda_pintbl`, `hda_quirk`, `snd_hda_pick_fixup`, `__snd_hda_apply_fixup`; Linux's `.chain_id` chains are slices, `FixupChain`) with four `alc269_fixups[]` entries and their quirk rows as illustration | `codec/fixup.rs` |
| `azx_ids[]` (153 exact rows + the 6 class-matched vendor fallbacks) as `DriverType` + `DriverCaps` (`hw::flags!` with the `AZX_DCAPS_*` bit numbers and the `AZX_DCAPS_INTEL_*`/`PRESET_*` compositions), `driver_denylist`, `position_fix_list`, `probe_mask_list`, `check_position_fix`/`assign_position_fix`, `default_bdl_pos_adj`, `azx_max_codecs`, the stream-count fallbacks | `quirks.rs` |

### Linux files covered

* `sound/hda/core/controller.c`: `snd_hdac_bus_init_cmd_io`, `azx_clear_corbrp`, `snd_hdac_bus_stop_cmd_io`, `hdac_wait_for_cmd_dmas`, `snd_hdac_bus_send_cmd_corb`, `snd_hdac_bus_send_cmd_pio`, `snd_hdac_bus_update_rirb`, `snd_hdac_bus_get_response_rirb`, `snd_hdac_bus_reset_response_counter`, `snd_hdac_bus_enter/exit_link_reset`, `snd_hdac_bus_reset_link`, `azx_int_enable/disable/clear`, `snd_hdac_bus_init_chip`, `snd_hdac_bus_stop_chip`, `snd_hdac_bus_handle_stream_irq`; `snd_hdac_bus_parse_capabilities` only as register constants.
* `sound/hda/core/stream.c`: `snd_hdac_stream_init`, `start`, `clear`, `stop`, `reset`, `setup`, `cleanup`, `setup_bdle`, `snd_hdac_stream_setup_periods`, `set_params`, `sync_trigger`, `sync`.
* `sound/hda/core/device.c`: `snd_hdac_make_cmd`, `snd_hdac_get_sub_nodes`, `setup_fg_nodes`, `snd_hdac_refresh_widgets`, `snd_hdac_get_connections`, `rate_bits[]`, `snd_hdac_stream_format`, `snd_hdac_spdif_stream_format`, `snd_hdac_is_supported_format`, `snd_hdac_check_power_state`, `snd_hdac_sync_power_state`, `hda_vendor_ids[]`.
* `sound/hda/core/bus.c`: `snd_hdac_bus_exec_verb_unlocked`.
* `sound/hda/common/controller.c`: `azx_pcm_prepare`, `azx_pcm_trigger`, `azx_get_position`, `azx_rirb_get_response`, `azx_single_send_cmd`/`wait_for_response`, `azx_init_chip`, `azx_interrupt`, `probe_codec`, `snd_hda_bus_reset`, `azx_bus_init`, `azx_probe_codecs`, `azx_stream_direction`.
* `sound/hda/controllers/intel.c`: `azx_ids[]`, `driver_denylist[]`, `position_fix_list[]`, `probe_mask_list[]`, `check_position_fix`, `assign_position_fix`, `default_bdl_pos_adj`, `azx_max_codecs[]`, `azx_first_init` (stream counts, 64-bit, separate tags, polling/dword flags), `azx_get_delay_from_lpib`, `azx_position_ok`, `azx_via_get_position`, `azx_get_pos_fifo`, `hda_init_streams`, `__azx_shutdown_chip`; `AZX_DCAPS_*` from `common/hda_controller.h`.
* `sound/hda/common/codec.c`: `snd_hda_codec_setup_stream`, `really_cleanup_stream`, `codec_exec_verb`, `snd_hda_codec_set_power_to_all`, `hda_set_power_state`, `snd_hda_correct_pin_ctl`, `_snd_hda_set_pin_ctl`, `snd_hda_get_default_vref`.
* `sound/hda/common/auto_parser.c`: `snd_hda_parse_pin_defcfg` and helpers, `snd_hda_get_input_pin_attr`, `__snd_hda_apply_fixup`, `snd_hda_pick_fixup`.
* `sound/hda/common/jack.c`: `is_jack_detectable`, `snd_hda_jack_pin_sense`.
* `sound/hda/codecs/generic.c`: the path functions listed above, `look_for_dac`, `get_dac_if_single`, `map_singles`, `try_assign_dacs`, `fill_all_dac_nids`, `fill_adc_nids`, `parse_capture_source`, `has_amp_in/out`, `get_amp_val_to_activate`, `init_amp`, `activate_amp*`, `path_power_update`, `snd_hda_activate_path`, `set_pin_eapd`, `set_output_and_unmute`, `init_multi_out`/`init_extra_out`, `check_auto_mute_availability`, `do_automute`, `snd_hda_gen_update_outputs`, the "use HP as primary out" swap.
* `include/sound/hda_register.h`, `hda_verbs.h`, `hdaudio.h` for every name and bit.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, the concurrency contract, waiting, lifecycle, kernel wiring
src/regs.rs       register map (`hw::regs!`: HDA), this controller's `bitfield!` types; re-exports the shared layouts from `hda-core`
src/wire/         verb.rs response.rs params.rs pincfg.rs ctl.rs: pure codecs, usable alone (BDL entry and format word from `hda-spec`)
src/cmd.rs        CommandIo: CORB producer, RIRB consumer, unsolicited queue, immediate interface (sync)
src/ctrl.rs       Controller<M, D>, Config, Timeouts, Retries, VerbRecovery, Escalation, Submit, IrqHandle, Irq, State
src/stream.rs     Stream, StreamLayout, PeriodGeometry, build_bdl, position methods (sync data path + async reset/setup)
src/codec/        mod.rs Codec<N>/Widget; parser.rs AutoPinConfig; path.rs NidPath/Paths/OutputPaths/InputPaths;
                  init.rs the verbs that bring a configuration up; fixup.rs the vendor fixup table shape
src/quirks.rs     DriverCaps (hw::flags!), DriverType, Board, AZX_IDS, denylist, position-fix policy
src/error.rs      hw::errors!: Wait, Invalid, Unsupported, Fault (+ BadCodec)
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against halos-hda-model through halos-sim; tests/fixtures the QEMU codec dump
benches/          criterion data-path benchmark against hw::NopHal + ArrayMmio + HostDma
```

Ownership follows the hardware's units of exclusive access:

* `Controller<M, D>` owns the register handle, the one ring page holding
  CORB and RIRB (`CommandIo`), the position buffer, the codec mask and the
  command-mode state. One task drives it; every verb goes through it
  (`exec_verb`, or `submit_verb`/`poll_verb`/`escalate` for an embedder
  that holds no future across its own events).
* `IrqHandle<M>` (`Clone`, a register handle) is the interrupt context:
  `take_irq` reads and acknowledges the causes and returns a plain `Irq`;
  it takes no `hal`, so it cannot log or wait. The controller's owner
  applies it with `on_irq` (consumes the RIRB), each stream's owner with
  `Stream::on_irq` (acknowledges its `SD_STS`).
* `Stream<M, D>` owns one descriptor's BDL memory and a `Window` over its
  0x20-byte register block. It never touches a shared register; the
  controller's `prepare_stream`, `start_streams` and `stop_streams` do the
  `INTCTL`/`SSYNC`/`WALLCLK`/`DPLBASE` work around it, so streams can live
  under different locks or on different CPUs.
* `Codec<N>` (widgets inline, `N` the caller's choice; QEMU's codecs have 4,
  Realtek's up to ~40) and `Paths<P>` are plain data: built by
  `Codec::identify` and the pure parsers, consumed by `codec::init`.
* Audio buffers belong to the caller as `hw::Segment`s; the driver only
  writes their addresses into BDL entries and never reads samples.
* The driver issues every `Fence`: `DmaWrite` before each `CORBWP` store,
  before `CORBLBASE` (the zeroed ring page), on entering `Stream::reset`
  and after it zeroes the position entry, before `SD_CTL`/`SD_BDLPL` in
  setup and before `RUN` in `start_streams`; `DmaRead` after each `RIRBWP`
  read. The caller only implements `Barrier::fence`; `probe::audit`
  checks it (below).

The CORB is not a `hw::DescRing` on purpose: `CORBWP` is a 16-bit
register that names the *last written* entry (not the next free slot) and
shares its dword with `CORBRP`, whose reset bit a 32-bit doorbell store would
clobber. `CommandIo` keeps one `u16` (Linux's `corb.wp`) and publishes it
with a 16-bit store; the full check reads `CORBRP` as Linux does.

`Controller::new` reads `GCAP`, `VMIN`, `VMAJ` and writes nothing. Linux's
probe-time PCI configuration writes (`TCSEL`, the ATI/NVIDIA/SCH snoop
bits) are `Controller::init_pci` over the caller's `hw::PciConfig`;
the Skylake `CGCTL` toggle is not done.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/` verbs, responses | T3 | Kani: `verb_roundtrip` ((every in-range field encodes and decodes, the 12/8 vs 4/16 form is what a codec sees, the payload/verb overlap Linux would corrupt is rejected)), `response_roundtrip`; proptests; unit tests against the Linux `probe_codec`/`snd_hdac_make_cmd` encodings |
| `wire::{BdlEntry, StreamFormat}` | T3 | `hda-spec`'s (`spec/hda`): Kani `bdl_entry_roundtrip`, `bdl_entry_bytes_layout`, `stream_format_roundtrip`; proptest `format_matches_linux` against a shadow of `rate_bits[]` |
| Shared register layouts, stream steps | T3 | `hda-core`'s (`drivers/sound/hda-core`): bit positions against `hda_register.h`; Kani `stream_offsets_disjoint`; `set_bdl`/`clear_bdl`/`clear_status`/`cleanup` exercised by every stream test here |
| `wire::ctl` payloads, `PinCtl::corrected` | T3 | Kani `control_payloads` (amp set/get, converter, unsolicited round-trips; a corrected pin control never grants a capability the pin lacks); proptests |
| `wire::PinConfig`, `NodeCount`, `ConnListForm` | T3 | Kani `pincfg_nodecount_connlist` |
| `regs::sd_base`, `StreamLayout` tags, `PositionPolicy::assign` | T3 | Kani `stream_layout_and_position_policy` (tags 1..=15 per direction, `uses_posbuf` iff not LPIB-only, Combo/Auto leave capture undecided) |
| `bdl_pos_adj_bytes`, `build_bdl` | T3 | Kani `pos_adj_bounds`, `bdl_build_{two,three,four}_periods`; proptest `bdl_matches_setup_bdle_model` against a byte-level model of `setup_bdle` over random segment splits, periods, adjustments and the 4 KiB rule |
| `CommandIo` | T1 | proptest `command_io_matches_fifo_model` (per-codec outstanding FIFOs, wrapping CORB/RIRB pointers, unsolicited routing, the full condition); unit tests that the `CORBWP` store is 16 bits and leaves `CORBRP` alone |
| `Controller` bring-up and verbs | T2 | Scenario tests against the model: attach writes nothing; `Config::for_pci(PciKey::read_from(cfg))` fills the subsystem and honours `driver_denylist`; `init_pci` writes `TCSEL` and the ATI/NVIDIA/SCH snoop bytes as `azx_init_pci` does; `init_chip`'s register order and widths match `snd_hdac_bus_init_cmd_io`; link reset timing; codec probe drops a silent slot and resets the chip; 300 verbs wrap both rings; immediate-command mode; interrupt summary and unsolicited responses; stop/shutdown/re-init; Skylake config (`SSYNC`, separate tags, `Posbuf`) |
| Codec enumeration and parsers | T2 | Enumeration of the reference codec (inherited amp caps, `GET_SUBSYSTEM_ID` re-read, connections) and of the QEMU twin; the pin parser on Realtek-shaped pin tables (association/sequence sorting, reorder, HP/line-out fix-ups, speaker rule, pin-cap validity); path search with shared DACs, selectors and anchors; init verbs observed on the model (pin controls, amp values, EAPD, D0); jack sense and auto-mute decisions; the QEMU `hda-duplex` parameter dump recorded from the real run (`tests/fixtures/qemu_hda_duplex.txt`) answered identically by the model and parsed to the same tree |
| Streams | T2 | prepare programs the descriptor in `snd_hdac_stream_setup` order and widths; the BDL in memory (head entry from `bdl_pos_adj`); two-period playback with BCIS per IOC, `azx_position_ok` verdicts (first interrupt too early), position buffer vs LPIB agreement, playback bytes consumed in order across the BDL wrap; two-stream SSYNC start/stop; capture; LPIB-only position fix; geometry and format rejections |
| Escalation ladder | T3 | Kani `escalation_ladder_terminates` (from any flags and policy, climbing `next_escalation` ends in `SingleCmd` or `GiveUp` within three timeouts, a bus reset at most once and only when allowed, `GiveUp` only when probing or `single_cmd=0`); proptest `ladder_matches_linux` against `azx_rirb_get_response`'s branches |
| Verb primitives, `IrqHandle` | T2 | `verbs_through_the_sync_primitives` (CORB and immediate mode driven by `submit_verb`/`poll_verb` with no future; `escalate` as a value); `manual_recovery_returns_one_step_at_a_time` (`Recovery::Manual`: polling mode, then a bus reset the caller performs with `recover`, then single-command mode, each with the response counter reset); `irq_handle_acks_without_the_controller` |
| Memory ordering | T2 | `probe::audit::fences` and `probe::audit::sync` over bring-up, codec enumeration and init, and a played buffer find nothing (`bring_up_and_playback_pass_the_fence_and_sync_audits`); the audit found the missing fences in `Stream::reset` and before `RUN`, now issued |
| Fault handling | T2 | No responses → polling → single-command mode in Linux's time (and the rings stopped); fallback forbidden (`GiveUp`); the one bus reset when allowed; the polling flip logged; slow responses within the bound; `CRST` stuck → `Fault::NotReady` at the 100 ms bound; `CORBRP` reset stuck reported as `Event::Ignored`, skipped on NVIDIA; no codecs; FIFOE/DESE reported and DESE stopping the engine; position stuck; a 200-response unsolicited storm bounded by the 64-entry queue; RIRB overrun; vanished device before and after bring-up; `gone_after_every_access_is_reported_as_gone` (`probe::Faulty` with `GoneAfter { accesses: k }` for every k over attach, chip init, codec detection and enumeration, stream prepare/start, interrupts and stop: always `Error::Gone`, never `Ok`, a timeout or a panic); power-state timeout naming the node; `CTX_WORKAROUND`'s deferred RIRB read (`ctx_workaround_defers_the_rirb_read`) |
| Tables, register maps | T1 | `azx_ids` row count and spot checks (QEMU ICH6, Skylake, NVIDIA fallback, ATI snoop), denylist, position-fix list, `default_bdl_pos_adj`, `max_codecs`, `Timeouts::LINUX`/`Retries::LINUX` values; `regs::HDA` lookups name every stream-block access |
| Control futures | T0 | `control_futures_are_send`: `hw::testing::assert_send` on every main control future over `NopHal`, `hw::testing::ZeroMmio` and `HostDma` (sizes below) |
| Whole stack | T2+ | `hda_wasm_demo` under `wasmtime`; `boot-qemu` on aarch64 against QEMU 11.1.2's `intel-hda` + `hda-duplex`: bring-up, enumeration, parse, two-period 48 kHz playback with BCIS and position advance, clean stop |

`scripts/kani.sh -p halos-hda` runs the 10 harnesses (the BDL entry and format word harnesses moved to `hda-spec` with their code). Miri runs
the unit tests clean (`miri test -p halos-hda --lib`). The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown`
and `x86_64-unknown-none` builds in `scripts/check.sh`.

## Performance

`cargo bench -p halos-hda` (criterion, `NopHal`,
x86_64, release profile, one operation per iteration):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `corb_send_wp_write` | one verb: `CORBWP` read, `CORBRP` read, 4-byte entry, fence, 16-bit `CORBWP` store | 2.55 ns |
| `rirb_update_one_response` | a verb sent plus its response consumed: `RIRBWP` read, fence, 8-byte entry, per-codec match | 8.43 ns |
| `rirb_poll_empty` | `update_rirb` with nothing new: one 16-bit load and a compare | 2.29 ns |
| `position_lpib` | `Stream::position` by `LPIB`: one 32-bit load | 4.50 ns |
| `position_posbuf_lpib_delay` | position buffer load plus the `azx_get_delay_from_lpib` arithmetic | 4.91 ns |
| `bdl_build_2_periods` | `build_bdl` for two 4 KiB periods with a 4-byte `bdl_pos_adj` head entry (3 entries) | 12.6 ns |
| `ack_irq` | `SD_STS` read, RW1C write, decode | 2.53 ns |

`scripts/asm-check.sh` asserts the `halos-hw` primitives underneath compile
to single memory instructions; `benches/datapath.rs::probe_send` is the
`#[inline(never)]` entry a reader can inspect with `cargo asm`.

The numbers above predate cohesion pass 4 (not re-run); the data paths
changed only in their bounds (`B: Barrier` instead of `H: Hal`).

### Control future sizes

`size_of_val` of each main control future (`control_futures_are_send`,
x86_64, debug build), for an embedder that pins them in statics:

| Future | Bytes |
|--------|-------|
| `init_chip` | 864 |
| `detect_codecs` | 1168 |
| `exec_verb` | 1088 |
| `bus_reset` | 920 |
| `Codec::<32>::identify` | 2880 |
| `prepare_stream` | 976 |
| `start_streams` | 280 |
| `stop_streams` | 976 |

Every one is `Send` when the caller's register, buffer and `hal` types
are (`Send`/`Sync` as needed); the driver adds no `!Send` state.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci_config))?   // None: snd-hda-intel would not bind (azx_ids, driver_denylist)
ctrl = Controller::new(bar0, ring_page /* 4 KiB, 128-aligned */, Some(posbuf /* 8 B per stream */), cfg)?
ctrl.init_pci(&pci_config);                                // azx_init_pci: TCSEL, ATI/NVIDIA/SCH snoop
ctrl.init_chip(hal, true).await?;  mask = ctrl.detect_codecs(hal).await?
codec = Codec::<32>::identify(hal, &mut ctrl, cad).await?
cfg   = AutoPinConfig::parse(&codec, &[], flags); cfg.prefer_hp_primary()
out   = path::parse_output_paths(&codec, &cfg, &mut paths, mixer_nid)?
init::set_power_state(.., PowerState::D0).await?; init::init_outputs(.., &out, &mut paths).await?
s = ctrl.stream(bar0, ctrl.stream_index(Direction::Playback, 0)?, bdl_page)?
ctrl.prepare_stream(hal, &mut s, &segments, geometry, fmt, false).await?
init::setup_stream(hal, &mut ctrl, cad, out.dacs[0], s.tag(), 0, fmt, false).await?
ctrl.start_streams(hal, &mut [&mut s]).await?
irq:  i = irq_handle.take_irq()               // irq_handle = ctrl.irq_handle(); no hal: reads and acks only
      ctrl.on_irq(hal, i) /* RirbWork::After(d) on CTX: ctrl.read_rirb(hal) after d */; if let Some(st) = s.on_irq(i) { s.position_ok(ctrl.wallclk(), ctrl.posbuf(), count_lpib_delay, ctrl.bdl_pos_adj_active()) ... }
stop: ctrl.stop_streams(hal, &mut [&mut s]).await?; init::cleanup_stream(..).await?; ctrl.shutdown(hal).await?
```

* `Config::for_pci(key)` applies the `azx_ids` row and Linux's
  module-parameter defaults (`position_fix = -1`, `bdl_pos_adj = -1`,
  `single_cmd = -1`, `probe_mask = -1`, no `allow_bus_reset`:
  `VerbRecovery::LINUX`); the key's subsystem drives the subsystem-keyed
  lists, and `driver_denylist` pairs are refused. `PciKey::read_from(cfg)`
  reads the whole key from configuration space. The
  vendor-wildcard rows are class-matched in Linux; a caller binding an HD
  Audio class function gets them.
* `Controller::init_pci(&pci_config)` is `azx_init_pci`: clears `TCSEL`
  bits 0-2 unless `NO_TCSEL`, programs the ATI SB, NVIDIA or SCH/PCH snoop
  bits from the board's snoop type and `Config::snoop`. Call it before
  `init_chip`.
* `exec_verb` polls the RIRB itself (what Linux calls polling mode); the
  `polling_mode` flag only records Linux's first-timeout switch and selects
  the 10 µs vs 2 ms poll interval. A kernel with interrupts calls
  `IrqHandle::take_irq` from its handler and hands the `Irq` to
  `Controller::on_irq` (unsolicited responses) and `Stream::on_irq`
  (stream status).
* Verbs without a future: `submit_verb` (`Submit::Busy` means poll and
  retry), `poll_verb` on the embedder's schedule, and on its own timeout
  `escalate`, whose `Escalation` says what comes next (`recover` performs
  it). `Config::verb_recovery.mode = Recovery::Manual` makes `exec_verb`
  itself stop after one rung and return it in `Fault::NoResponse`.
* QEMU's `intel-hda` stops fetching CORB entries after `RINTCNT` responses
  until `RIRBSTS.RINTFL` is acknowledged; `exec_verb` acknowledges it on
  every poll (as `azx_interrupt` does before `snd_hdac_bus_update_rirb`), so
  the driver works without an interrupt handler against QEMU and the model.
* `position_ok` is the hardware half of `azx_position_ok` (wall clock and
  period boundary); the ALSA `hw_ptr` comparison that follows in Linux
  belongs to the caller's ring accounting, and `Retry` means "look again
  in a millisecond" (`azx_irq_pending_work`).
* `CTX_WORKAROUND`'s 80 µs delay before reading the RIRB in the interrupt
  handler (`azx_interrupt`'s `udelay(80)`): a sync handler cannot wait, so
  `on_irq` returns `RirbWork::After(Timeouts::ctx_rirb_settle)` on those
  controllers without touching the ring, and the caller runs the sync
  `read_rirb` once that time has passed. Every other controller gets
  `RirbWork::Read` from `on_irq` directly. Responses are never lost while
  deferred: a verb waiting in `exec_verb`/`poll_verb` reads the ring itself.

## Known gaps

* Suspend/resume and runtime PM (`azx_suspend/resume`, `azx_runtime_*`,
  `WAKEEN` programming, `snd_hdac_bus_link_power`, `codec_powered`), the
  i915 display-power binding and `snd_hdac_set_codec_wakeup`.
* The Skylake multi-link registers (`intel_init_lctl`, `ML_LCTL.SPA/CPA`),
  `bxt_reduce_dma_latency`, the SPB/DRSM/GTS capability users
  (`snd_hdac_stream_set_spib`, `snd_hdac_stream_drsm_enable`,
  `azx_get_sync_time`), `snd_hdac_bus_parse_capabilities`: constants only.
* `azx_init_pci`'s Skylake `CGCTL` miscbdcge toggle (`AZX_DRIVER_SKL`'s
  `hda_intel_init_chip`), MSI address width (`NO_MSI64`) and the
  `disable_msi` policy: the caller's, from `DriverCaps`.
* MSI handling and `disable_msi_reset_irq` (the fallback that re-requests the
  IRQ as INTx): interrupt vectors are the caller's.
* The generic parser beyond its core: the badness search over
  hardwired/multi-io/swapped configurations, multi-io, the analog loopback
  mixer paths (`check_aamix_out_path`, `new_analog_input`), independent HP,
  dynamic ADC switching, input mux controls, mic boost, jack modes, the
  headset/headphone-mic heuristics, beep, digital (S/PDIF, HDMI/DP, ELD)
  paths, `power_save_node`, the `hda_jack` table and polling. Vendor codec
  drivers and their fixup tables beyond the table structure and four
  illustrative Realtek entries.
* ALSA PCM and control layers: period/hw_ptr accounting, volume controls,
  `vmaster`, timestamps (`azx_get_time_info`), the `align_buffer_size`
  constraint (exposed as `Config::align_buffer_size()`).
* Codec regmap caching: every amp/pin write is a verb; `init_amp`'s
  "only once" is approximated by writing the deactivation value to the
  other inputs of a mixer on activation.
* Stripe control for HDMI streams (`snd_hdac_get_stream_stripe_ctl`):
  `Stream::set_stripe` exists, the SDO computation does not.
* The DMI-keyed denylists and the power-save denylist (DMI strings are the
  caller's).
* `CTX_WORKAROUND`'s 80 µs settle before reading the RIRB (`azx_interrupt`'s
  `udelay(80)`) has no synchronous form: `Controller::on_irq` returns
  `RirbWork::After(d)` and the caller schedules `read_rirb` (a verb waiting
  in `exec_verb` reads the ring on its own poll meanwhile).
