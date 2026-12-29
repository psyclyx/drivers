# halos-sof

A pure, verified, `no_std` host side for Sound Open Firmware on Intel
audio DSPs behind HD Audio: cAVS 1.5 (Skylake, Kabylake; Apollolake,
Geminilake), 1.8 (Cannonlake, Coffeelake, Cometlake), 2.0 (Icelake,
Jasperlake), 2.5 (Tigerlake, Alderlake, Raptorlake, Elkhartlake), ACE 1.0
(Meteorlake, Arrowlake), 2.0 (Lunarlake) and 3.0 (Pantherlake,
Wildcatlake). It is the hardware and firmware knowledge of Linux
`sound/soc/sof` and `sound/soc/sof/intel`: the per-platform chip rows, DSP
core power, reset and stall, the ROM handshake, the HD Audio code-loader
stream that downloads the firmware (Skylake's code-loader DMA in the DSP
BAR), `FW_READY`, the IPC3 and IPC4 message channels (doorbells, mailbox
windows, replies, notifications), IPC4 library loading, D0i3, and crash
decode, as plain values with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`.

Topology, PCMs, DAIs, the ASoC/ALSA side, SoundWire, HD Audio codecs and
the firmware itself are out of scope: the firmware file is the caller's
bytes, parsed by `wire::image`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the DSP model under `wasmtime`
(`model/examples/sof_wasm_demo.rs`: a TGL IPC3, an MTL IPC4 and an SKL
code-loader-DMA boot, an exchange, an IPC4 library load, D0i3, a panic,
its decode and the reboot). QEMU emulates no
audio DSP: the crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| BAR 0 as SOF uses it (`GCAP`, `GCTL`, `LLCH`, `INTCTL`/`INTSTS`, the stream descriptors, `EM2`, `LTRP`, both `D0I3C` offsets) and BAR 4 (cAVS `ADSPCS`/`ADSPIC`/`ADSPIS`, the cAVS 1.5 `HIPCT/TE/I/IE/CCTL` and cAVS 1.8+ `HIPCTDR/TDA/TDD/IDR/IDA/IDD/CCTL` doorbells, ACE `HFDSSCS`, `HFPWRCTL`/`STS` (and PTL's `*2`), `HFINTIPPTR`, `HfHIPCIE`, `DSP2CXCTL`, `HFIPCX*`, the ROM status registers, the SRAM windows (Skylake's at `0x8000`), Skylake's code-loader DMA stream descriptor and `SPBFIFO` at `SOF_HDA_ADSP_LOADER_BASE`) with `hda.h`/`mtl.h`/`lnl.h`/`hda-loader-skl.c` names; the PP and SPIB capability registers and the BAR 0 layouts come from `hda-core` (below); the configuration-space `TCSEL`/`PGCTL`/`CGCTL` bits | `regs.rs` |
| The `sof_intel_dsp_desc` rows of `skl.c`, `apl.c`, `cnl.c` (CNL, JSL), `icl.c`, `tgl.c` (TGL, TGL-H, EHL, ADL-S), `mtl.c` (MTL, ARL-S), `lnl.c`, `ptl.c` (PTL, WCL) as `ChipInfo` (cores, host-managed and init masks, the IPC layout, the SRAM window layout, ROM status register and init timeout, SSPs, D0i3 offset, `PROCEN_FMT`, the boot flow, ICCMAX, the HPRO core, the IPC4 manifest offset); the `pci-*.c` tables (35 ids) → `Board` with the IPC versions and default; the class check of `hda_dsp_probe_early()` | `quirks.rs` |
| IPC3 (`header.h`, `info.h`, `pm.h`, `trace.h`, `abi.h`): `sof_ipc_cmd_hdr` and the `GLB`/`CMD` codes, `sof_ipc_reply` with `sof_ipc3_get_reply()`'s checks, `sof_ipc_fw_ready` and `sof_ipc_fw_version`, the extended window list → mailbox layout (`ipc3_get_windows()`), `PM_GATE`/`CORE_ENABLE`/`CTX_*` messages, the cAVS 1.8+ compact `PM_GATE`, the `HDA_PM_*` flags, the panic magic and codes, ABI compatibility | `wire/ipc3.rs` |
| IPC4 (`ipc4/header.h`, `ipc4.c`): the 64-bit header with its fields and builders (global, module, `LARGE_CONFIG_GET/SET`, `FW_CONFIG`, `SET_DX`, `SET_D0IX`, `LOAD_LIBRARY[_PREPARE]`, `FW_READY`), reply matching, the `ipc4_status[]` table and `sof_ipc4_check_reply_status()`'s classes, notification types and their payload sizes, `sof_ipc4_dx_state_info`, the `FW_CONFIG` tuple walk | `wire/ipc4.rs` |
| Firmware files: the IPC3 extended manifest (`XMan`: header, elements, firmware version, config and cAVS platform config with LPRO), the Reef container (modules and blocks, `sof_ipc3_validate_firmware()` + the loader's bounds), the IPC4 extended manifest `$AE1`, the CSE manifest's `$AM1` binary header at the platform offset, module entries and configurations (`sof_ipc4_fw_parse_ext_man()`, module ids with the library id); `Image::parse` = `snd_sof_load_firmware_raw()`'s payload offset; builders for tests and models | `wire/image.rs` |
| The FSR (`FSR_*` fields, the cAVS and ACE ROM state names, bring-up and wait states, modules) and the ROM error codes, printed as `hda_dsp_get_state()` prints them | `wire/fsr.rs` |
| The Xtensa oops, panic info and stack of a crashed IPC3 firmware (`hda_dsp_get_registers()`, `xtensa_exception_causes[]`) | `wire/oops.rs` |
| The code loader's BDL (`sof_intel_dsp_bdl`, `hda_dsp_stream_setup_bdl()` for a period-less contiguous buffer); Skylake's buffer size and fills (`HDA_SKL_CLDMA_MAX_BUFFER_SIZE`, `cl_skl_cldma_copy_to_buf()`) | `wire/bdl.rs` |
| Core sequences: `hda_dsp_core_power_up/down`, `reset_enter/leave`, `stall_reset`, `run`, `enable_core`, `reset_power_down`, `is_enabled`, the IPC interrupt enables; ACE `mtl_dsp_core_power_up/down`, the subsystem and DSP-0 domain power (`mtl_dsp_pre_fw_run()`, `mtl_power_down_dsp()`), `mtl_enable_interrupts()` | `dsp.rs` |
| The code loader: `CodeLoader` (BDL + image buffer + ICCMAX pair), `hda_dsp_stream_hw_params()` (decouple, stop, reset, tag, `CBL`, `PROCEN_FMT`, format, `LVI`, BDL pointer, interrupt enables, FIFO size), SPIB, start/stop, cleanup, the ICCMAX capture stream and LTR guard band, the DMI L1 workaround | `loader.rs` |
| Skylake's code-loader DMA (`hda-loader-skl.c`): the one-entry BDL (`cl_skl_cldma_setup_bdle()`), `stream_run`, `stream_clear`, `setup_controller`, `set_intr`, `setup_spb`/`cleanup_spb`, a fill handed over and its completion awaited (`cl_skl_cldma_fill_buffer()`, `cl_skl_cldma_wait_interruptible()`) | `cldma.rs` |
| The IPC channel: `submit` (`*_send_msg()`, the busy check and Linux's delayed message as `Ok(false)`, compact IPC3), `poll` (the IRQ threads of every layout: `DONE` with `*_ipc_dsp_done()`, the firmware's message with `*_ipc_host_done()`, IPC3 replies from the host box with the unreadable `CTX_SAVE`/`PM_GATE` replies synthesised, IPC4 replies with large-config payloads, notifications with their payload, panics), `MmioBytes` over the windows | `ipc.rs` |
| `Controller<M>`: `init_pci`, `probe` (capability walk, stream counts, `init_chip`, PP enable), `boot` (`pre_fw_run`, the download with three ROM attempts, `FW_READY`, `post_fw_run` incl. ICL's HPRO core and the IMR decision, IPC4 `FW_CONFIG`), Skylake's `hda_dsp_cl_boot_firmware_skl()` (the init core restarted or re-enabled, the CL DMA set up, the IPC interrupts, `INIT_DONE`, two attempts; the download a buffer at a time; `FW_ENTERED`; stop and cleanup), `boot_imr`, `load_library` (`hda_dsp_ipc4_load_library()`: the library's payload over the code-loader host stream, `LOAD_LIBRARY_PREPARE` with the DMA id and the `FIFOS` wait, or single-step on "unsupported", `LOAD_LIBRARY` with the library id, stop and cleanup; ids checked against `MAX_LIBS_COUNT`; the IMR-restored skip), `ipc` (with D0i3 exit), `set_d0i3` (with revert), `crash_report`, `rom_status`, `power_down`; `IrqHandle::take_irq`/`on_irq`; `Escalation` | `ctrl.rs` |
| `hw::errors!` vocabulary: 21 labelled waits, `Invalid`, `Unsupported`, `Fault` | `error.rs` |

### Linux files covered

* `sound/soc/sof/intel/hda.h`, `mtl.h`, `lnl.h`, `shim.h`, `hda-ipc.h`: registers, bits, timeouts, the FSR and ROM codes, `sof_intel_dsp_desc`.
* `sound/soc/sof/intel/hda-dsp.c`: core control and power, `hda_dsp_ipc_int_enable/disable`, the D0i3C update and `hda_dsp_set_D0_state()`, `hda_dsp_get_state()`, `hda_dsp_get_registers()`, `hda_dsp_dump()`.
* `sound/soc/sof/intel/hda-loader.c`: `cl_dsp_init()`, `hda_cl_trigger()`, `hda_cl_copy_fw()`, `hda_dsp_cl_boot_firmware[_iccmax]()`, `hda_dsp_boot_imr()`, `hda_ssp_set_cbp_cfp()`, `hda_dsp_ipc4_load_library()`, the cAVS config extended-manifest element.
* `sound/soc/sof/intel/hda-loader-skl.c`: all of it (`cl_skl_cldma_*`, `cl_stream_prepare_skl()`, `cl_cleanup_skl()`, `cl_dsp_init_skl()`, `cl_copy_fw_skl()`, `hda_dsp_cl_boot_firmware_skl()`).
* `sound/soc/sof/intel/hda-stream.c`: `hda_setup_bdle()`, `hda_dsp_stream_setup_bdl()`, `hda_dsp_stream_spib_config()`, `_hda_dsp_stream_get()`'s L1 workaround, `hda_dsp_stream_reset()`, `hda_dsp_stream_trigger()`, `hda_dsp_iccmax_stream_hw_params()`, `hda_dsp_stream_hw_params()`, `hda_dsp_stream_init()`'s stream layout, `hda_data_stream_prepare/cleanup()`.
* `sound/soc/sof/intel/hda-ctrl.c`: `hda_dsp_ctrl_link_reset()`, `hda_dsp_ctrl_get_caps()`, `ppcap_enable`/`int_enable`, misc and DSP clock/power gating, `hda_dsp_ctrl_init_chip()`, `hda_dsp_ctrl_stop_chip()`.
* `sound/soc/sof/intel/hda.c`: `hda_init()`, `hda_dsp_probe_early()`, `hda_dsp_probe()`'s DSP half, the interrupt handler, `hda_dsp_pre_fw_run()`, `hda_dsp_post_fw_run()`, `hda_dsp_remove()`'s DSP half, `hda_power_down_dsp()`.
* `sound/soc/sof/intel/hda-ipc.c`, `cnl.c`, `mtl.c`: the IPC3 and IPC4 send paths and IRQ threads of the three layouts, host/DSP done, compact IPC, `hda_ipc4_tx_is_busy()`, `hda_dsp_check_ipc_irq()`, `mtl_dsp_check_ipc_irq()`, the window offsets, `mtl_dsp_cl_init()`, `mtl_dsp_pre_fw_run()`, `mtl_power_down_dsp()`.
* `sound/soc/sof/intel/{apl,cnl,icl,tgl,mtl,lnl,ptl,skl}.c` and `pci-*.c`: the chip rows, the per-platform op choices, the PCI tables.
* `sound/soc/sof/ipc3.c`, `ipc3-loader.c`: replies, `ipc3_fw_ready()`, the extended data and windows, PM messages, the `XMan` and Reef parsers.
* `sound/soc/sof/ipc4.c`, `ipc4-loader.c`, `ipc4-priv.h`: status table, replies, notifications, `ipc4_fw_ready()`, `sof_ipc4_init()`'s windows, `sof_ipc4_set_core_state()`, `sof_ipc4_set_pm_gate()`, the extended manifest and module parse, `sof_ipc4_query_fw_configuration()`, `sof_ipc4_load_library()`'s load step and module-id fix-up, the `max_libs_count` limit.
* `sound/soc/sof/loader.c`, `core.c`, `ops.c`: `snd_sof_load_firmware_raw()`, `snd_sof_run_firmware()`, the default timeouts, `snd_sof_dsp_panic()`.
* `include/sound/sof/{header,info,pm,trace,xtensa,ext_manifest,ext_manifest4}.h`, `ipc4/header.h`, `include/uapi/sound/sof/{fw,abi}.h`.

Deviations from Linux, each deliberate:

* Every wait polls (Linux sleeps on wait queues its IRQ thread wakes for
  `FW_READY` and replies); the bounds are Linux's.
* One message is outstanding at a time and a busy doorbell is reported,
  not queued (`Ok(false)` from `submit`, retried by `ipc` under the IPC
  bound); Linux parks it in `delayed_ipc_tx_msg`.
* Stream registers Linux reads and writes as dwords at byte offsets
  (`SD_STS` at `+3`, `SD_FORMAT` at `+0x12`, `SD_LVI` with `FIFOW`) are
  accessed at their own width.
* The ICCMAX guard band: Linux's `update8(LTRP, 0x3f, 95)` stores 95 & 0x3f
  = 31; so does this crate (pinned by a test).
* Skylake: Linux waits for each code-loader buffer on the `ADSPIS.CL_DMA`
  interrupt (`code_loading`); here the wait polls `ADSPIS.CL_DMA`, and so
  that a level left from the previous buffer (or boot) is not taken for
  the next, `SD_STS` is acknowledged (write one to clear) when the stream
  is set up and after each completion. The buffer is Linux's 128 KiB, or
  the caller's image buffer rounded down to 128 bytes when smaller (one
  BDL entry over it either way). The IPC interrupt enables of
  `cl_dsp_init_skl()` follow `Config::interrupts`, as on the other chips.
* Library loading: a library the firmware already holds (loaded since
  the last boot, or restored by an IMR boot whose `FW_READY` says so) is
  not sent again; Linux skips only the IMR-restored reload and refuses a
  second load of an id in `xa_insert()` after sending it. The id is
  checked against `MAX_LIBS_COUNT` before any I/O (Linux checks it only
  when it loads by UUID).
* A `DONE` with nothing outstanding is acknowledged and dropped (Linux
  leaves it set before `FW_READY`, which would read as the next message's).
* An IPC3 window id beyond the four SRAM windows is skipped (Linux would
  compute an offset past the BAR).
* Any failure seen while BAR 0 reads all ones is `Error::Gone` (a value
  read from a departed device can look like any fault).
* The position buffer, codec wake and CORB/RIRB parts of `init_chip` are
  not done: they serve PCMs and codecs, not the DSP.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! maps HDA (BAR 0) and DSP (BAR 4), BAR 4 bitfields, cfg offsets; BAR 0 layouts from hda-core
src/wire/         ipc3, ipc4, image (XMan, Reef, $AE1/$AM1), fsr, oops, bdl
src/quirks.rs     ChipInfo rows, IpcLayout, Boot, PCI_TABLE, Board, board_for
src/dsp.rs        core power/reset/stall, ACE subsystem/primary core, interrupt enables
src/loader.rs     CodeLoader, HostStream, the stream programming and ICCMAX
src/cldma.rs      Skylake's code-loader DMA in BAR 4 (setup, fills, completion, cleanup)
src/ipc.rs        Channel (submit/poll), Request, Reply, Notification, Panic, Inbound, MmioBytes
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, Controller, Escalation,
                  CrashReport, IrqHandle/Irq
src/error.rs      hw::errors! table
src/proofs.rs     Kani harnesses
model/            halos-sof-model: SofModel (sim::Device), ModelConfig, Fault, pci_config,
                  firmware_file, library_file
```

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M>` (BAR 0 and BAR 4 handles, configuration, state, `Detected`, the IPC `Channel`, the loaded-library mask; 800 bytes over `ZeroMmio`) | `probe`/`boot`/`boot_imr`/`load_library`/`ipc`/`set_d0i3`/`power_down` (`async`); `submit`/`poll` (sync, no `hal`) |
| boot memory | `CodeLoader<D>` (BDL, image buffer, ICCMAX pair; on Skylake the image buffer is the code-loader DMA buffer) | lent to `boot` and `load_library`; kept between boots; `into_buffers` |
| irq | `IrqHandle<M>` (`Clone`) | `take_irq(&self) -> Irq` (read `INTSTS`, mask `GIE`, read the IPC status); the owner applies `on_irq` (re-enables `GIE`) and calls `poll` |

The IPC is one doorbell pair serialised by `&mut Controller` (Linux's
`tx_mutex`/`ipc_lock`). The mailboxes are DSP SRAM behind BAR 4: the IPC
moves no host memory and needs no fence. The boot does: the payload and
the BDLs are synced for the device and fenced (`Fence::DmaWrite`) before
the first register write of the stream programming. On Skylake every fill of
the code-loader buffer is synced and fenced before the `SPIB` write that
hands it over; a library load fences its payload and BDL as the boot does.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::ipc4` | T3 | proptests (reply matching, module header fields, tuple walk bounds); Linux encodings pinned (`FW_CONFIG`, `LOAD_LIBRARY`, `SET_D0IX`); Kani `ipc4_reply_answers_request`, `ipc4_notification_types_roundtrip`, `tuples_stay_in_bounds` |
| `wire::ipc3` | T3 | proptests (panic codes, command headers, window elements, the window fold); `FW_READY` round trip, reply checks, compact `PM_GATE`; Kani `ipc3_panic_doorbell`, `ipc3_cmd_fields_partition`, `windows_fold_safely` |
| `wire::image` | T3 | unit tests (each format round trip, inconsistent elements, bad sizes, block types, the wrong platform offset); proptests: every parser total on arbitrary bytes, mutated images never panic; proptest: Reef walks find every block built; Kani `ext_manifest_bounds`, and for Reef one proof per parsing step (`reef_header_bounds`, `reef_bounds`, `reef_block_bounds`) |
| `wire::{fsr, oops, bdl}` | T3 | Linux's lines pinned; proptests (fields partition, decode total, plan covers the buffer, Skylake fills partition the payload); Kani `fsr_fields_partition`, `cl_plan_covers_buffer`, `skl_chunk_in_bounds`, `skl_fills_partition_the_payload` |
| `dsp` | T3 | proptest and Kani `cores_enabled_is_per_core`; sequences exercised by every boot |
| `ipc::rom_purge` | T3 | unit test; Kani `rom_purge_fields` |
| `cldma`, `CodeLoader::write_skl_bdl`/`fill` | T2 | register offsets against `hda.h`/`hda-loader-skl.c`; the one-entry BDL and alignment refusals; exercised by every Skylake boot and its faults |
| `quirks` | T1 | 35 ids, unique; rows and layouts against the `#define`s |
| `Controller` against the model | T2 | `tests/bringup.rs` (9: TGL IPC3 register-level, APL on cAVS 1.5 doorbells with `PROCEN_FMT`, CNL with its SSPs, ICL with ICCMAX and the HPRO core, TGL IPC4 with `FW_CONFIG`, MTL/LNL/PTL, power down + IMR boot + full reboot, events, polled operation and the IRQ handle), `tests/ipc.rs` (10: IPC3 replies with and without payload and errors, too-large replies, IPC4 replies and statuses, sync submit/poll by hand, IPC3 and IPC4 notifications, D0i3 compact/mailbox/IPC4 and the automatic exit, IPC3 panic → oops decode → reboot, IPC4 exception, reply timeout and status, a busy doorbell), `tests/faults.rs` (11: stuck link, cores never powering (cAVS, ACE), a silent ROM over three attempts, a ROM needing retries (cAVS, ACE), a refused image with its ROM error decoded, no `FW_ENTERED`, no `FW_READY`, a bad ABI, stuck D0i3, configuration mismatches, no processing pipe, a departed device), `tests/prop.rs` (any payload downloads verbatim (cAVS, ACE), any IPC3 notification crosses unchanged, any IPC4 status becomes its error), `tests/skl.rs` (10: SKL boot register-level (no purge, one BDL entry, `SPIB`, the Skylake windows, an exchange), KBL through a 4 KiB buffer (every full fill awaited and acknowledged, the last not), a payload of whole buffers, a ROM needing the second attempt, a silent ROM over two attempts, a stuck DMA, a DMA FIFO error, no `FW_ENTERED`, a refused image, no D0i3/IMR/libraries, a crashed SKL rebooted), `tests/library.rs` (6: two-step load (PREPARE with DMA id 0, LOAD with the library id, the payload verbatim, module ids carrying the library id, no second load), single-step on a firmware without PREPARE (ACE), ids outside `1..MAX_LIBS_COUNT`, IPC3, not running, a refused library (status 14) leaving the stream clean, libraries kept across an IMR boot and not a full one, a library larger than the buffer) |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` clean over bring-up, an exchange with a payload reply, a D0i3 round trip and power down on TGL (IPC3), APL (cAVS 1.5), MTL (IPC4, ACE, plus a library load) and SKL (the code-loader DMA through a 4 KiB buffer: every fill fenced before its `SPIB`); surprise removal at every one of the 416 (TGL), 540 (MTL) and 446 (SKL) register accesses ends `Gone`, or `Ok` exactly for removals after the last read, never a panic, hang or all-ones value believed. Without `gone_or` the sweep fails (an all-ones `FW_READY` read as a bad ABI, an all-ones `D0I3C` as a D0i3 mismatch); in debug it found an overflow in `SRAM_WINDOW_OFFSET(id)` for a garbage window id (fixed: `ChipInfo::window_of`) |
| futures | T1 | `tests/send.rs`: every control future `Send` over `ZeroMmio` + `ZeroConfig` + `HostDma` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown`, `x86_64-unknown-none`; the model and demo under `wasm32-wasip1`/wasmtime; Miri: see below |

Counts: 49 unit tests (15 of them proptests), 58 scenario, property,
audit and `Send` tests, 16 Kani harnesses (`scripts/kani.sh -p sof`); the
BDL entry's round trip moved with its codec to `hda-spec`, the
capability walk's bound to `hda-core`.

Miri clean on the unit, bring-up, IPC, fault, Skylake and library tests (`PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-sof --lib --test bringup --test ipc --test faults --test skl --test library`).

### Control-future sizes

Measured by `tests/send.rs` (`Controller<ZeroMmio>`, `NopHal`, `HostDma`):
`probe` 528 bytes, `boot` 2552 (the same future on Skylake), `boot_imr`
1688, `load_library` 1720, `ipc` 1200, `set_d0i3` 1064, `power_down` 1016. `boot` carries a 256-byte `FW_CONFIG` buffer and
a 64-byte early-message buffer.

### Benchmarks

`benches/datapath.rs`: `submit` and an idle and a notification `poll`
over `ArrayMmio`, reply matching, the BDL plan, the `FW_CONFIG` walk, an
IPC4 image parse, the boot's memory half over `HostDma` + `NopHal`
(payload copy, BDL, fence), and an IPC4 exchange against the model. Not
run as part of a change; no numbers recorded.

## Integrating

```text
probe (class 0x040100 or 0x040380, an id in the pci-*.c tables):
  cfg  = Config::for_pci(PciKey::read_from(&pci))?            // .with_ipc(Ipc4) where both are allowed
  ctrl = Controller::new(bar0, bar4, cfg); ctrl.init_pci(&pci)
  ctrl.probe(hal, &pci).await?
boot (the firmware file is the caller's bytes):
  img = Image::parse(&file, kind, ctrl.chip().man4_fw_hdr_offset)?
  ld  = CodeLoader::new(bdl_4k_128_aligned, image_buf)?        // .with_iccmax(bdl, page) if ctrl.chip().iccmax
  ctrl.boot(hal, &pci, &mut ld, &img).await?
libraries (IPC4, not Skylake; Linux's `fw_lib_prefix`/UUID lookup is the caller's):
  lib = Ipc4Image::parse(&lib_file, ctrl.chip().man4_fw_hdr_offset, id)?   // id in 1..ctrl.max_libraries()
  ctrl.load_library(hal, &mut ld, &lib).await?                  // again after each full boot
messages:
  n = ctrl.ipc(hal, Request::Ipc4 { header, payload }, &mut reply, &mut on_notification).await?
  or by hand: ctrl.submit(req, reply_len)? ; loop { ctrl.poll(&mut buf)? }
interrupts (optional): irq = handle.take_irq(); if ctrl.on_irq(irq) { while let Some(ev) = ctrl.poll(&mut buf)? { .. } }
recovery: Escalation::Reboot => { log(ctrl.crash_report()); ctrl.power_down(hal).await?; ctrl.boot(..) or ctrl.boot_imr(..) }
```

The image buffer must hold the payload; Linux relies on the payload being
a multiple of 4 KiB so the two BDL halves stay 128-byte aligned, and
`boot` refuses a payload that would break that (`Invalid::Unaligned`).
On Skylake the image buffer is the code-loader DMA buffer: up to
128 KiB of it is used, filled once per 128 KiB of payload, so it need not
hold the whole payload; it and the BDL must be 128-byte aligned.

## The shared HD Audio layer

The HD Audio controller in BAR 0 is the one `halos-hda` drives, and the
two crates share what is the same register traffic or the same bytes
(cohesion pass 5), the way Linux shares `include/sound/hda_register.h`
and `sound/hda/core/ext`:

* `hda-spec` (`spec/hda`): the BDL entry codec (`BdlEntry`, used by
  `wire::bdl`'s code-loader plan, `CodeLoader` and the model) and the
  stream format word (`SD_FORMAT` is typed `StreamFormat`).
* `hda-core` (`drivers/sound/hda-core`, a family crate): the `GCAP`,
  `GCTL`, `INTCTL` layouts, the stream descriptor block (`sd`, `sd_base`,
  `SdCtl`, `SdSts`), the capability header and the PP/SPB registers,
  `EM2`/`D0I3C`, re-exported from `regs`; the `LLCH` walk (`Caps`,
  `hda_dsp_ctrl_get_caps()`); and the stream steps both drivers take
  identically (BDL pointer set/clear, status acknowledge, cleanup).

The stream reset/run/stop sequences, the link reset and `hw_params`
stay here: SOF's `hda_dsp_stream_*` and `hda_dsp_ctrl_link_reset()`
differ from `snd_hdac_stream_*` and `snd_hdac_bus_*_link_reset()` in
access width (dword updates that skip an unchanged write, against
`halos-hda`'s byte updates), wait conditions, settle delays and what a
timeout means. The BAR 0 map keeps SOF's `SOF_HDA_*` names, so traces
read as `hda.h` does; `INT_ALL_STREAM` stays SOF's eight bits.

## Known gaps

* Library discovery (`sof_ipc4_load_library_by_uuid()`: the file name
  from the module UUID, `fw_lib_prefix`, the `xa` of loaded libraries)
  and `sof_ipc4_reload_fw_libraries()` are the caller's: it parses each
  library file and calls `load_library` (again after every full boot).
  Skylake has no library loading (Linux sets no `load_library` there).
* SoundWire, DMIC/SSP configuration (beyond the SSP consumer bits
  `cl_dsp_init()` sets), multi-link offload (LNL), mic privacy (PTL), the
  position buffer, codecs/CORB/RIRB, the D0i3 streaming flag, the IPC3
  trace/probe/debug windows' contents, IPC4 telemetry and the IPC4
  exception window, runtime-PM policy (when to enter D0i3 is the
  caller's).
* Secondary cores after boot (IPC3 `CORE_ENABLE` / IPC4 `SET_DX` with
  `hda_dsp_enable_core`): the messages and the core sequences are public,
  the reference-counted `core_get`/`core_put` is not.
* The Atom (Baytrail, Cherrytrail) and Broadwell SHIM DSPs, AMD, i.MX and
  MediaTek SOF platforms.
* The model's ROM accepts any image starting with a magic (a Skylake ROM
  reads the image length from the word after it, standing in for the
  manifest's sizes); it does not emulate CSE authentication, IMR placement or multiple cores' firmware.
