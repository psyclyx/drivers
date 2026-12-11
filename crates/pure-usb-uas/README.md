# pure-usb-uas

A pure, verified, `no_std` reimplementation of Linux's USB Attached SCSI
driver over [`pure-usb`](../pure-usb)'s `HostController`, carrying
[`pure-scsi`](../pure-scsi) commands. No allocation, no `unsafe`, no
locks, no atomics. When UAS cannot be used the binding falls back to
`pure_usb::BulkOnly` on altsetting 0, as Linux leaves such a device to
`usb-storage`.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | Command IU (16-byte CDB, priority, task attribute, additional-CDB length, LUN as `pure_scsi::Lun`), Task Management IU (every TMF code), Sense IU with `uas_sense`'s length rule, Response IU (every RC code), Read/Write Ready IUs, IU ids, the Pipe Usage descriptor and the `uas_find_endpoints` descriptor walk. Status-pipe decoding is total and reads bytes past the transfer length as zero (Linux's zeroed buffer). |
| Detection (`detect.rs`) | `uas_is_interface`, `uas_find_uas_alt_setting`, `uas_find_endpoints`, the pre-3.15 fixed-order endpoint fallback (opt-in), `uas_use_uas_driver` (ASMedia ASM1051/1053/1153 rules by `bMaxPower` and status-pipe streams, Seagate `NO_ATA_1X`, HIKSEMI MD202 by strings, `IGNORE_UAS`, SuperSpeed needs streams), and `probe` → UAS / Bulk-Only / nothing. |
| Quirks (`quirks.rs`) | The `US_FL_*` bits UAS reads (Linux bit numbers), all 24 rows of `unusual_uas.h` with `bcdDevice` ranges, `uas_sdev_configure`/`uas_target_alloc` as `ScsiHints`. `NO_ATA_1X` fails ATA(12)/(16) locally with Linux's invalid-CDB sense. |
| Data path (`uas.rs`, `tags.rs`) | `uas_queuecommand` (lowest free tag = stream ID, status read → data-in → data-out → Command IU, the `-ENODEV` and "did nothing → busy" rules, the work list and `uas_do_work`), `uas_stat_cmplt` (Sense / Response / Read Ready / Write Ready / bogus IU dispatch by IU tag, `uas_evaluate_response_iu`'s host bytes), `uas_data_cmplt` (residue), `uas_try_complete`, with Linux's `cmdinfo->state` bits. USB 2 operation: no streams, 32 tags, status reads as a context-free pool, data phases on Read/Write Ready. |
| Control path (`uas.rs`) | `uas_switch_interface` + `uas_configure_endpoints` (`usb_alloc_streams` for `MAX_CMNDS` on three pipes → queue depth; `can_queue = qdepth - 2`), `bind` (probe, configure, Bulk-Only fallback when the host refuses streams), a `command` helper bounded by `SD_TIMEOUT`, ABORT TASK + `uas_eh_abort_handler`, LOGICAL UNIT RESET, data unlinking after an error status, CLEAR_HALT of a stalled pipe, `uas_zap_pending`, `uas_pre_reset`/`uas_eh_host_reset_handler` + `uas_post_reset`, `uas_wait_for_pending_cmnds`, `uas_disconnect`, `uas_shutdown` (back to altsetting 0). |

Linux files covered: `drivers/usb/storage/uas.c`, `uas-detect.h`,
`unusual_uas.h`, `include/linux/usb/uas.h`, the `US_FL_*` part of
`include/linux/usb_usual.h`. Each sequence cites its Linux function.

Deliberate deviations, each documented where it happens:

* The host trait cancels per endpoint, not per URB. Where Linux unlinks
  one command's data URB (after an error status, a failed Command IU, an
  abort), the data pipe is cancelled and the other commands' data
  transfers are requeued (`Uas::recover`). Linux's unlinked data URB
  then completes with `-ECONNRESET` and adds `DID_ERROR`; here the host
  byte is left as the status IU set it.
* A failed Command IU transfer ends the command at once with `DID_ERROR`
  (Linux logs "cmd cmplt err" and waits for the SCSI timeout).
* A data transfer error is kept as `DID_ERROR` even when a GOOD status
  follows (Linux's `uas_sense` overwrites `cmnd->result`).
* A stalled pipe is cleared with CLEAR_FEATURE(ENDPOINT_HALT) + the
  host endpoint reset; Linux escalates to a device reset.
* Linux never sends task management IUs (its abort handler is local);
  `abort_task` sends ABORT TASK before the local abort and
  `logical_unit_reset` sends LOGICAL UNIT RESET, on the tag after the
  last command tag.
* "Host can do streams" is learnt from `alloc_streams` returning
  `Unsupported` (Linux checks `hcd->can_do_streams` up front); the
  interface goes back to altsetting 0 and Bulk-Only is bound. With
  `sg_tablesize` there is nothing to check: one segment per command.
* In stream mode a status read stays posted after an abort, as Linux's
  does; a later command on that tag uses it instead of posting another.

## Layout and ownership

```
src/lib.rs      crate docs: layers, ownership, concurrency, waiting, Lifecycle, wiring
src/wire/       iu.rs (IUs), desc.rs (Pipe Usage)               (pure codecs)
src/detect.rs   probe and use_uas_driver decisions               (pure)
src/quirks.rs   UasFlags, UNUSUAL_UAS, ScsiHints                 (pure)
src/tags.rs     CmdState bits, completion token, Finished, HostByte
src/uas.rs      Uas<N>: data path + control path; bind
src/ctrl.rs     Config { timeouts: Timeouts::LINUX, flags, fixed_order_fallback }, Config::for_usb
src/error.rs    Error / Wait / Invalid
src/proofs.rs   Kani harnesses
tests/          streams, usb2, fallback, properties (pure-usb-model's UAS disk)
benches/        criterion data path against pure_hw::NopHal + HostDma
```

The caller owns everything: the host, the `pure_usb::Device`, the parsed
configuration and `current_alts`, one `Uas<N>` per interface (plain
data), and an IU buffer of `Uas::<N>::IOBUF_SIZE = (N + 1) × 144` bytes
of DMA memory: per tag a 32-byte Command IU and the 112-byte status
buffer, plus a slot for task management. Payload is the caller's
`Segment`. `N` caps the tags (`min(N, qdepth − 2)`).

There is no PCI identity; `Config::for_usb(vid, pid, bcdDevice)` and
`Config::for_device(&dev)` fill Linux's defaults from `unusual_uas.h`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire` | T0 T1 T3 | proptest: Command/TM IU round trips, host-IU decoder totality, status-IU round trips and totality, Pipe Usage round trip, descriptor walk totality; unit tests of the `struct command_iu` layout and `uas_sense`; Kani: `command_iu_roundtrip`, `tm_iu_roundtrip`, `status_iu_total`, `sense_len_bounds`, `pipe_id_decode`, `pipe_walk_terminates` |
| `detect`, `quirks` | T0 T1 T2 T3 | unit tests over real configuration blobs (pipe usage, fixed order, UAS-only interface, ASMedia/Seagate/HIKSEMI rules, no streams), the table against `unusual_uas.h`; Kani: `use_uas_driver_decision`, `ss_max_streams_pow2`, `scsi_hints_total`; every scenario binds through `probe` |
| `tags` | T0 T1 T3 | proptest token round trip and injectivity; Kani: `token_roundtrip`, `residue_bound` |
| `uas` data path | T0 T1 T2 | unit tests with a recording host (submit order, busy/work list, `-ENODEV`, completions in any order, failed Command IU); `completion_orders_exhaustive` (6 orders × 8 success/stall mixes × 6 IU kinds) and a proptest over any status-header bytes and lengths (no panic, at most one `Finished`, tag freed); scenarios below; proptest over the model (random batched block I/O, shuffled completion order, with and without streams, matches a shadow disk) |
| `uas` control path | T0 T2 | 26 scenarios against `pure-usb-model::uas`: see below |

Scenarios (`tests/`, against `pure_usb_model::uas::UasDisk` inside the
model bus):

* `streams` (16): bind with stream allocation (256 → 254 tags, capped);
  INQUIRY, READ CAPACITY (10)/(16), TEST UNIT READY, READ/WRITE (10)/(16);
  8 commands in flight completing newest-first; CHECK CONDITION with
  auto-sense and data unlinking; a failing command among others whose
  data transfers are requeued; OVERLAPPED TAG / INVALID IU / INCORRECT
  LUN Response IUs; a stalled data pipe cleared; a lost status → timeout
  → ABORT TASK; a bogus IU counted → abort; ABORT TASK on a queued
  command; LOGICAL UNIT RESET with five in flight (and the unit
  attention after); tag exhaustion → `Busy`; `NO_ATA_1X`; prepare/post
  reset; disconnect with commands pending; unbind → Bulk-Only works on
  altsetting 0; the request helper.
* `usb2` (5): binding without streams (32 tags, 30 usable); Read/Write
  Ready counted per data command; 12 mixed reads/writes in flight in a
  shuffled order; CHECK CONDITION without a data phase; LOGICAL UNIT
  RESET through the pooled status reads (leftover reads reused);
  disconnect.
* `fallback` (5): host without streams (a `HostController` wrapper with
  the stream methods at their defaults) → SET_INTERFACE 1 then 0 →
  Bulk-Only INQUIRY; device without `MaxStreams`; `IGNORE_UAS` (and
  `Config::for_usb`); no Pipe Usage descriptors (declined, or the
  fixed-order fallback driving I/O); a UAS-only interface at altsetting
  0 (QEMU's layout) with and without `IGNORE_UAS`.
* `properties` (2 proptests, 24 cases each).

Counts: 28 unit tests, 28 integration tests; all pass under
`cargo nextest run -p pure-usb-uas`. `cargo nextest run -p pure-usb-model`
still passes with the UAS disk added.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for
`wasm32-unknown-unknown` and `x86_64-unknown-none`.

Kani (`scripts/kani.sh -p pure-usb-uas`): 11 harnesses in
`src/proofs.rs`, all verified, about 36 s for the crate (longest
`command_iu_roundtrip`, 25 s). A harness over the whole streams data
path (every completion order × outcome × status header) ran past 3
minutes and was replaced by an exhaustive unit test
(`completion_orders_exhaustive`: 6 orders × 8 outcome mixes × 6 IU
kinds) plus a 2048-case proptest over arbitrary status-header bytes and
lengths, with and without streams.

The model (`crates/pure-usb-model/src/uas.rs`) is a `ClassFunction`:
altsetting 0 Bulk-Only (its own BOT state machine), altsetting 1 UAS
(or UAS alone at 0), four bulk endpoints with Pipe Usage descriptors and
companions carrying `MaxStreams`; a RAM disk answering TEST UNIT READY,
REQUEST SENSE, INQUIRY, READ CAPACITY (10)/(16), READ/WRITE (10)/(16);
per-stream service in FIFO, LIFO or shuffled order after a latency;
Read/Write Ready sequencing at high speed; ABORT TASK, ABORT TASK SET,
CLEAR TASK SET, LOGICAL UNIT RESET (with a unit attention), QUERY TASK;
faults: data-in stall, dropped status, overlapped tag, invalid IU, bogus
IU id, and whether a failed command's data-in is terminated or left
pending. It decodes host IUs with this crate's `wire` and builds every
reply itself.

QEMU: `usb_uas_streams` in `crates/boot-qemu/src/scenarios/usb_classes.rs`
(feature `usb-classes`, written by the coordinator) drives this crate over
`pure_usb::xhci::XhciHost` against QEMU `usb-uas` + `scsi-hd` on
`qemu-xhci`: bind (UAS at altsetting 0, qdepth 4 → tags 1..=2),
INQUIRY, READ CAPACITY, WRITE(10), two READ(10)s in flight on streams 1
and 2, unbind frees the streams. PASS in about 0.3 s.

## Performance

`cargo bench -p pure-usb-uas --bench datapath`, release profile (LTO fat,
codegen-units 1), against `pure_hw::NopHal` with `HostDma` memory and a
host whose `submit` does nothing, per operation:

| Bench | Time | What |
|-------|------|------|
| `command_iu` | 8.5 ns | READ(10) Command IU built (32 bytes) |
| `status_decode` | 7.0 ns | Sense IU header decoded |
| `submit_streams` | 42 ns | `submit` of a READ(10) with streams: tag, IU into the slot, three host submits, state (plus a zap to free the tag) |
| `cycle_streams` | 63 ns | one command end to end with streams: `submit` + command, data and status completions → `Finished` |
| `cycle_usb2` | 62 ns | the same at high speed: `submit`, command, Read Ready (data + status read submitted), data, Sense IU → `Finished`, including writing the two IUs into the slot |

The per-transfer cost of the host underneath is `pure-xhci`'s (see its
README). Numbers from one run on the development machine.

## Integrating

```text
config = pure_usb::enumerate::configure(&mut host, hal, &usb_cfg, &mut dev, &mut scratch).await?
match bind::<_, _, _, 64, 8, 16>(&mut host, hal, &usb_cfg, &dev, &config, &DmaBytes(&scratch),
                                 &mut alts, Config::for_device(&dev), (None, None)).await? {
    Bound::Uas(mut u) => {
        iobuf = dma_alloc(Uas::<64>::IOBUF_SIZE)
        u.command(&mut host, hal, &usb_cfg, &dev, &mut iobuf, &Request::new(0, &Command::inquiry(36), seg)).await?
        // or: u.submit(..) per request, u.poll(.., |f| complete(f)) on interrupts,
        //     u.recover(..) when u.needs_recovery()
    }
    Bound::BulkOnly(bo, why) => drive bo as pure_usb's storage class,
}
```

## Known gaps

* CDBs longer than 16 bytes (Linux allows 16 + 252), bidirectional
  commands, scatter-gather beyond one segment per command.
* Per-URB unlink (needs a per-transfer cancel in `pure_usb::HostController`);
  today cancel-and-requeue, which can repeat a data transfer the device
  had not started.
* Suspend/resume (`uas_suspend` is `drain`; `uas_reset_resume` is
  `post_reset`), `usb_stor_adjust_quirks` (the caller ORs its flags into
  `Config::flags`), SCSI scanning and the block layer above.
* The task management tag is the one after the last command tag; only
  one TMF at a time.
* No T4 (trace equivalence with Linux).
