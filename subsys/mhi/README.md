# halos-mhi (`mhi`)

A pure, verified, `no_std`, `#![forbid(unsafe_code)]` host side of the
Qualcomm Modem Host Interface (MHI) bus, from Linux
`drivers/bus/mhi/host`, plus `halos-mhi-model`, a software MHI device.

MHI is a subsys (it owns a bus state machine other drivers plug into):
controller drivers (ath11k, ath12k, `mhi_pci_generic` modems) hand it
their register region, their channel/event tables and the firmware;
clients (QRTR on the "IPCR" channels, a modem's control and data
channels) move data over channels.

## Scope

* **Boot**: `BHI_INTVEC`, the EE check, a SYS_ERR left over from before,
  the firmware load of `mhi_fw_load_handler()` in its three forms
  (`FwLoad::Bhi`, `Bhie`, `Fbc`: SBL over BHI in PBL, the image over BHIe
  when the device reports SBL), the BHIe vector table, the READY
  transition (`mhi_init_mmio()`: context bases, IOVA window, ring counts,
  event rings handed to the device), M0, and the mission-mode transition
  with its wake vote, all driven by polling registers and the control
  event ring.
* **Rings**: the context arrays, the primary command ring (START, STOP,
  RESET_CHAN with completion events), event rings (control and data,
  burst-mode doorbells), per-channel transfer rings owned by clients
  (`mhi_gen_tre()`, `mhi_ring_chan_db()`, `parse_xfer_event()` with
  chains, OOB/DB_MODE, overflow).
* **Power state**: the `MHI_PM_*` table and `mhi_tryset_pm_state()`, M0
  and M1→M2 transitions, the device wake vote (`mhi_assert_dev_wake()`/
  `deassert`) for controllers that bracket register accesses.
* **Errors**: SYS_ERR from `MHISTATUS`, a state-change event or the BHI
  interrupt; `on_irq` and `escalation` give Linux's next step
  (`Escalation::{None, Recover, Rddm, PowerCycle}`); `recover` is
  `mhi_pm_sys_error_transition()` plus the reboot through PBL; RDDM
  (`rddm_prepare`, `rddm_download`, `force_rddm`); `bhi_error` (the BHI
  error registers as data); `soc_reset`; `power_down`.

## Linux files covered

| File | What |
|------|------|
| `drivers/bus/mhi/common.h` | registers, bit fields, ring elements, contexts, packet types, codes |
| `drivers/bus/mhi/host/internal.h` | PM states and predicates, EE predicates, `bhi_vec_entry`, `CMD_EL_PER_RING`, `MHI_DEV_WAKE_DB` |
| `drivers/bus/mhi/host/boot.c` | `mhi_fw_load_handler()`, `mhi_fw_load_bhi()`, `mhi_fw_load_bhie()`, `mhi_firmware_copy_bhie()`, `mhi_alloc_bhie_table()` sizing, `mhi_rddm_prepare()`, `mhi_download_rddm_image()`, `mhi_fw_load_error_dump()` |
| `drivers/bus/mhi/host/init.c` | `parse_ch_cfg()`/`parse_ev_cfg()` checks, `mhi_init_dev_ctxt()`, `mhi_init_mmio()`, `mhi_init_chan_ctxt()`/`deinit`, `mhi_prepare_for_power_up()`, `mhi_alloc_aligned_ring()` alignment |
| `drivers/bus/mhi/host/main.c` | doorbells, `mhi_get_exec_env()`, `mhi_soc_reset()`, ring arithmetic, IRQ handlers, `parse_xfer_event()`, `mhi_process_cmd_completion()`, the control and data event ring loops, `mhi_queue()`, `mhi_gen_tre()`, `mhi_send_cmd()`, `mhi_update_channel_state()`, `mhi_prepare_channel()`/`unprepare` |
| `drivers/bus/mhi/host/pm.c` | `dev_state_transitions[]`, `mhi_tryset_pm_state()`, `mhi_set_mhi_state()`, ready/M0/M1/M3/mission-mode/disable/sys-error transitions, the state worker, wake votes, `mhi_async_power_up()`, `mhi_sync_power_up()`, `mhi_power_down()`, `mhi_force_rddm_mode()` |
| `include/linux/mhi.h` | `enum mhi_state`, `enum mhi_ee_type`, channel/event/controller config structs |

## Layout and ownership

| Value | Owner | Holds |
|-------|-------|-------|
| `Host<M, D, E>` | the controller driver | register region, context buffer, command ring, `E` event rings, PM state, EE, wake vote |
| `Channel<D2>` | the client | its transfer ring buffer and pointers (`state()`/`from_parts` as plain data) |
| `Image<'_, D2>` | the caller | the firmware as `Segment`s and a buffer the host writes the BHIe vector table into |
| `IrqHandle<M>` | an interrupt context | a register handle and the BHI offset; `take_irq()` reads `MHISTATUS` and `BHI_EXECENV` |

Linux's `buf_ring` (one `mhi_buf_info` per element) is the caller's: an
element's `Slot` is its cookie. Linux's workqueue transitions run inside
the `async fn`s that need them.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `ring` (address ring arithmetic) | T3 | Kani: avail/used partition, add/del keep pointers valid, `next`/index inverses, `is_valid_ptr` exact, distances wrap (5 harnesses); proptest against a counter model |
| `pm` (transition table, wake vote) | T3 | Kani: `tryset` returns cur or to, DISABLE→POR only, fatal→self/DISABLE, table indexed by bit, wake doorbell alternates; proptests |
| `wire` (elements, contexts, enums) | T3 | Kani: command/TRE round trips, event codec total and round-trip, EE predicates nest; proptests of every codec; field positions against `common.h` |
| `image` (FBC split, segment count, vector table) | T3 | Kani: `DIV_ROUND_UP` segments cover the image without waste; proptest of the split; unit test of the table bytes |
| `config` | T1 | unit tests of `parse_*_cfg()` checks, doctest of ath11k's QCA6390 table |
| `Host` boot, channels, data path, errors | T2 | scenario tests against `halos-mhi-model`: FBC, BHI-only, BHIe-in-PBL and already-in-mission boots; channel start/stop/reset; loopback exchange; ring full and wrap; power down and up; BHI error (with error registers), wrong image, BHIe error, never READY, missing image, bad EE, no prepare, failed and lost commands, wrong EE for a channel, SYS_ERR → `Recover` → `recover` → stale channels restart, SYS_ERR seen by a wait, SYS_ERR into RDDM → dump downloaded → power cycle via `soc_reset`, `force_rddm`, corrupt event pointer, stuck reset on power down (ignored result), departed device; proptest: any batches of uplink messages loop back intact and in order |
| M2 doorbells | T2 | `tests/m2.rs`: with `m2_no_db` a sleeping device gets one wake write and no channel doorbell, the M0 transition rings what was queued, commands wait for M0, a channel reset forgets its held doorbell; without it M2 rings at once |
| fences and syncs | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` clean over prepare, FBC power up, two channel starts, a queued receive buffer, an uplink message and its echo, a channel reset, power down |
| surprise removal | T2 | `Removal` at every one of the 124 register accesses of that scenario: every run ends `Gone` (one, after the last access, ends `Ok` having lost no read) |
| `Send` | T1 | `tests/send.rs` over `NopHal` + `ZeroMmio` + `HostDma` |
| wasm, bare metal | T0 | `wasm32-wasip1` and `*-unknown-none` builds in the gate; `mhi_wasm_demo` runs under wasmtime |

Counts: 22 unit tests, 31 integration tests (7 bring-up, 16 faults, 4 M2,
2 audit, 1 property, 1 Send), 1 doctest, 11 Kani harnesses
(`scripts/kani.sh -p mhi`, all verified); model: 2 unit tests. Miri clean over every test
(`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-mhi`: proptest's
failure persistence needs the working directory).

## Control-future sizes

`size_of_val` over `ZeroMmio`/`HostDma<Vec<u8>>`/`NopHal`, `E = 2`
(`tests/send.rs`):

| Future | Bytes |
|--------|-------|
| `power_up` | 856 |
| `recover` | 856 |
| `start_channel` | 456 |
| `stop_channel` | 344 |
| `reset_channel` | 360 |
| `power_down` | 696 |
| `rddm_download` | 240 |
| `force_rddm` | 224 |
| `Host<_, _, 2>` itself | 744 |

## Benchmarks

`benches/datapath.rs` (ring add/del, TRE encode, event decode, queue and
complete one element over `ArrayMmio`/`HostDma`) compiles in every gate;
no numbers recorded yet.

## Integrating

```text
cfg  = Config { fw_load: FwLoad::Fbc, sbl_size, seg_len, rddm: true, iova_stop, ..Config::new(&CONTROLLER, bar_len) }
host = Host::new(bar0, ctx, cmd, [er0, er1], cfg)?        // buffers: CtxLayout::of, ring_bytes/ring_align
host.prepare(hal)?
host.power_up(hal, &mut Image { sbl: Some(sbl), amss: Some(Bhie { segments, vector: &mut vec }) }).await?
host.start_channel(hal, &mut ul).await?; host.start_channel(hal, &mut dl).await?
host.queue(hal, &mut dl, rx_seg, TreFlags::EOT)?          // data path, sync
while let Some(t) = host.poll_data(hal, er)? { host.complete(hal, &mut chan_of(t.chan), &t, |x| ..)? }
match host.on_irq(irq.take_irq()) / host.escalation(&err) { Recover => host.recover(..), Rddm => host.rddm_download(..) then power cycle, PowerCycle => power_down + soc reset + prepare + power_up }
```

A controller with registers of its own in the same region (ath11k's
window register, shadow registers) keeps them out of the MHI blocks; the
model's `MhiEngine::serves(offset)` says which offsets are MHI's.

## The model

`halos-mhi-model` is written from the device side: `MhiEngine<F:
Firmware>` serves the MHI, BHI and BHIe blocks and both doorbell arrays
at configurable offsets (defaults: BHI 0x200, BHIe 0x324, channel
doorbells 0x400, event doorbells 0x800, as ath11k's QCA6390 layout
implies) relative to the MHI base, so a controller's model embeds it;
`Firmware` (`on_ul`, `on_start`, `on_mission_mode`, `poll(now)`) plugs a
firmware into the channels through a `Downlink` queue; `MhiModel` is the
engine alone as a `sim::Device` with a `Loopback` firmware. Faults:
`SysErr`, `BhiError`, `BhieError`, `NeverReady`, `StuckReset`,
`CmdFail`, `DropCmds`, `BadEventPtr`, `Idle` (M1, which the
host answers with M2); `vanish()`.

## SM8850

Peach, the WLAN chip of the OnePlus 15, is set up by `cnss2/pci.c` of the
phone's modules, over the vendor's copy of this host
(`drivers/bus/mhi/host` of the 6.12 tree). Compared with mainline it asks
for two things, both here:

* `ControllerConfig::m2_no_db` (`.m2_no_db = true`, `db_access`): no
  doorbell but the wake one while the device is in M2. `queue` then
  wakes the device (`mhi_toggle_dev_wake()`) and the M0 transition rings
  the channel. The caller has nothing to do.
* `image::fbc_split_tme` (`tme_supported_image`): the BHIe image starts at
  `sbl_size` without a second ELF header to say so.

## Known gaps

* No suspend/resume (M3 entry/exit, `mhi_pm_suspend()`/`resume()`); M3
  events are only tracked.
* Offload channels, client-managed and hardware event rings beyond
  filling them, coalesced (RSC) channels, bounce buffers, time sync and
  bandwidth-scaling responses (`BwReq` is reported, not answered), EDL
  image selection, the panic-time RDDM path, `mhi_pci_generic`'s device
  table are not implemented.
* Session and sequence ids are a counter rather than random
  (`MHI_RANDOM_U32_NONZERO`): runs are reproducible; the device only
  echoes them.
* After `recover`, channel contexts are disabled without RESET_CHAN
  commands (Linux destroys the client devices); clients restart their
  channels (`Invalid::Stale` until they do).
* From the vendor host: the bandwidth-scale and time-sync event rings, the
  subsystem failure reason command, satellite (audio processor) channels,
  and its shorter wait on an error state during power up.
* Channels started in M0 before mission mode are not re-rung by the M0
  transition (Linux rings every channel's doorbell); `ring_channel` is
  the caller's.
