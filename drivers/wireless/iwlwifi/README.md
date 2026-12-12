# pure-iwlwifi

A pure, verified, `no_std` host-side PCIe transport for Intel Wi-Fi NICs:
the hardware knowledge of Linux `drivers/net/wireless/intel/iwlwifi`
(`pcie/`, `iwl-trans.*`, `iwl-drv.c`, `fw/file.h`, `fw/api/*`, `fw/dump.c`)
as plain values, with every effect behind a trait the caller implements. No
allocation, no locks, no atomics, no `unsafe`.

It is the layer an 802.11 MAC (Linux's `iwlmvm`/`iwlmld` op modes) talks
through: it identifies the NIC, takes it from the ME, powers it up, hands
the firmware image to the ROM, waits for the firmware to report alive, and
then carries host commands, notifications and frames between the caller
and the firmware. What the commands mean (NVM, PHY, scan, stations, keys,
rates) is the op mode's; frames are opaque bytes and `hw::Segment`s.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the NIC model under `wasmtime`
(`model/examples/iwlwifi_wasm_demo.rs`). QEMU has no Intel Wi-Fi device:
the crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| The CSR map with Linux's names and bits as a `hw::regs!` map `IWL` (`iwl-csr.h`, the gen2 `iwl-fh.h` rows, the context-info boot registers), `bitfield!` types for `CSR_HW_IF_CONFIG_REG`, `CSR_INT`, `CSR_RESET`, `CSR_GP_CNTRL`, `CSR_HW_REV`, `CSR_HW_RF_ID`, the MSI-X FH/HW causes; the MSI-X IVAR cause table; the periphery addresses of `iwl-prph.h` the transport touches | `regs.rs` |
| `struct iwl_mac_cfg` / `iwl_family_base_params` rows for every family from 7000 to Sc/Dr (`cfg/*.c`), and one `FamilyInfo` row per family naming every `device_family` branch of the transport as a value (boot kind, RX descriptor format, NIC-access bits, reset register, NMI/handshake doorbell, CPU start, periphery mask, persistence register, `SW_ERR` position, LTR workaround, IML status registers) | `family.rs` |
| `iwl_hw_card_ids[]` for 7000 and later (300 rows, generated from `pcie/drv.c`) and `board_for` | `quirks.rs` |
| The firmware file: the TLV container and every length/value check of `iwl_parse_tlv_firmware()` without allocation (`FwFile`, `FwInfo`: API/capability bitmaps, CPU count, paging size, error-log pointers, debug-address TLVs, recovery info, command versions, IML, PNVM data); image sections split at the CPU1/CPU2 and paging separators exactly as `iwl_pcie_get_num_sections()` does; `notif_ver`/`cmd_ver` lookups; a file writer for tests and models | `wire/tlv.rs` |
| Command and packet headers (narrow, wide, sequence numbers, `struct iwl_rx_packet`, frame alignment), the alive notification (versions 3 and 6–8 as `iwl_alive_fn()` decodes them), context info v1 and v2 + periphery scratch encoders, TFH TFDs and byte-count entries, the RX free/used descriptors and status of 9000/22000, AX210 and Bz, TX-queue allocation commands (version 0 and 3/4) and responses, LMAC/UMAC error tables and `iwl_fw_lookup_assert_desc()` | `wire/{cmd,alive,ctxt,tfd,rx,txq,fw_error}.rs` |
| The command queue (`iwl_pcie_gen2_enqueue_hcmd()`: wide header, the 20-byte first TB, the rest, no-copy segments; `iwl_pcie_cmdq_reclaim()`), the RX ring (`iwl_pcie_rxmq_restock()`, `iwl_pcie_rx_handle()`, `iwl_pcie_get_rxb()` with the invalid-RB check, the multi-packet RB walk of 22000 and one packet per RB from AX210), gen2 TX queues (`iwl_txq_gen2_tx()`, byte-count table, `iwl_pcie_reclaim()`), and the gen2 pointer arithmetic (pointers wrap at `max_tfd_queue_size`, slots at the window) | `queue/` |
| Interrupts: `IrqHandle::take_irq` for MSI-X (FH/HW causes, the default vector's acknowledgement mask) and MSI/INTx (`CSR_INT` with Linux's "ack every disabled cause" workaround), the ICT table and its fold (`iwl_pcie_int_cause_ict()`), automask clear; `Irq` classifies ALIVE, RX per queue, SW/FH/HW errors, TOP fatal, RF-kill, CT-kill, reset-done | `irq.rs` |
| `Controller`: attach (`CSR_HW_REV`, `CSR_HW_RF_ID`), `init_pci` (ASPM L0s, LTR), `prepare_card_hw` (`PCI_OWN_SET` and the `WAKE_ME` retry ladder), `start_hw` (persistence bit, software reset, integrated-22000 power gating, APM init, MSI-X IVAR programming, RF-kill interrupt), `start_fw` (gen2 NIC init, the image copied page by page into caller DMA, context info v1 or v2 + IML, LTR workaround, CPU start, IML spin, restock at ALIVE, the alive wait and decode, error-table addresses from the file or the alive notification), the command channel (`submit_cmd`/`poll`/`send_cmd`), `alloc_txq`, `on_irq`, the ICT enable, `read_error_dump` (LMAC 1/2, UMAC, IML/ROM status through the device-memory and periphery windows), `force_nmi`/`sync_nmi`, `escalation`, `stop_device` (reset handshake, RX DMA stop, bus-master stop, software reset, ownership retaken, IVAR reprogrammed) | `ctrl.rs` |
| `iwl_trans_determine_restart_mode()` as a pure decision over a `RestartHistory`: the old and TOP ladders, `during_reset`, TOP fatal / TOP-reset-failed triggers, the `IWL_TRANS_RESET_OK_TIME` reset and the backoff rung | `recovery.rs` |
| `hw::errors!` vocabulary: the waits (`HwReady`, `PrepareCard`, `MacClock`, `NicAccess`, `MasterDisabled`, `Iml`, `Alive`, `Command`, `RxDmaIdle`, `ResetHandshake`, `Nmi`), `Invalid`, `Unsupported`, `Fault` (with `FwError`: `SwError`, `FhError`, `HwError`, `TopFatal`, `CommandTimeout`) | `error.rs` |

### Linux files covered

* `pcie/drv.c`: `iwl_hw_card_ids[]` (7000 and later), `iwl_pci_probe()`'s first stage.
* `pcie/trans.c`: `iwl_trans_pcie_sw_reset()`, `iwl_pcie_apm_config()`/`_init()`/`_stop_master()`, `iwl_pcie_set_hw_ready()`, `iwl_pcie_prepare_card_hw()`, the MSI-X cause lists and `iwl_pcie_conf_msix_hw()`/`_init_msix()`, `iwl_trans_pcie_clear_persistence_bit()`, `iwl_pcie_gen2_force_power_gating()`, `_iwl_trans_pcie_start_hw()`, the periphery accessors, `_iwl_trans_pcie_grab_nic_access()`/`release`, `iwl_trans_pcie_read_mem()`, `iwl_trans_pcie_sync_nmi()`, `iwl_pcie_activate_nic()`, `_iwl_pci_probe()`'s register reads.
* `pcie/trans-gen2.c`: `iwl_pcie_gen2_apm_init()`/`_apm_stop()`, `_iwl_trans_pcie_fw_reset_handshake()`, `_iwl_trans_pcie_gen2_stop_device()`, `iwl_pcie_gen2_nic_init()`, `iwl_trans_pcie_gen2_fw_alive()`, `iwl_pcie_set_ltr()`, `iwl_pcie_spin_for_iml()`, `iwl_trans_pcie_gen2_start_fw()` (without the TOP-reset re-entry).
* `pcie/ctxt-info.c`, `pcie/ctxt-info-v2.c`: `iwl_pcie_init_fw_sec()`, `iwl_pcie_ctxt_info_init()`, `iwl_pcie_ctxt_info_v2_alloc()`/`_kick()` (no debug destinations, no PNVM/reduce-power payloads).
* `pcie/tx-gen2.c`: `iwl_txq_gen2_set_tb()`, `iwl_pcie_gen2_update_byte_tbl()`, `iwl_txq_space()`, `iwl_txq_inc_wr_ptr()`, `iwl_txq_gen2_tx()`/`_build_tx()` (no A-MSDU/TSO building), `iwl_txq_dyn_alloc()`/`iwl_pcie_txq_alloc_response()`, `iwl_pcie_gen2_enqueue_hcmd()`.
* `pcie/tx.c`: `iwl_pcie_hcmd_complete()`, `iwl_pcie_cmdq_reclaim()`, `iwl_pcie_reclaim()`.
* `pcie/rx.c`: `iwl_pcie_rx_stop()`, `iwl_pcie_rxq_inc_wr_ptr()`, `iwl_pcie_restock_bd()`, `iwl_pcie_rxmq_restock()`, `iwl_pcie_free_bd_size()`/`used_bd_size()`/`rb_stts_size()`, `iwl_pcie_gen2_rx_init()`, `iwl_pcie_rx_handle_rb()`, `iwl_pcie_get_rxb()`, `iwl_pcie_rx_handle()`, `iwl_pcie_int_cause_ict()`, `iwl_pcie_reset_ict()`, the interrupt handlers' cause decoding.
* `pcie/internal.h`: the RX descriptor structures, `iwl_enable_*`/`iwl_disable_interrupts()`, `iwl_pcie_clear_irq()`, `iwl_txq_crosses_4g_boundary()`.
* `iwl-csr.h`, `iwl-fh.h`, `iwl-prph.h`, `iwl-config.h`, `cfg/{7000,8000,9000,22000,ax210,bz,sc,dr}.c`.
* `iwl-trans.c`/`.h`: `iwl_trans_force_nmi()`, `iwl_trans_determine_restart_mode()`, `struct iwl_rx_packet`, `iwl_trans_is_hw_error_value()`.
* `iwl-drv.c`, `fw/file.h`, `fw/img.[ch]`: `iwl_parse_tlv_firmware()`, `iwl_store_ucode_sec()`, the API/capability setters, `iwl_fw_lookup_*_ver()`, `iwl_fw_lookup_assert_desc()`.
* `fw/api/{cmdhdr,alive,ctxt-info,ctxt-info-v2,txq,datapath,commands}.h`, `mvm/fw.c` `iwl_alive_fn()`.
* `fw/dump.c`: the LMAC/UMAC error tables, `iwl_fwrt_dump_error_logs()` (LMAC, UMAC, IML).

Deviations from Linux, each deliberate:

* Every wait polls (Linux sleeps on wait queues its interrupt handler
  wakes). During `start_fw` the controller reads the ALIVE and error
  causes itself; the caller's interrupt handler leaves this device alone
  for its duration (or the caller drives `poll`/`on_irq` itself).
* RBs are a fixed pool in caller memory, re-posted as soon as their
  packets have been lent to the caller (Linux's page allocator, stolen
  pages and allocator work queue are not here); the RX descriptors are
  fenced even when the rounded write index does not move.
* The firmware image is copied into one caller buffer, each section page
  aligned (Linux allocates one coherent buffer per section); the paging
  sections stay in it until `stop_device`.
* MSI/INTx acknowledgement uses `CSR_INI_SET_MASK` as the enabled set
  (Linux acknowledges `~inta_mask`, which changes during boot).
* The ICT table belongs to the interrupt context: the caller zeroes it and
  calls `enable_ict` after `start_fw` (Linux's `iwl_pcie_reset_ict()` at
  alive does both).
* A send that times out, or sees a firmware error in the cause register,
  fails the controller and records `FwError::CommandTimeout`; Linux forces
  an NMI and dumps. `sync_nmi` is the caller's to call.
* The TFD of a reclaimed frame is not pointed at an "invalid TX command"
  buffer (`iwl_txq_set_tfd_invalid_gen2()`).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map IWL, CSR bitfields, MSI-X cause table, periphery addresses
src/family.rs     MacCfg / BaseParams rows, FamilyInfo behaviour rows, CfgFlags
src/quirks.rs     PCI_TABLE (iwl_hw_card_ids[]), board_for
src/wire/         tlv (FwFile, Image, Tlvs), cmd, alive, ctxt, tfd, rx, txq, fw_error
src/queue/        TfdPointers; cmdq (CmdQueue), rxq (RxQueue, Packet), txq (TxQueue)
src/irq.rs        IntMode, Irq, IrqHandle, Ict, ict_to_inta
src/recovery.rs   Escalation, RestartHistory, RestartPolicy
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, Controller, Inbound
src/error.rs      hw::errors! table, FwError
src/proofs.rs     Kani harnesses
model/            pure-iwlwifi-model: IwlModel (sim::Device + DwordRegs), ModelConfig, Gen, Fault,
                  synthetic_firmware, pci_config
```

Who owns what (the execution model of `ARCHITECTURE.md`):

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M, D>`: registers, state, the command queue, RX queue 0, the boot buffer (context info / periphery scratch), the restart history (1520 bytes over `ZeroMmio` + `HostDma`) | `start_hw`/`start_fw`/`send_cmd`/`alloc_txq`/`read_error_dump`/`sync_nmi`/`stop_device` (`async`); `submit_cmd`, `poll`, `on_irq`, `escalation` (sync, no waiting) |
| data | `TxQueue<M, D>` per firmware queue: TFD ring, command buffers, byte-count table, a register handle for `HBUS_TARG_WRPTR` | `transmit`, `reclaim`, `state`/`restore` (sync, `B: Barrier`) |
| irq | `IrqHandle<M>` (`Clone`), and in MSI mode the `Ict<D>` table | `take_irq` / `take_irq_ict`, `mask`, `clear_automask` (no `hal`) |

Received packets (command responses, notifications, frames) arrive
through `Controller::poll` as `Inbound` values lending the RB's bytes
(`Packet` is a `ByteSource`); the caller copies what it keeps.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::tlv` (firmware file) | T3 | proptests: the walk equals a direct model of Linux's loop on any bytes (TLVs and the error), writer/walker round trip, parsing is total, section partition at the separators; unit tests of every per-type length and value check; Kani `tlv_walk_stays_in_bounds`, `padded_aligns`, `split_counts_partition` |
| `queue::TfdPointers` | T3 | proptest against a FIFO model (push, reclaim, capacity), restore round trip; Kani `tfd_pointers_push`, `tfd_pointers_reclaim`, `txq_space_bounded` |
| `wire::{tfd, rx, cmd, alive, ctxt, txq, fw_error}` | T3 | proptests: byte-count entries decode, `txq_space` against a model, 4 GiB boundary, RX descriptors of every format round trip, closed counts, sequence/header/command-id round trips, alive v3/v8 round trip and total decode, context info v2 round trip, queue allocation commands (versions 0/3/4) and responses round trip, error tables round trip, the reported error follows Linux's first log; Kani `byte_count_entry_decodes`, `rx_descriptors_round_trip`, `seq_and_header_round_trip`, `packet_offsets_advance_aligned` |
| `irq` | T3 | unit tests (MSI-X acknowledgement, MSI, Bz `SW_ERR`, ICT collection and wrap); proptest of the ICT fold; Kani `ict_fold_layout`, `fw_error_iff_error_cause`, `ivar_indices_in_range` |
| `recovery` | T3 | unit test of the ladder (climb, backoff, reset after quiet, `during_reset`, TOP triggers); Kani `restart_ladder_is_bounded` |
| `family`, `quirks`, `regs` | T1 | the family ladders against Linux's comparisons, command-queue sizes, LTR rows; 300 PCI rows resolve as Linux's first-match does, no duplicates; field positions against `iwl-csr.h` |
| `queue::{cmdq, rxq, txq}` | T1 | unit tests: TFD contents of short, long and no-copy commands, full queue, response reclaim (and skipped commands); restock, multi- and single-packet RBs, invalid RB ids, geometry checks for each format; transmit/reclaim, byte-count units per family, the 3-slot reserve, state restore |
| `ctrl::Controller` against the model | T2 | `tests/bringup.rs` (8: AX210/AX200/Bz to alive with their register sequences, stop + restart with the reset handshake, the 9000 family refused at `start_fw`, RF-kill, `init_pci`, events), `tests/commands.rs` (7: echo on each generation, command-queue wrap-around, the sync primitives without an executor, notifications, TX queue allocation v0 and v3/v4 with frames echoed and reclaimed, transmit before allocation), `tests/faults.rs` (13: firmware assert → interrupt → error dump → escalation → software reset on each generation, forced NMI, DMA hardware error, unanswered command, a firmware error ending a command wait, a bad RB id, a bad alive status, no alive, a ROM rejecting the image, the ME holding the NIC (waited out, and too long), RF-kill toggle, MSI with the ICT table, removal mid-run), `tests/prop.rs` (echo of random payloads at random queue positions; random frames and reclaims; on all three generations) |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` clean over bring-up, an echo, TX queue allocation, a frame sent, echoed and reclaimed, and stop, on AX200, AX210 and Bz with MSI-X and AX210 with MSI + ICT; surprise removal at every one of the register accesses of attach + `start_hw` + `start_fw` + an echo (on all three generations) ends `Gone` (or `Ok` having lost no reads), never a panic or hang |
| futures | T1 | `tests/send.rs`: every control future `Send` over `ZeroMmio` + `HostDma` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; the demo runs under wasmtime; Miri clean on the unit, bring-up, command and fault tests (`PROPTEST_CASES=4 MIRIFLAGS=-Zmiri-disable-isolation miri test -p pure-iwlwifi --lib --test bringup --test commands --test faults`) |

Counts: 58 unit tests (23 of them proptests), 35 scenario/property/audit
tests, 1 model unit test, 14 Kani harnesses (`scripts/kani.sh -p iwlwifi`:
all verified).

The audit found one ordering gap while the crate was written: RX
descriptors re-posted without moving the rounded write index were followed
by an ordered register write (`CSR_GP_CNTRL`) with no fence; `RxQueue`
now fences whenever it wrote descriptors. The removal sweep found the
RF-kill and MSI-X mask reads that took an all-ones value for data; they
now report `Gone`.

### Control-future sizes

Measured by `tests/send.rs` (`Controller<ZeroMmio, HostDma>`, `NopHal`):
`prepare_card_hw` 1048 bytes, `start_hw` 1720, `start_fw` 1608, `send_cmd`
904, `alloc_txq` 1032, `read_error_dump` 1504, `sync_nmi` 912,
`stop_device` 1168.

### Benchmarks

`benches/datapath.rs`: a frame onto a TX queue and its reclaim, a command
onto the command queue and its completion, the interrupt decode, the ICT
fold, the firmware-file walk and parse (32 sections). Not run as part of a
change; no numbers recorded yet.

## Integrating

```text
probe:
  cfg  = Config::for_pci(PciKey::read_from(&pci))?               // None: not in iwl_hw_card_ids[]
  cmdq = CmdQueue::new(tfds, cmd_bufs, cfg.mac.cmd_queue_size(), cfg.mac.base.max_tfd_queue_size, 0)?
  rxq  = RxQueue::new(rings, pool, cfg.mac.info().rx, 0, cfg.rx_queue_size, rbs, cfg.rb_size)?
  ctrl = Controller::new(bar0, cmdq, rxq, boot, cfg)?;  ctrl.init_pci(&pci)
  fw   = ctrl.parse_firmware(blob)?                                // the caller's iwlwifi-*.ucode
  ctrl.start_hw(hal).await?
up:
  alive = ctrl.start_fw(hal, &fw, UcodeType::Regular, &mut dram, deliver).await?
  (MSI) ict.reset(); ctrl.enable_ict(hal, ict.bus_addr())
  op mode: ctrl.send_cmd(hal, id, payload, &mut resp, deliver).await? ...
  q = TxQueue::new(ctrl.mmio_handle(), tfds, cmds, bc, n, cfg.mac)?
  qid = ctrl.alloc_txq(hal, &mut q, sta_mask, tid, fw.cmd_ver(DATA_PATH, SCD_QUEUE_CONFIG_CMD, 0), deliver).await?
interrupt: i = irq.take_irq(); a = ctrl.on_irq(hal, i); if a.poll_rx { ctrl.poll(hal, deliver)? }; irq.clear_automask(v)
data: q.transmit(hal, &tx_cmd, len, &frags)?; on the TX response: q.reclaim(ssn)
error: dump = ctrl.read_error_dump(hal).await?; match ctrl.escalation(now, during_reset) {
         SwReset => { ctrl.stop_device(hal).await; ctrl.start_fw(..).await }, Reprobe | FuncReset | ProdReset | .. => bus owner, Backoff => wait }
down: ctrl.stop_device(hal).await; ctrl.into_buffers(); q.into_buffers()
```

## Toward shared wireless crates

Nothing here is 802.11: the TX command, the 802.11 header inside it and
the received frames are the op mode's bytes. What a `spec/ieee80211`
crate could take from the other wave-7 lanes and serve this one:

* frame control / sequence control field codecs (what `iwl_txq_gen2_build_tfd()`
  reads to decide A-MSDU building and header padding, which this
  transport leaves to the caller: it pads the TX command to 4 bytes
  always);
* a radiotap-like RX status (what `REPLY_RX_MPDU_CMD`'s descriptor carries
  before the frame);
* QoS TID / access-category mapping (the TX FIFO enums of `fw/api/txq.h`).

The firmware-load shape (a file of typed sections copied into
page-aligned DMA, a boot structure naming them, an alive message) recurs
in mt76, rtw89 and ath11k; a shared "firmware DRAM map" helper would be a
`hw`-level candidate only once two of them use the same layout, which
they do not today.

## Known gaps

* **Families**: 7000 and 8000 bind in the PCI table but cannot attach
  (single-queue RX is refused by `RxQueue`); 9000 attaches and starts
  (`start_hw`) but its firmware is section-loaded through the FH service
  channel (`iwl_pcie_load_given_ucode*()`), which is not implemented, so
  `start_fw` returns `Unsupported::Family`. The gen1 TX path (TFDs with
  36-bit TBs, the scheduler in the periphery) is not here.
* The second-stage device table (`iwl_dev_info_table`: RF configuration,
  firmware file names, marketing names, `num_rbds` by RF) and
  `map_crf_id()` are the op mode's; `Config::rx_queue_size` defaults to
  the usual RF's count per family.
* No PNVM / reduce-power / UEFI payloads (`iwl_trans_pcie_ctx_info_v2_load_pnvm()`
  and friends), no firmware debug destinations (`IWL_PRPH_SCRATCH_EDBG_*`,
  `iwl_pcie_apply_destination()`), no IMR copy, no D3/WoWLAN
  suspend/resume, no TOP reset (Sc and later: the scratch flag and the
  `RESET_DONE` re-entry), no runtime PM.
* RSS RX queues beyond queue 0 (configured by the op mode's
  `RFH_QUEUE_CONFIG_CMD`) can be built from `RxQueue` but the controller
  only owns queue 0; the MSI-X layout is "everything on the default
  vector, RX queue 0 on vector 0".
* A-MSDU / TSO building (`iwl_txq_gen2_build_tx_amsdu()`), the TX
  watchdog (`stuck_timer`), queue freeze, `wait_txq_empty`, queue
  removal commands.
* The 7260/3160 `host_interrupt_operation_mode` oscillator workaround and
  `lp_xtal_workaround` (7000-only).
* `RxQueue` exposes its indices but no `restore`: its state includes the
  set of RBs the device holds.
* The model emulates one MSI-X vector (everything asserted on vector 0),
  answers commands immediately, and never fragments RX packets across RBs.
