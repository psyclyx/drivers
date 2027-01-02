# halos-iwlwifi

A pure, verified, `no_std` host-side PCIe transport for Intel Wi-Fi NICs,
and for the 8000 family (8260, 8265) the op mode above it:
the hardware knowledge of Linux `drivers/net/wireless/intel/iwlwifi`
(`pcie/`, `iwl-trans.*`, `iwl-drv.c`, `fw/file.h`, `fw/api/*`, `fw/dump.c`)
as plain values, with every effect behind a trait the caller implements. No
allocation, no locks, no atomics, no `unsafe`.

It is the layer an 802.11 MAC (Linux's `iwlmvm`/`iwlmld` op modes) talks
through: it identifies the NIC, takes it from the ME, powers it up, hands
the firmware image to the ROM (section by section through the FH service
channel on 7000, 8000 and 9000; as a context-info DRAM map from 22000 on),
waits for the firmware to report alive, and then carries host commands,
notifications and frames between the caller and the firmware. To it
frames are opaque bytes and `hw::Segment`s.

What the commands mean (NVM, PHY, scan, stations, keys, rates) is the op
mode's. `mvm/` is `iwlmvm`'s for a station on the 8000 family: `Mvm` owns
the controller and its queues, runs both firmware images, scans, joins an
access point, installs CCMP and BIP keys, scales rates, and carries
Ethernet frames out and deciphered 802.11 frames in. Authentication,
association and the key exchange stay the caller's. For other families the
whole op mode is the caller's.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the NIC model under `wasmtime`
(`model/examples/iwlwifi_wasm_demo.rs`). QEMU has no Intel Wi-Fi device:
the crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| The CSR and FH map with Linux's names and bits as a `hw::regs!` map `IWL` (`iwl-csr.h`; `iwl-fh.h`: the RFH trigger, the gen1 TX/RX DMA channel, service channel, keep-warm and `FH_MEM_CBBC_QUEUE` rows, `FH_UCODE_LOAD_STATUS`; the context-info boot registers), `bitfield!` types for `CSR_HW_IF_CONFIG_REG`, `CSR_INT`, `CSR_RESET`, `CSR_GP_CNTRL`, `CSR_HW_REV`, `CSR_HW_RF_ID`, the MSI-X FH/HW causes; the MSI-X IVAR cause table; the periphery addresses of `iwl-prph.h` and `iwl-scd.h` the transport touches (APMG, `RELEASE_CPU_RESET`, `LMPM_CHICK`, the scheduler, the 9000 RFH) | `regs.rs` |
| `struct iwl_mac_cfg` / `iwl_family_base_params` rows for every family from 7000 to Sc/Dr (`cfg/*.c`), and one `FamilyInfo` row per family naming every `device_family` branch of the transport as a value (boot kind: section load, secure section load, context info v1/v2; TFD format; RX descriptor format; NIC-access bits, reset register, NMI/handshake doorbell, CPU start, periphery mask, persistence register, `SW_ERR` position, LTR workaround, IML status registers) | `family.rs` |
| `iwl_hw_card_ids[]` for 7000 and later (300 rows, generated from `pcie/drv.c`) and `board_for` | `quirks.rs` |
| The firmware file: the TLV container and every length/value check of `iwl_parse_tlv_firmware()` without allocation (`FwFile`, `FwInfo`: API/capability bitmaps, CPU count, paging size, error-log pointers, debug-address TLVs, recovery info, command versions, IML, PNVM data); image sections split at the CPU1/CPU2 and paging separators exactly as `iwl_pcie_get_num_sections()` does; `notif_ver`/`cmd_ver` lookups; a file writer for tests and models | `wire/tlv.rs` |
| Command and packet headers (narrow, wide, sequence numbers, `struct iwl_rx_packet`, frame alignment), the alive notification (versions 3 and 6–8 as `iwl_alive_fn()` decodes them), context info v1 and v2 + periphery scratch encoders, both TFD layouts (`struct iwl_tfd` with 36-bit TBs, `struct iwl_tfh_tfd`) with their ring indexing and doorbell encodings, both byte-count tables (gen1: dwords + station, the mirror, invalidation), the RX descriptors and status of every format (the single queue's `addr >> 8` and its RB record, 9000/22000, AX210, Bz) and the RX DMA configuration words (`FH_MEM_RCSR_CHNL0_CONFIG_REG`, `RFH_RXF_DMA_CFG`, `RFH_GEN_CFG`), TX-queue allocation commands (version 0 and 3/4) and responses, `SCD_QUEUE_CFG` and the `scd_bug` start, the `struct iwl_tx_cmd_v6` fields the gen1 transport fills, the 9000 paging layout and `FW_PAGING_BLOCK_CMD`, LMAC/UMAC error tables and `iwl_fw_lookup_assert_desc()` | `wire/{cmd,alive,ctxt,tfd,rx,txq,paging,fw_error}.rs` |
| The command queue of both transports (`iwl_pcie_gen2_enqueue_hcmd()` / `iwl_pcie_enqueue_hcmd()`: wide header, or narrow for group 0 before 22000, the 20-byte first TB, the rest, no-copy segments; `iwl_pcie_cmdq_reclaim()`), the RX ring (`iwl_pcie_rxmq_restock()` / `iwl_pcie_rxsq_restock()`, `iwl_pcie_rx_handle()`, `iwl_pcie_get_rxb()` with the invalid-RB check for every format, the multi-packet RB walk before AX210 and one packet per RB from AX210), TX queues of both transports (`iwl_txq_gen2_tx()` / `iwl_trans_pcie_tx()`, byte-count tables, `iwl_pcie_reclaim()` with the gen1 invalidation), and the pointer arithmetic (pointers wrap at `max_tfd_queue_size`, slots at the window, gen1 TFDs at the pointer) | `queue/` |
| Interrupts: `IrqHandle::take_irq` for MSI-X (FH/HW causes, the default vector's acknowledgement mask) and MSI/INTx (`CSR_INT` with Linux's "ack every disabled cause" workaround), the ICT table and its fold (`iwl_pcie_int_cause_ict()`), automask clear; `Irq` classifies ALIVE, RX per queue, SW/FH/HW errors, TOP fatal, RF-kill, CT-kill, reset-done | `irq.rs` |
| `Controller`: attach (`CSR_HW_REV`, `CSR_HW_RF_ID`), `init_pci` (ASPM L0s, LTR), before 22000 `start_fw` (`iwl_pcie_nic_init()`: APM, VMAIN, the RX DMA through the FH or the RFH and its restock, the command queue, keep-warm buffer and scheduler; each section through the FH service channel in chunks of at most 128 KiB via a bounce buffer, `LMPM_CHICK` for the extended address space, the 7000's CPU2 header and `CSR_RESET` release or the 8000/9000 `RELEASE_CPU_RESET` + `FH_UCODE_LOAD_STATUS` handshake; the alive wait; `iwl_pcie_tx_start()` with the command queue's scheduler context; the paging blocks and `FW_PAGING_BLOCK_CMD`), `set_byte_count_tables`, `enable_txq` (DQA: the queue's TFD ring, the `scd_bug` start, `SCD_QUEUE_CFG`), the `apmg_wake_up_wa` command wake, the gen1 stop (TX FIFOs and DMA channels, RX channel, APMG clocks), `prepare_card_hw` (`PCI_OWN_SET` and the `WAKE_ME` retry ladder), `start_hw` (persistence bit, software reset, integrated-22000 power gating, APM init, MSI-X IVAR programming, RF-kill interrupt), from 22000 `start_fw` (gen2 NIC init, the image copied page by page into caller DMA, context info v1 or v2 + IML, LTR workaround, CPU start, IML spin, restock at ALIVE, the alive wait and decode, error-table addresses from the file or the alive notification), the command channel (`submit_cmd`/`poll`/`send_cmd`), `alloc_txq`, `on_irq`, the ICT enable, `read_error_dump` (LMAC 1/2, UMAC, IML/ROM status through the device-memory and periphery windows), `force_nmi`/`sync_nmi`, `escalation`, `stop_device` (reset handshake, RX DMA stop, bus-master stop, software reset, ownership retaken, IVAR reprogrammed) | `ctrl.rs`, `ctrl/gen1.rs` |
| `iwl_trans_determine_restart_mode()` as a pure decision over a `RestartHistory`: the old and TOP ladders, `during_reset`, TOP fatal / TOP-reset-failed triggers, the `IWL_TRANS_RESET_OK_TIME` reset and the backoff rung | `recovery.rs` |
| `hw::errors!` vocabulary: the waits (`HwReady`, `PrepareCard`, `MacClock`, `NicAccess`, `MasterDisabled`, `Iml`, `Alive`, `Command`, `RxDmaIdle`, `ResetHandshake`, `Nmi`), `Invalid`, `Unsupported`, `Fault` (with `FwError`: `SwError`, `FhError`, `HwError`, `TopFatal`, `CommandTimeout`) | `error.rs` |

### Linux files covered

* `pcie/trans.c` (before 22000): `iwl_trans_pcie_start_fw()`, `iwl_pcie_nic_init()`, `iwl_pcie_set_pwr()`, `iwl_pcie_load_given_ucode()`, `iwl_pcie_load_given_ucode_8000()`, `iwl_pcie_load_cpu_sections()` / `_8000()`, `iwl_pcie_load_section()`, `iwl_pcie_load_firmware_chunk()` / `_fh()`, `iwl_trans_pcie_fw_alive()`, `_iwl_trans_pcie_stop_device()`, `iwl_pcie_apm_stop()`.
* `pcie/rx.c` (before 22000): `iwl_pcie_rx_init()`, `iwl_pcie_rx_hw_init()`, `iwl_pcie_rx_mq_hw_init()`, `iwl_pcie_rxsq_restock()`, the single-queue `iwl_pcie_rx_stop()` and `iwl_pcie_get_rxb()`.
* `pcie/tx.c` (before 22000): `iwl_pcie_tx_init()`, `iwl_pcie_tx_start()`, `iwl_pcie_tx_stop()` / `_fh()`, `iwl_pcie_txq_alloc()`'s ring size, `iwl_pcie_gen1_tfd_set_tb()`, `iwl_pcie_txq_build_tfd()`, `iwl_pcie_txq_inc_wr_ptr()`, `iwl_pcie_enqueue_hcmd()`, `iwl_pcie_set_cmd_in_flight()` / `_clear_`, `iwl_trans_pcie_txq_enable()`, `iwl_trans_pcie_tx()`, `iwl_txq_gen1_update_byte_cnt_tbl()`, `iwl_txq_gen1_inval_byte_cnt_tbl()`.
* `iwl-scd.h`, `iwl-fh.h` (gen1 rows), `iwl-prph.h` (APMG, LMPM, WFPM, scheduler, RFH), `fw/paging.c` (`iwl_init_paging()`, `iwl_fill_paging_mem()`, `iwl_send_paging_cmd()`), `fw/api/paging.h`, `fw/api/tx.h` (`struct iwl_tx_cmd_v6_params`, `struct iwl_scd_txq_cfg_cmd`), `mvm/sta.c` `iwl_mvm_enable_txq()`, `iwl-trans.c` `iwl_trans_force_nmi()` (the pre-9000 `DEVICE_SET_NMI_REG` with its delay).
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
  buffer (`iwl_txq_set_tfd_invalid_gen2()` / `_gen1()`).
* Before 22000: every section passes through one bounce buffer in the
  caller's DMA memory (after the paging blocks) instead of a coherent
  buffer per section; the service channel's end-of-TFD cause is polled
  (with a firmware or DMA error ending the wait at once) instead of
  waking `ucode_write_waitq`.
* Before 22000: Linux points all 31 hardware queues' `FH_MEM_CBBC_QUEUE`
  at their rings in `iwl_pcie_tx_init()`; here the data queues are the
  caller's `TxQueue`s, so `enable_txq` writes a queue's register when it
  enables it (the command queue's at init, as Linux). The scheduler's
  byte-count tables are one caller allocation whose address the
  controller is told (`set_byte_count_tables`) and whose per-queue
  640-byte slices are the queues' own buffers.
* Before 22000: the `apmg_wake_up_wa` wake (7260/3160/7265) raises
  `MAC_ACCESS_REQ` when the first command goes out and drops it when the
  last response is in, without waiting for the clock (the firmware runs,
  so it is up); Linux polls for it in `iwl_pcie_set_cmd_in_flight()`.
* Before 22000: the gen1 TX command's scratch pointer and
  `TX_CMD_FLG_MH_PAD` are written into the slot's copy, as Linux does;
  the dword padding is always applied (Linux leaves A-MSDU subframes
  unaligned, which needs the 802.11 header the transport does not parse).
* The 9000 RFH's ring-size field is `log2(entries)` of the caller's
  ring; Linux always has 512 entries and writes `RFH_RXF_DMA_RBDCB_SIZE_512`.
* `WFPM_GP2`'s value before its preset is not read (a debug print in Linux).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map IWL (CSR + FH), CSR bitfields, MSI-X cause table, periphery and scheduler addresses
src/family.rs     MacCfg / BaseParams rows, FamilyInfo behaviour rows, CfgFlags
src/quirks.rs     PCI_TABLE (iwl_hw_card_ids[]), board_for
src/wire/         tlv (FwFile, Image, Tlvs), cmd, alive, ctxt, tfd (TfdFormat, TfdImage), rx, txq (ScdTxqCfg), paging, fw_error
src/queue/        TfdPointers; cmdq (CmdQueue), rxq (RxQueue, Packet), txq (TxQueue)
src/irq.rs        IntMode, Irq, IrqHandle, Ict, ict_to_inta
src/recovery.rs   Escalation, RestartHistory, RestartPolicy
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, Controller, Inbound
src/ctrl/gen1.rs  before 22000: section load, RX/TX DMA and scheduler setup, paging, enable_txq, gen1 stop
src/error.rs      hw::errors! table, FwError
src/proofs.rs     Kani harnesses
model/            halos-iwlwifi-model: IwlModel (sim::Device + DwordRegs), ModelConfig, Gen, Fault,
                  synthetic_firmware, firmware_for, pci_config; gen1.rs: the section-loading
                  ROM, FH/RFH RX, scheduler, gen1 TFDs, paging, the firmwares of 7000-9000
```

Who owns what (the execution model of `ARCHITECTURE.md`):

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M, D>`: registers, state, the command queue, RX queue 0, the boot buffer (context info / periphery scratch; the keep-warm buffer before 22000), the scheduler's byte-count table address (before 22000), the restart history (1640 bytes over `ZeroMmio` + `HostDma`) | `start_hw`/`start_fw`/`send_cmd`/`alloc_txq`/`enable_txq`/`read_error_dump`/`sync_nmi`/`stop_device` (`async`); `set_byte_count_tables`, `submit_cmd`, `poll`, `on_irq`, `escalation` (sync, no waiting) |
| data | `TxQueue<M, D>` per firmware (or, before 22000, hardware) queue: TFD ring, command buffers, byte-count table (before 22000 the queue's slice of the scheduler's tables), a register handle for `HBUS_TARG_WRPTR` | `transmit`, `reclaim`, `state`/`restore` (sync, `B: Barrier`) |
| irq | `IrqHandle<M>` (`Clone`), and in MSI mode the `Ict<D>` table | `take_irq` / `take_irq_ict`, `mask`, `clear_automask` (no `hal`) |

Received packets (command responses, notifications, frames) arrive
through `Controller::poll` as `Inbound` values lending the RB's bytes
(`Packet` is a `ByteSource`); the caller copies what it keeps.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::tlv` (firmware file) | T3 | proptests: the walk equals a direct model of Linux's loop on any bytes (TLVs and the error), writer/walker round trip, parsing is total, section partition at the separators; unit tests of every per-type length and value check; Kani `tlv_walk_stays_in_bounds`, `padded_aligns`, `split_counts_partition` |
| `queue::TfdPointers` | T3 | proptest against a FIFO model (push, reclaim, capacity), restore round trip; Kani `tfd_pointers_push`, `tfd_pointers_reclaim`, `txq_space_bounded` |
| `wire::{tfd, rx, cmd, alive, ctxt, txq, paging, fw_error}` | T3 | proptests: byte-count entries decode (both transports), gen1 TBs round-trip every 36-bit address and 12-bit length, the paging blocks partition any paging image, `txq_space` against a model, 4 GiB boundary, RX descriptors of every format round trip, closed counts, sequence/header/command-id round trips, alive v3/v8 round trip and total decode, context info v2 round trip, queue allocation commands (versions 0/3/4) and responses round trip, error tables round trip, the reported error follows Linux's first log; unit tests of the RX DMA configuration words, `SCD_QUEUE_CFG` and the `scd_bug` start; Kani `byte_count_entry_decodes`, `rx_descriptors_round_trip`, `seq_and_header_round_trip`, `packet_offsets_advance_aligned`, `gen1_tb_round_trips`, `gen1_byte_count_entry`, `paging_layout_partitions`, `legacy_descriptor_round_trips`, `scd_bug_and_gen1_doorbell` |
| `irq` | T3 | unit tests (MSI-X acknowledgement, MSI, Bz `SW_ERR`, ICT collection and wrap); proptest of the ICT fold; Kani `ict_fold_layout`, `fw_error_iff_error_cause`, `ivar_indices_in_range` |
| `recovery` | T3 | unit test of the ladder (climb, backoff, reset after quiet, `during_reset`, TOP triggers); Kani `restart_ladder_is_bounded` |
| `family`, `quirks`, `regs` | T1 | the family ladders against Linux's comparisons, command-queue sizes, LTR rows; 300 PCI rows resolve as Linux's first-match does, no duplicates; field positions against `iwl-csr.h`; `FH_MEM_CBBC_QUEUE`, the service-channel rows and the scheduler's per-queue addresses against `iwl-fh.h` / `iwl-scd.h` |
| `queue::{cmdq, rxq, txq}` | T1 | unit tests: TFD contents of short, long and no-copy commands, full queue, response reclaim (and skipped commands), gen1 TFDs at the pointer with narrow/wide headers and the 36-bit reach; restock, multi- and single-packet RBs, invalid RB ids, the single queue's posted-RB record, geometry checks for each format; transmit/reclaim, byte-count units per family, gen1 byte counts with mirror and invalidation, the scratch pointer and pad flag, the 3-slot reserve, state restore |
| `ctrl::Controller` against the model | T2 | `tests/bringup.rs` (7: AX210/AX200/Bz to alive with their register sequences, stop + restart with the reset handshake, RF-kill, `init_pci`, events), `tests/gen1.rs` (13: 7260/8260/9260 to alive: the section chunks, `CSR_RESET` release, the `FH_UCODE_LOAD_STATUS` sequence, a 140 000-byte section in two chunks, the RX DMA stocked before the load, paging blocks the model verifies; echo with narrow and wide headers across the 256-entry pointer wrap; hardware queues enabled with `SCD_QUEUE_CFG`, 70 frames each echoed and reclaimed with the model checking byte counts and scratch pointers; the `scd_bug` start; `enable_txq` refusals; stop + restart; MSI with the ICT; a ROM refusing a different image; `start_fw` without byte-count tables; assert → dump → escalation → restart; the pre-9000 NMI), `tests/commands.rs` (7: echo on each generation, command-queue wrap-around, the sync primitives without an executor, notifications, TX queue allocation v0 and v3/v4 with frames echoed and reclaimed, transmit before allocation), `tests/faults.rs` (13: firmware assert → interrupt → error dump → escalation → software reset on each generation, forced NMI, DMA hardware error, unanswered command, a firmware error ending a command wait, a bad RB id, a bad alive status, no alive, a ROM rejecting the image, the ME holding the NIC (waited out, and too long), RF-kill toggle, MSI with the ICT table, removal mid-run), `tests/prop.rs` (echo of random payloads at random queue positions; random frames and reclaims; on all six generations); the model's own tests (5) drive it with a host that breaks Linux's order (a section before `RELEASE_CPU_RESET`, a channel enabled without a pause or without access, an extended-address section without `LMPM_CHICK`, status bits out of order or incomplete, a 7000 released with a section missing, an RX index before the RX DMA) and check it refuses |
| `mvm::{cmd, nvm, phy_db, scan, rate, tx, rx, reorder}` | T1 | unit tests of every layout against `fw/api/*.h`'s sizes and fields, the command in front of a frame, CCMP removal, the climb and fall of the rate scaling on links of a given quality; proptests: the device's memory read in any pieces, no scan request, packet or answer panics, any answers leave a rate table the antennas can send, shuffled frames come out of the reorder buffer in order, each once |
| `mvm::op` against the model | T2 | `tests/mvm.rs` (13: both images and the calibration results between them, scans and their abort, joining with and without a beacon, management frames, enciphered frames both ways with packet numbers the model checks, duplicates and unknown keys dropped, block-ack sessions, leaving and joining again, restart after a dead firmware, RF-kill, a device without its memory); the model refuses commands of another size or order |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` clean over bring-up, an echo, TX queue allocation, a frame sent, echoed and reclaimed, and stop, on AX200, AX210 and Bz with MSI-X, AX210 with MSI + ICT, 7260 and 8260 with MSI, 9260 with MSI-X and with MSI (gen1: a hardware queue enabled, the frame's byte count invalidated at reclaim); surprise removal at every one of the register accesses of attach + `start_hw` + `start_fw` + an echo (on all six generations) ends `Gone` (or `Ok` having lost no reads), never a panic or hang |
| futures | T1 | `tests/send.rs`: every control future `Send` over `ZeroMmio` + `HostDma` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; the demo runs under wasmtime; Miri clean on the unit, bring-up, command, fault and gen1 tests (`PROPTEST_CASES=4 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-iwlwifi --lib --test bringup --test commands --test faults --test gen1`) |

Counts: 99 unit tests (33 of them proptests), 64 scenario/property/audit
tests, 5 model unit tests, 22 Kani harnesses (`scripts/kani.sh -p iwlwifi`:
all verified).

The audit found one ordering gap while the crate was written: RX
descriptors re-posted without moving the rounded write index were followed
by an ordered register write (`CSR_GP_CNTRL`) with no fence; `RxQueue`
now fences whenever it wrote descriptors. The removal sweep found the
RF-kill and MSI-X mask reads that took an all-ones value for data; they
now report `Gone`.

Bringing the gen1 transport up found two more. The gen1 reclaim writes
the freed slots' byte-count entries invalid and was followed, unfenced,
by an ordered register write; `TxQueue::reclaim` now takes the data
path's `Barrier` and fences after those writes (both transports' callers
pass it). The 7000 command wake read `CSR_GP_CNTRL` for its
read-modify-write after the device had gone and wrote the all-ones value
back; it now reports `Gone`.

### Control-future sizes

Measured by `tests/send.rs` (`Controller<ZeroMmio, HostDma>`, `NopHal`):
`prepare_card_hw` 1144 bytes, `start_hw` 1912, `start_fw` 2512 (it now holds
the section-load path and the paging command), `send_cmd` 1000, `alloc_txq`
1128, `enable_txq` 1112, `read_error_dump` 1600, `sync_nmi` 1024,
`stop_device` 1264.

### Benchmarks

`benches/datapath.rs`: a frame onto a TX queue and its reclaim (gen2 and
gen1), a command
onto the command queue and its completion, the interrupt decode, the ICT
fold, the firmware-file walk and parse (32 sections). Not run as part of a
change; no numbers recorded yet.

## Integrating

```text
probe:
  cfg  = Config::for_pci(PciKey::read_from(&pci))?               // None: not in iwl_hw_card_ids[]
  tfd  = cfg.mac.info().tfd                                          // TFD layout of the family
  cmdq = CmdQueue::new(tfd, tfds, cmd_bufs, cfg.mac.cmd_queue_size(), cfg.mac.base.max_tfd_queue_size, 0)?
  rxq  = RxQueue::new(rings, pool, cfg.mac.info().rx, 0, cfg.rx_queue_size, rbs, cfg.rb_size)?
  ctrl = Controller::new(bar0, cmdq, rxq, boot, cfg)?;  ctrl.init_pci(&pci)
  (7000-9000) ctrl.set_byte_count_tables(bc_tables)?            // scd_bc_tables_bytes(cfg.mac), 1 KiB aligned, < 2^36
  fw   = ctrl.parse_firmware(blob)?                                // the caller's iwlwifi-*.ucode
  ctrl.start_hw(hal).await?
up:
  alive = ctrl.start_fw(hal, &fw, UcodeType::Regular, &mut dram, deliver).await?
  (MSI) ict.reset(); ctrl.enable_ict(hal, ict.bus_addr())
  op mode: ctrl.send_cmd(hal, id, payload, &mut resp, deliver).await? ...
  q = TxQueue::new(ctrl.mmio_handle(), tfds, cmds, bc, n, cfg.mac)?
  qid = ctrl.alloc_txq(hal, &mut q, sta_mask, tid, fw.cmd_ver(DATA_PATH, SCD_QUEUE_CONFIG_CMD, 0), deliver).await?
  (7000-9000: bc = the queue's slice at scd_bc_offset(hw_queue))
  ssn = ctrl.enable_txq(hal, &mut q, ScdTxqCfg { scd_queue: hw_queue, tx_fifo, sta_id, tid, window, ssn, .. }, deliver).await?
interrupt: i = irq.take_irq(); a = ctrl.on_irq(hal, i); if a.poll_rx { ctrl.poll(hal, deliver)? }; irq.clear_automask(v)
data: q.transmit(hal, &tx_cmd, len, &frags)?; on the TX response: q.reclaim(hal, ssn)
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

Cohesion pass 5 looked for the 802.11 items across iwlwifi, ath11k,
mt76, rtw88 and rtw89 and lifted none: no driver parses an 802.11
header, and the RX status, TX status and queue fields each carries are
vendor codes, so a `spec/ieee80211` would have no two consumers until a
MAC layer exists.

## Known gaps

* Before 22000: aggregation queues (`iwl_trans_pcie_txq_enable()` with a
  scheduler configuration: the RA/TID map, `SCD_AGGR_SEL`, chain
  building), shared-queue mode, the
  `iwl_pcie_txq_check_wrptrs()` / `STATUS_TPOWER_PMI` wake for NICs
  without shadow registers (every 7000-9000 row has them), firmware debug
  destinations (`iwl_pcie_apply_destination()`), and the D3 resume flow
  (`iwl_trans_pcie_d3_resume()`'s `iwl_pcie_tx_reset()`).
* The op mode has not run on a device yet, only against the model. It
  sends no aggregates (it receives them), uses 20 MHz and HT rates only
  (no VHT), and has no SAR or other BIOS power tables, no reduced power
  for Bluetooth, no U-APSD, no wake-on-WLAN, one interface and no access
  point, P2P, TDLS or monitor mode. `mvm/mod.rs` has the list. It refuses
  firmware whose commands look different (`Caps::of`).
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
