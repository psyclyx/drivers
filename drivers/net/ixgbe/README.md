# halos-ixgbe

A pure, verified, `no_std` driver for Intel's ixgbe 10 GbE family: the
82599, X540, X550 and the X550EM_x/X550EM_a SoC MACs. It carries the
hardware knowledge of Linux `drivers/net/ethernet/intel/ixgbe/` (the
per-generation reset variants, the `SW_FW_SYNC` semaphore protocols, NVM
access through `EERD` or the firmware host interface and the three NVM
checksums, SFP+ module identification over the bit-banged I2C bus and the
82599 module init sequence, the `AUTOC` link machine, the X540/X550
clause-45 PHY link setup, the advanced descriptors with checksum and TSO
offload, multiple queues with RSS, the MSI-X `IVAR` layout, the service
task's link and module handling, the counters) without the kernel:
`#![no_std]`, `#![forbid(unsafe_code)]`, no allocation, no locks, no
interior mutability. Model-only (QEMU has no ixgbe): `halos-ixgbe-model`
is an 82599 with an SFP+ cage, an X540/X550 with the internal PHY, or an
X550EM, by PCI id.

## Scope

| Area | Implemented |
|------|-------------|
| Identity | `ixgbe_pci_tbl` for 82599 (16 ids), X540 (2), X550 (2), X550EM_x (6), X550EM_a (9); the 82598 ids are recognised and refused (`Unsupported::Mac82598`) |
| Per-generation data | one `MacInfo` row per `MacType` (`quirks::MacType::info`): table sizes, queue/vector counts, packet buffer, ring limits, RETA size and queue width, the reset variant (`ResetInfo`), NVM access, checksum layout, semaphore protocol, the `IXGBE_BY_MAC` register offsets (`MacRegs`), the I2C pin layout (`I2cLayout`), I2C retries, `RLPML`, the 82599 zero-UDP-checksum erratum, gen2 start, the `GPIE`/`EIMS` SDP bits |
| Reset | `ixgbe_reset()` → `init_hw`: stop the adapter (Rx off, interrupts masked, all 128 Tx/Rx queues flushed), PCIe primary disable with the double reset it asks for, Tx-pending flush, PHY/module initialisation, `CTRL.RST`/`LNK_RST` (link state decides; X540+ under the PHY semaphore), self-clear wait, settle (50/100 ms), X540 `RXPBSIZE`, 82599 `AUTOC`/`AUTOC2` store/restore, permanent address, receive addresses; `start_hw`: copper PHY identification, VFTA, counters, `NS_DIS`, gen2 rate limiters; default MAC filter |
| Semaphores | 82599 `SWSM.SMBI`/`SWESMBI` + `GSSR` (firmware bits `<< 5`, release-and-look-once on `SMBI` timeout, blocking bits cleared after the bound); X540+ `SWSM.SMBI` + `SW_FW_SYNC.REGSMP` (`FLASH_SM` hardware bit, `SW_MNG_SM`, I2C bits, forced acquisition when firmware never releases, software bits cleared when another driver never does, 5 ms settles); X550EM_a register offsets |
| NVM | `EERD` (82599; `intel_eth::nvm::Eerd` over ixgbe's offset), `EERD` under `EEP_SM` (X540), firmware shadow-RAM reads through `FLEX_MNG`/`HICR` (X550+, `ixgbe_hic_unlocked()`); the generic, X540 and X550 checksums as one pure walk (`nvm::Walk`); device capabilities; the 82599 LESM check; the SFP+ PHY init list |
| SFP+ | the SFF-8472 identification bytes read over bit-banged I2C (`ixgbe_read_i2c_byte_generic_int()` and every helper, timings, clock stretching, ACK, bus clear, retries, the X550 output-enable dance), classification into Linux's module types and vendors with its support policy (`ALLOW_ANY_SFP`, `allow_unsupported_sfp`), multispeed detection, the 82599 init sequence into `CORECTL` under `MAC_CSR_SM` and "restart DSP and set SFI mode"; hot plug through the service task (`ixgbe_sfp_detection_subtask()`, `ixgbe_sfp_link_config_subtask()`) and the module-present SDP interrupt; `ixgbe_get_module_info()` (`ixgbe_ethtool.c`: SFF-8079 or SFF-8472, through `sff::module_info`) |
| Link | `LINKS` decode (10G/1G/100M; 2.5G/5G on X550; 10M on the X550EM_a 1G-T ids); 82599 `AUTOC` capabilities and `ixgbe_setup_mac_link_82599()` (KX4/KX/KR support bits, 1G/10G SFI switch), `prot_autoc_write` with LESM, `ixgbe_reset_pipeline_82599()`, the KX autonegotiation wait; X540/X550 clause-45 PHY: identification (address scan, ids, extended ability), speed ability, the 10G/5G/2.5G/1G/100M advertisement, autonegotiation restart, firmware veto (`MMNGC.MNG_VETO`); the watchdog's link update with `IXGBE_TRY_LINK_TIMEOUT` and `LSC` masking |
| Data path | advanced Tx data/context descriptors (`intel_eth::desc`): checksum and TSO contexts, VLAN insertion, 16 KiB chunks, `PAYLEN`/`POPTS` on the first descriptor only, `EOP|RS` on the last, the three-descriptor gap; Rx with ixgbe's status/error bits, frame-error drop, checksum verdict (IP error, `L4CS`, the 82599 UDP erratum, VXLAN outer header), RSS hash and L4 type, VLAN tag, multi-buffer frames; queue state for moving queues between contexts (`QueueState`, `from_parts`) |
| Configure | packet buffers (`ixgbe_set_rxpba_generic()`), receive mode (`FCTRL`, the PF pool's `VMOLR`, secondary unicast RARs, MTA, VLAN filtering), VLAN 0, `MTQC` under the arbiter, `DMATXCTL.TE`, Tx rings with `TXDCTL` thresholds and the enable wait, `PSRTYPE`, `RDRXCTL`, `RFCTL`, RSS (key, 128- or 512-entry table through `ERETA`, `MRQC`, `RXCSUM.PCSD`), `MHADD`/`JUMBOEN`, Rx rings (`SRRCTL`, drop enable, per-queue VLAN strip), the 82599 security-path quiesce around `RXEN` |
| Interrupts | `GPIE`, `IVAR`/`IVAR_MISC`, `EITR`, `EIAC`, `EIMS`/`EIMS_EX`, legacy/MSI `EIAM`; `IrqHandle::take_irq` (the 82598 errata mask for legacy, the 82599 `EICS` read for MSI-X other, `LSC` masked until the watchdog looks, ECC acknowledged), `on_irq` (link, module, multispeed events) |
| Statistics | `ixgbe_update_stats()`'s order: `CRCERRS`, `MPC` per buffer, per-queue packet/byte counters, `GPRC` less missed, the 36-bit octet counters, the tail, the error counters; `Gone` checked before and after |

### Linux files covered

| File | Functions |
|------|-----------|
| `ixgbe_main.c` | `ixgbe_pci_tbl`, `ixgbe_sw_init()` (flags), `ixgbe_reset()`, `ixgbe_configure()`, `ixgbe_configure_pb()`, `ixgbe_set_rx_mode()`, `ixgbe_restore_vlan()`, `ixgbe_configure_tx()`, `ixgbe_setup_mtqc()`, `ixgbe_configure_tx_ring()`, `ixgbe_configure_rx()`, `ixgbe_setup_psrtype()`, `ixgbe_setup_rdrxctl()`, `ixgbe_setup_mrqc()`, `ixgbe_setup_reta()`, `ixgbe_store_reta()`, `ixgbe_store_key()`, `ixgbe_set_rx_buffer_len()`, `ixgbe_configure_rx_ring()`, `ixgbe_configure_srrctl()`, `ixgbe_rx_desc_queue_enable()`, `ixgbe_set_rx_drop_en()`, `ixgbe_vlan_strip_enable()`, `ixgbe_up_complete()`, `ixgbe_down()`, `ixgbe_disable_rx_queue()`, `ixgbe_setup_gpie()`, `ixgbe_set_ivar()`, `ixgbe_configure_msix()`, `ixgbe_configure_msi_and_legacy()`, `ixgbe_write_eitr()`, `ixgbe_irq_enable()`, `ixgbe_irq_enable_queues()`, `ixgbe_irq_disable()`, `ixgbe_intr()`, `ixgbe_msix_other()`, `ixgbe_check_lsc()`, `ixgbe_service_task()`, `ixgbe_sfp_detection_subtask()`, `ixgbe_sfp_link_config_subtask()`, `ixgbe_watchdog_update_link()`, `ixgbe_non_sfp_link_config()`, `ixgbe_update_stats()`, `ixgbe_tso()`, `ixgbe_tx_csum()`, `ixgbe_tx_cmd_type()`, `ixgbe_tx_olinfo_status()`, `ixgbe_tx_map()`, `ixgbe_clean_tx_irq()`, `ixgbe_clean_rx_irq()`, `ixgbe_rx_checksum()`, `ixgbe_rx_hash()`, `ixgbe_cleanup_headers()` |
| `ixgbe_common.c` | `ixgbe_init_hw_generic()`, `ixgbe_start_hw_generic()`, `ixgbe_start_hw_gen2()`, `ixgbe_clear_hw_cntrs_generic()`, `ixgbe_get_mac_addr_generic()`, `ixgbe_set_lan_id_multi_port_pcie()`, `ixgbe_stop_adapter_generic()`, `ixgbe_disable_pcie_primary()`, `ixgbe_clear_tx_pending()`, `ixgbe_read_eerd_buffer_generic()`, `ixgbe_poll_eerd_eewr_done()`, `ixgbe_get_eeprom_semaphore()`, `ixgbe_release_eeprom_semaphore()`, `ixgbe_calc_eeprom_checksum_generic()`, `ixgbe_validate_eeprom_checksum_generic()`, `ixgbe_set_rar_generic()`, `ixgbe_clear_rar_generic()`, `ixgbe_init_rx_addrs_generic()`, `ixgbe_mta_vector()`, `ixgbe_update_mc_addr_list_generic()`, `ixgbe_acquire_swfw_sync()`, `ixgbe_release_swfw_sync()`, `ixgbe_disable_rx_buff_generic()`, `ixgbe_enable_rx_buff_generic()`, `ixgbe_disable_rx_generic()`, `ixgbe_enable_rx_generic()`, `ixgbe_set_vmdq_generic()`, `ixgbe_clear_vmdq_generic()`, `ixgbe_clear_vfta_generic()`, `ixgbe_set_vfta_generic()` (the `VFTA` half), `ixgbe_check_mac_link_generic()`, `ixgbe_get_device_caps_generic()`, `ixgbe_set_rxpba_generic()`, `ixgbe_hic_unlocked()` |
| `ixgbe_82599.c` | `ixgbe_reset_hw_82599()`, `ixgbe_start_hw_82599()`, `ixgbe_setup_sfp_modules_82599()`, `prot_autoc_read_82599()`, `prot_autoc_write_82599()`, `ixgbe_get_link_capabilities_82599()`, `ixgbe_get_media_type_82599()`, `ixgbe_setup_mac_link_82599()`, `ixgbe_reset_pipeline_82599()`, `ixgbe_verify_lesm_fw_enabled_82599()`, `ixgbe_enable_rx_dma_82599()`, `ixgbe_enable_tx_laser_multispeed_fiber()` |
| `ixgbe_x540.c` | `ixgbe_get_invariants_X540()`, `ixgbe_reset_hw_X540()`, `ixgbe_start_hw_X540()`, `ixgbe_init_eeprom_params_X540()`, `ixgbe_read_eerd_X540()`, `ixgbe_read_eerd_buffer_X540()`, `ixgbe_calc_eeprom_checksum_X540()`, `ixgbe_validate_eeprom_checksum_X540()`, `ixgbe_acquire_swfw_sync_X540()`, `ixgbe_release_swfw_sync_X540()`, `ixgbe_get_swfw_sync_semaphore()`, `ixgbe_release_swfw_sync_semaphore()` |
| `ixgbe_x550.c` | `ixgbe_X550_info`/`_X550EM_x_info`/`_x550em_a_info` and their `mvals`, `ixgbe_init_eeprom_params_X550()`, `ixgbe_read_ee_hostif_X550()`, `ixgbe_read_ee_hostif_buffer_X550()`, `ixgbe_calc_checksum_X550()`, `ixgbe_checksum_ptr_x550()`, `ixgbe_validate_eeprom_checksum_X550()`, `ixgbe_reset_hw_X550em()` (the common part) |
| `ixgbe_phy.c` | `ixgbe_identify_phy_generic()`, `ixgbe_probe_phy()`, `ixgbe_get_phy_id()`, `ixgbe_get_phy_type_from_id()`, `ixgbe_check_reset_blocked()`, `ixgbe_read_phy_reg_mdi()`, `ixgbe_write_phy_reg_mdi()`, `ixgbe_read_phy_reg_generic()`, `ixgbe_write_phy_reg_generic()`, `ixgbe_setup_phy_link_generic()`, `ixgbe_setup_phy_link_speed_generic()`, `ixgbe_get_copper_speeds_supported()`, `ixgbe_get_copper_link_capabilities_generic()`, `ixgbe_identify_module_generic()`, `ixgbe_identify_sfp_module_generic()`, `ixgbe_get_sfp_init_sequence_offsets()`, `ixgbe_read_i2c_eeprom_generic()`, `ixgbe_read_i2c_byte_generic_int()`, `ixgbe_i2c_start()`, `ixgbe_i2c_stop()`, `ixgbe_clock_in_i2c_byte()`, `ixgbe_clock_out_i2c_byte()`, `ixgbe_get_i2c_ack()`, `ixgbe_clock_in_i2c_bit()`, `ixgbe_clock_out_i2c_bit()`, `ixgbe_raise_i2c_clk()`, `ixgbe_lower_i2c_clk()`, `ixgbe_set_i2c_data()`, `ixgbe_get_i2c_data()`, `ixgbe_i2c_bus_clear()` |
| `ixgbe_type.h`, `ixgbe_phy.h`, `ixgbe.h` | register offsets and bits (`regs`), descriptor bits, SFF bytes, PHY ids, timeouts |

## Layout and ownership

```
src/
  lib.rs     Layers, Who owns what, Concurrency, Waiting, Lifecycle, Wiring
  regs.rs    hw::regs! map IXGBE (one row per IXGBE_BY_MAC offset), bitfields, per-queue helpers, stats offsets
  wire/      tx (intel_eth's codec + CC), rx (ixgbe status/error, checksum verdict), sfp (classification over `sff`), hostif (shadow-RAM read)
  tx.rs rx.rs   the data path; QueueState/from_parts
  irq.rs     EICR decode, IVAR placement, EIMS masks, IrqHandle
  rss.rs     key, 128/512-entry table, MRQC
  mac.rs     RAR/MPSAR, MTA, VFTA
  link.rs    LinkSpeeds, LINKS decode, the 82599 AUTOC machine (Autoc82599)
  phy.rs     Phy: clause-45 copper PHY, SFP module identification, the init sequence
  mdio.rs    MSCA/MSRWD cycles        i2c.rs   bit-banged I2CCTL
  nvm.rs     Nvm (EERD / host interface), the checksum Walk, NVM tables
  sem.rs     Semaphore (GSSR / X540 SW_FW_SYNC)
  stats.rs   Stats, intel_eth::reads! tables
  ctx.rs     Hw: the borrowed regs/hal/timeouts/MacInfo context
  ctrl.rs    Controller, Config, Timeouts, Retries, Detected, State
  quirks.rs  ids, MacType, MacInfo rows, MediaType, LinkKind, Quirks
  error.rs   hw::errors! vocabulary (shared rows take intel_eth's values)
  proofs.rs  Kani harnesses
model/       halos-ixgbe-model (82599 SFP+, X540, X550, X550EM)
```

* control context: one `Controller<M>`: the register handle, `Semaphore`,
  `Nvm`, `Phy` (with the SFP module), `Mac`, the 82599 `AUTOC` state
  (`Autoc82599`: the NVM's `orig_autoc`, LESM), `Detected` (port, double
  reset, device capabilities, LESM, reset incomplete), link and
  service-task state (Linux's `NEED_LINK_UPDATE`, `SEARCH_FOR_SFP`,
  `SFP_NEEDS_RESET`, `NEED_LINK_CONFIG` flags as four booleans), counters.
* data context: one `TxQueue<M, D>` / `RxQueue<M, D>` per hardware queue
  (up to 128): descriptor memory and its own doorbell register. A queue
  moves between contexts as its buffer plus a `QueueState`.
* irq context: any number of `IrqHandle<M>`: register handle, mode, MAC,
  the non-queue mask; `take_irq` needs no `hal` and no controller.

Linux's `struct ixgbe_hw` with its `mac.ops`/`phy.ops`/`eeprom.ops`
tables and `mvals` array became data: the `MacInfo` row says which
variant of each sequence runs, and each component holds only its own
state.

### Sharing with the igb/igc/e1000e family (`intel-eth`)

Reused as is: the advanced Tx data/context descriptor codec and the Rx
read/write-back byte layout (`intel_eth::desc`; ixgbe's layout is igb's
bit for bit, only the Rx error bits moved), the `EERD` word transaction
(`intel_eth::nvm::Eerd` with ixgbe's `EERD` offset) and `check_range`,
`mac_from_rar`, the `RAR` words, the multicast hash and `MTA` position and
the `VFTA` index (`intel_eth::filters`), the RSS key packing and `RETA`
byte placement (`intel_eth::rss`), the shared `Eerd`/`Swsm`/`Rah` register
types. Lifted (additive): `intel_eth::stats::Read` is now generic over the
counter struct (`Read<S = HwStats>`), with `reads![in Type; ..]` and a
free `accumulate`, so ixgbe's `Stats` uses the same table mechanism;
igb/igc/e1000e are unchanged.

Not shared, and why: `intel_eth::sem::Semaphore` hard-codes the `e1000`
offsets and protocol; ixgbe's differs in substance (firmware bits `<< 5`,
release-and-look-once on `SMBI`, the X540 `REGSMP` register semaphore,
forced acquisition), so `sem.rs` is ixgbe's. `intel_eth::itr` is igb's
moderation algorithm, not ixgbe's (see gaps). The SFF-8472 vocabulary
(page addresses, field offsets, identifier and compliance codes,
`module_info`) is the `sff` spec crate's, shared with igb; `wire::sfp`
keeps ixgbe's own classification (`ixgbe_sfp_type` numbering, vendor
qualification, `ALLOW_ANY_SFP`, the optional-byte read order).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::sfp` (+ `sff`) | T3 | Kani `sfp_classification_invariants`: anything accepted is an SFP, any DA cable on an SFP is accepted, type numbers are Linux's, the optional bytes (cable spec, single-mode length) are read exactly when their branch is taken; proptests (type numbering, acceptance), unit tests of every branch; the SFF-8472 field codec and `module_info` are proved in `sff` (3 harnesses) |
| `wire::hostif`, `wire::rx` | T3 | Kani `hostif_read_roundtrip` (every offset, 1..=512 words), `rx_checksum_verdict_sound`; proptests |
| `irq` | T3 | Kani `ivar_placement_is_injective` (256 causes into 64×4 bytes), `ivar_write_replaces_one_byte`, `eitr_value_stays_in_its_fields`, `eicr_decode_is_faithful` |
| `link` | T3 | Kani `links_decode_follows_check_mac_link` (every `LINKS` value × MAC), `autoc_for_speed_touches_only_lms_and_support`, `link_speeds_single`; unit tests of the capability table |
| `mdio`, `sem` | T3 | Kani `msca_command_fields`, `swfw_masks_are_disjoint` |
| `rx::bsizepkt`, `tx::data_descriptors_needed`, queue registers | T3 | Kani `bsizepkt_exact`, `descriptors_needed_is_ceiling`, `queue_registers_injective` |
| `nvm::Walk` | T1/T2 | proptest: the walk equals a transcription of Linux's three loops on random images; a property test over the model: the async walk over the device (EERD, EERD under the semaphore, firmware host interface) agrees with the walk over the image |
| `rss` | T1 | proptest: `queue_for_hash` inverts `table_words` for 128 and 512 entries |
| `i2c`, `phy` | T2 | property test: any module EEPROM, read over the bit-banged bus through the model's I2C slave, is classified as `classify` classifies its bytes (or refused the same way) |
| `TxQueue`, `RxQueue` | T1/T2 | unit tests (geometry, chunking, offload contexts, `QueueState` round trip, Rx verdicts and drops); property test: frames of 60..1514 bytes round-trip byte for byte; scenario tests below |
| `Controller` | T2 | scenario tests: 82599 SFP+ bring-up to 10G with the init sequence in `CORECTL`; X540 PHY identified and advertised; X550 NVM through firmware and no NBASE-T by default; 82599 KX4 backplane through `AUTOC`; empty cage then a DA cable plugged (module interrupt, detection, its own init sequence, link); third-party optics refused unless allowed (`allow_unsupported_sfp` or the NVM's `ALLOW_ANY_SFP`); checksum and VLAN offload end to end, the 82599 UDP erratum, VLAN strip and filter, multicast and promiscuous, 5000-byte frames in pieces, RSS over four queues (queue = hash mod 4), MSI-X routing (queue vector 0, other causes on vector 1, `LSC` → watchdog `Down`), counters (clear on read), Tx hang, Rx frame errors, queues moved between contexts |
| Faults | T2 | `EERD`, `MSCA`, `HICR` stuck (each a labelled timeout); firmware holding `SW_FW_SYNC` (82599 times out, X540 takes it as Linux does); `CTRL.RST` never clearing (the full reset runs, then `Timeout { ResetDone }`); stuck primary disable → exactly two resets; a silent module is an empty cage; a link never up re-arms `LSC` after `IXGBE_TRY_LINK_TIMEOUT` and comes up when the partner arrives; bad checksum; stuck `SWSM`; disabled host interface; the device vanishing at attach and mid-operation |
| Ordering and surprise removal | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` over bring-up, a frame each way, statistics and `down`, for the 82599 SFP+, X540 and X550, against the `IXGBE` map: both empty. A `probe::Faulty` + `Removal::after(k)` sweep under `Sim::run_within` over every `k` of attach → reset → checksum → address → configure → up → watchdog to link: X540 2,215 accesses, X550 2,319, 82599 SFP+ 7,488 (the I2C bit-banging); every run ends `Gone` or `Ok` with no lost read; none panics or hangs |
| `Send` | — | `tests/send.rs`: `reset`, `validate_nvm_checksum`, `configure`, `up`, `watchdog`, `down`, `read_sfp_byte`, `module_info`, `read_phy` futures are `Send` over `NopHal`/`ZeroMmio`/`HostDma` |
| Whole stack | T2+ | `ixgbe_wasm_demo` (`wasm32-wasip1`, wasmtime): probe with the module identified, link, a frame each way, the module swapped for a DA cable |

Counts: 32 unit tests, 37 integration tests (`audit` 6, `bringup` 9,
`datapath` 10, `faults` 7, `properties` 3, `send` 2), 2 model unit tests;
15 Kani harnesses (`scripts/kani.sh -p ixgbe`, all verified).

The audit found one ordering bug during development (fixed, regression
in `audit.rs`): the first register write of `configure` was not ordered
after the rings' zeroing at queue construction (now a `Fence::DmaWrite`
first, as Linux's `writel()` implies). The removal sweep found three
places where a device that left returned something other than `Gone`
(all fixed): the watchdog's flush read after re-arming `LSC`, an I2C byte
clocked in from all-ones reads (classified as a module, now `Gone`, the
`ixgbe_read_reg()` removal check), and the watchdog with nothing pending
(now checks `STATUS` first, as `ixgbe_service_task()` checks
`ixgbe_removed()`).

## Control-future sizes

Release build, `NopHal`/`ZeroMmio`/`HostDma` (`tests/send.rs`):
`reset` 1,408 B, `validate_nvm_checksum` 1,048 B, `configure` 584 B, `up`
1,016 B, `watchdog` 2,040 B.

## Performance

The data path is igb's: one 16-byte descriptor write per ≤16 KiB chunk
(plus a context descriptor for offloads), one fence and one 32-bit `TDT`
store per doorbell; a 32-bit `DD` load and compare per completion; no
allocation, no formatting, no `Duration`. `benches/datapath.rs` (criterion
over `NopHal`, `ArrayMmio`, `HostDma`) compiles in every gate; numbers
were not measured for this crate.

## Integrating

See the "Wiring it into a kernel" block in `lib.rs`. In short: `Config::for_pci(PciKey::read_from(&cfg))`,
`Controller::new(bar0, cfg)`, `reset`, `validate_nvm_checksum`,
`read_mac_addr`; queues with `ctrl.max_ring()` and `ctrl.rx_options()`;
`configure`, post Rx buffers, `up`; run `watchdog` at the deadline it
returns (it identifies modules and configures SFP+ links, so it must run
on SFP+ ports); on an interrupt `take_irq` then `on_irq`, and
`rearm_other(ctrl.lsc_armed())`/`rearm_queues`. Several queues: the
building blocks (`configure_tx_ring`/`configure_rx_ring` per ring) and
`Config::rss_queues`; `up` maps queue pair `i` to vector `i` and the
other causes to the next.

## Known gaps

* **X550EM link setup**: the iXFI/SFI/KR/SGMII programming over the IOSF
  sideband, the CS4227 retimer, the firmware-managed PHYs (`_fw` boards),
  the X557 external PHY (`Unsupported::X550emLink`). X550EM ports attach,
  reset, read their NVM, identify their module and move data; link comes
  only from what firmware/NVM configured.
* **Flow control**: `ixgbe_setup_fc_generic()`, `ixgbe_fc_enable_generic()`
  (the `FCRTL`/`FCRTH` watermarks from the DV formulas, `MFLCN`, `FCCFG`)
  and `fc_autoneg` are not implemented: pause stays off
  (`ixgbe_fc_none`), and `SRRCTL.DROP_EN` follows from that with several
  queues.
* **Adaptive interrupt moderation**: `EITR` is programmed once with
  Linux's initial interval (`IXGBE_20K_ITR`/`IXGBE_12K_ITR`); ixgbe's
  `ixgbe_update_itr()` (not igb's) is not ported.
* **Not ported**: DCB, SR-IOV and VMDq pools (`VLVF`, mailbox), Flow
  Director (ATR and perfect filters, so no `FDIR` packet buffer headroom),
  RSC/LRO, FCoE, IPsec, PTP, XDP/AF_XDP, EEE, thermal sensor handling, NVM
  writes and flash update, the SAN MAC address and WWN prefixes,
  `ixgbe_set_copper_phy_power()`, LED blinking, the 82599 SmartSpeed and
  multispeed-fibre autotry (`ixgbe_setup_mac_link_multispeed_fiber()`;
  the laser is enabled but the speed dance is not), QSFP+ modules
  (`Unsupported::Qsfp`), the 82599 T3 LOM's TN1010 PHY, the bit-banged
  SPI NVM path, the crosstalk fix.
* **Simplified**: `mdio45_probe()` is reduced to the PMA/PMD `DEVID`
  words; `ixgbe_disable_pcie_primary()`'s configuration-space poll of the
  transaction-pending bit (and the one in `ixgbe_clear_tx_pending()`) is
  not done (the controller holds no configuration space; a timed-out
  primary disable still asks for the double reset); `ixgbe_get_i2c_ack()`'s per-look
  X550 output-enable write happens once after the poll; the checksum walk
  reads each NVM word once (Linux's generic and X540 variants re-read the
  pointer words).
* The 82599 SFP+ removal sweep takes about a minute in a debug build
  (7,488 runs, the I2C bus bit-banged in each).
