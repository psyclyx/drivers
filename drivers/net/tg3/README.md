# pure-tg3

A pure, verified, `no_std` driver for the Broadcom Tigon3 Ethernet family
(BCM5705, 5750/5751/5752/5721, 5754/5755/5787, 5784/5764, 5761/5723,
5717/5718, 5719, 5720, 57765/57766/57785, 5762/5725/5727). It is the
hardware knowledge of Linux `drivers/net/ethernet/broadcom/tg3.c` and
`tg3.h`: chip identification and the family flag ladder, the bootcode
handshake, the chip reset and its per-family quirks, NVRAM, the APE
management-processor locks and events, the copper PHY and autonegotiation
(with EEE), the status block with tagged interrupts, the host send ring, the
standard producer and receive return rings, the TSO and checksum descriptor
encodings with the DMA hardware-bug tests, and the statistics registers,
expressed over plain data with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the BCM5720, BCM5761 and BCM5751 models under `wasmtime`
(`drivers/net/tg3/model/examples/tg3_wasm_demo.rs`).

**QEMU emulates no Tigon3**, so there is no `boot-qemu` scenario: this
driver is tested against its model only (`drivers/net/tg3/model`). It has
not run on silicon.

## Scope

| Implemented | Where |
|-------------|-------|
| Register maps with Linux names: BAR0 (`TG3`: the configuration-space mirror, mailboxes at their low dword, MAC, every block `*_MODE`, host coalescing, buffer manager, DMA engines, GRC, NVRAM, OTP, CPMU, the PCIe port, the SRAM window; the interrupt mailboxes and `MISC_HOST_CTRL` `unordered`) and BAR2 (`TG3_APE`); NIC SRAM offsets, the bootcode magic values, `MiCom`/`NvramCmd` bitfields; the model imports them | `regs.rs` |
| `tg3_detect_asic_rev()` (the revision from `MISC_HOST_CTRL` or the product-id register `TG3PCI_PRODID/GEN2/GEN15_ASICREV` by device id, the 5752 A0 and 5717 C0 fix-ups) and the flag ladder as **one row per ASIC** (22 rows: `5705_PLUS` .. `5717_PLUS`, `CPMU_PRESENT`, TSO flavour, MSI/1-shot MSI, ring sizes, the std-ring post erratum, BD cache, buffer-manager watermarks, send/return RCB counts, NVRAM decoder, APE lock layout, whether brought up) resolved once with the revision exceptions (5719 A0 TSO and jumbo BD flag, 5750 C2 TSO bug, 5750 AX/BX MSI, 5717/5720 A0 statistics attention, 57765 A0, 5784/5761 AX clocks, 5762 A0 DSP, EEE capability) into a `Chip` | `chip.rs` |
| `tg3_pci_tbl` (96 rows, `PCI_DEVICE_SUB` rows first; `quirks_for(PciKey)`), `tg3_10_100_only_device()`, `subsys_id_to_phy_id` | `quirks.rs` |
| Send BD (`tg3_tx_set_bd()`), `tg3_start_xmit()`'s TSO encodings for `HW_TSO_1/2/3` (and the `TSO_BUG` refusal), checksum, VLAN, `TXD_FLAG_JMB_PKT`; `tg3_tx_frag_set()`'s hardware-bug tests (`SHORT_DMA_BUG`, 4 GiB crossing, the 5762 TSO window) and `dma_limit` splitting (5719 4 KiB, 57766 2 KiB) | `wire/tx.rs` |
| Receive BD in its posted and returned forms (`tg3_rx_prodring_alloc()`/`tg3_alloc_rx_data()`, `tg3_rx()`'s cookie, error, checksum and VLAN decisions) | `wire/rx.rs` |
| The host status block (`struct tg3_hw_status`) | `wire/status.rs` |
| `tg3_periodic_fetch_stats()`'s register list and `TG3_STAT_ADD32` | `wire/stats.rs` |
| NVRAM part decoders for every family (`tg3_get_nvram_info()`, `_5752_`, `_5755_`, `_5787_`, `_5761_`, `_5906_`, `_57780_`, `_5717_`, `_5720_` with the 5762 rows), `tg3_nvram_get_pagesize()`, the Atmel page translation (`tg3_nvram_phys_addr()`/`_logical_addr()`), image magic, `tg3_get_nvram_size()`'s size word, the MAC offsets and the three address sources | `wire/nvram.rs` |
| Ring index arithmetic (window checks for the chip-reported consumer, handle completion, return-ring pending) | `ring.rs` |
| Send ring: a 512-BD `hw::DescRing` published through `MAILBOX_SNDHOST_PROD_IDX_0`, completion from the status block's `tx_consumer`, `tg3_tx_avail()` and the stop/wake thresholds | `tx.rs` |
| Standard producer ring (a `DescRing` whose head the return cookies advance, the 8-buffer post erratum) and the receive return ring, the two mailboxes | `rx.rs` |
| The status block value: tag, fence, indices; `tg3_poll_link()`'s acknowledge; `tg3_has_work()` | `status.rs` |
| The interrupt context: `tg3_interrupt_tagged()`/`tg3_interrupt()` (`PCISTATE_INT_NOT_ACTIVE`, the mailbox mask), `tg3_msi()`/`tg3_msi_1shot()`, `tg3_int_reenable()`, `tg3_disable_ints()` | `irq.rs` |
| `tw32_f()`, `tw32_wait_f()`, the NIC SRAM window (`tg3_read_mem()`/`tg3_write_mem()`) | `ctx.rs` |
| APE: `tg3_ape_lock_init()`, `tg3_ape_lock()`/`unlock()` (both register layouts, per-function bits, revoke on timeout), `tg3_ape_event_lock()`, `tg3_ape_send_event()`, `tg3_ape_driver_state_change()` (start, unload, WoL), the heartbeat | `ape.rs` |
| Bootcode: `tg3_write_sig_pre_reset()`/`_post_reset()`/`_legacy()`, `tg3_poll_fw()` (absent firmware reported once, as Linux), `tg3_stop_fw()`, `tg3_generate_fw_event()`, `tg3_wait_for_event_ack()` | `fw.rs` |
| NVRAM: arbitration, access enable, `tg3_nvram_exec_cmd()`, `tg3_nvram_read()`, the serial EEPROM fallback, `tg3_nvram_init()` with sizing | `nvram.rs` |
| PHY: MDIO through `MAC_MI_COM` under the APE PHY lock, the `AUX_CTRL`/DSP/shadow/clause-45 ports, `tg3_bmcr_reset()`, `tg3_phy_reset()` (5784 10 Mb/s RX-only fix, AX gigabit clock, OTP trims, APD, BER/jitter DSP fixes, extended packet length, FIFO elasticity, 5762 A0, auto-MDIX, wire speed), `tg3_phy_autoneg_cfg()` with EEE advertisement and the per-ASIC DSP taps, `tg3_phy_copper_begin()` (autonegotiation or forced speed through loopback), `tg3_phy_copper_an_config_ok()`, `tg3_setup_eee()`, `tg3_aux_stat_to_speed_duplex()`, the PHY id composition and known ids | `phy.rs` |
| `tg3_reset_hw()`'s mode words as pure functions (`rdmac_mode`, `WDMAC_MODE`, `tx_mode`, `rx_mode`, `MAC_TX_LENGTHS`, `TG3PCI_DMA_RW_CTRL` and `tg3_test_dma()`'s word, `grc_local_ctrl`, the coalesce mode, receive-rule count), `tg3_setup_rxbd_thresholds()`, `tg3_init_coal()`, the multicast hash | `mac.rs` |
| Control path: `Controller::new` (reads only), `init_pci` (configuration space), `probe` (`tg3_get_invariants()`'s register half, `tg3_get_eeprom_hw_cfg()`, APE windows, `tg3_pwrsrc_switch_to_vmain()`, the PHY flags of the family, `tg3_switch_clocks()`, `tg3_read_otp_phycfg()`, `tg3_mdio_init()`'s PHY address, NVRAM, tagged status, `tg3_phy_probe()`, the probe-time halt, DMA control), `read_mac_addr`/`set_mac_addr` (`tg3_get_device_address()`, `__tg3_set_mac_addr()`), `reset` (`tg3_halt()`, `tg3_abort_hw()`, `tg3_stop_block()`, `tg3_chip_reset()` with every quirk for the brought-up families), `up` (`tg3_start()`: APE start, `tg3_init_hw()`, `tg3_reset_hw()`, `tg3_rings_reset()`, `tg3_enable_ints()`), `check_link` (`tg3_setup_phy()`/`tg3_setup_copper_phy()`, flow control, EEE adjust, the `CLKREQ` bug, ASPM threshold), `down`, `recover` (`tg3_reset_task()`), `process_error` (`tg3_process_error()`), `fetch_stats`, `tick` (`tg3_timer()`: statistics, EEE LPI, APE heartbeat), receive filter, coalescing; `Timeouts` as `hw::Bound`s | `ctrl.rs` |
| Errors as an `hw::errors!` vocabulary (`Wait`, `Invalid`, `Unsupported`, `Fault`) | `error.rs` |

### Linux files covered

* `tg3.h`: the register map, NIC SRAM layout, APE registers, BD and status
  block formats, `enum TG3_FLAGS` (as `Class`, `Chip` columns and
  `Detected`), `TG3_PHYFLG_*`, PHY ids.
* `tg3.c`: `tg3_pci_tbl`, `tg3_detect_asic_rev`, `tg3_get_invariants`,
  `tg3_get_eeprom_hw_cfg`, `tg3_phy_probe`, `tg3_mdio_init` (PHY address),
  `tg3_get_device_address`, `tg3_init_bufmgr_config`, `tg3_test_dma` (the
  control word), `tg3_init_coal`; `tg3_ape_*`; `tg3_write_sig_*`,
  `tg3_poll_fw`, `tg3_stop_fw`, `tg3_generate_fw_event`,
  `tg3_wait_for_event_ack`; `tg3_nvram_*`, `tg3_get_*_nvram_info`,
  `tg3_get_nvram_size`, `tg3_get_eeprom_size`; `__tg3_readphy`,
  `__tg3_writephy`, `tg3_phy_cl45_*`, `tg3_phydsp_*`, `tg3_phy_auxctl_*`,
  `tg3_phy_toggle_auxctl_smdsp`, `tg3_phy_shdw_write`, `tg3_bmcr_reset`,
  `tg3_phy_reset`, `tg3_phy_toggle_apd`, `tg3_phy_toggle_automdix`,
  `tg3_phy_set_wirespeed`, `tg3_phy_apply_otp`, `tg3_read_otp_phycfg`,
  `tg3_phy_autoneg_cfg`, `tg3_phy_copper_begin`,
  `tg3_phy_copper_an_config_ok`, `tg3_setup_eee`, `tg3_phy_eee_adjust`,
  `tg3_phy_eee_enable`, `tg3_setup_copper_phy`, `tg3_setup_flow_control`,
  `tg3_setup_phy` (copper); `tg3_switch_clocks`, `tg3_pwrsrc_switch_to_vmain`,
  `tg3_set_function_status`; `tg3_halt`, `tg3_abort_hw`, `tg3_stop_block`,
  `tg3_chip_reset`, `tg3_override_clk`/`tg3_restore_clk`,
  `tg3_save/restore_pci_state`; `tg3_start`, `tg3_init_hw`, `tg3_reset_hw`,
  `tg3_rings_reset`, `tg3_set_bdinfo`, `tg3_tx/rx_ret_rcbs_*`,
  `tg3_setup_rxbd_thresholds`, `__tg3_set_coalesce`, `__tg3_set_mac_addr`,
  `__tg3_set_rx_mode`, `tg3_enable_ints`, `tg3_disable_ints`,
  `tg3_int_reenable`, `tg3_has_work`; `tg3_interrupt(_tagged)`, `tg3_msi`,
  `tg3_msi_1shot`; `tg3_start_xmit`, `tg3_tx_set_bd`, `tg3_tx_frag_set`,
  the `tg3_4g_*` tests, `tg3_tx`, `tg3_tx_avail`, `tg3_rx`,
  `tg3_alloc_rx_data`, `tg3_recycle_rx`, `tg3_rx_prodring_alloc`,
  `tg3_poll_link`, `tg3_process_error`; `tg3_periodic_fetch_stats`,
  `tg3_timer` (statistics, EEE, APE heartbeat); `tg3_stop`,
  `tg3_reset_task`, `tg3_power_down_prepare` (the APE state only).

## Layout and ownership

```
src/
  lib.rs      public API; Layers, Who owns what, Concurrency, Waiting, Lifecycle, Wiring
  regs.rs     the TG3 and TG3_APE maps, bit masks, NIC SRAM layout
  wire/       tx, rx, status, stats, nvram: pure codecs and decisions
  chip.rs     revision decode and the per-ASIC info table
  quirks.rs   tg3_pci_tbl, subsys_id_to_phy_id
  ring.rs     index arithmetic
  tx.rs rx.rs status.rs irq.rs   data path and interrupt context
  ctx.rs ape.rs fw.rs nvram.rs phy.rs mac.rs ctrl.rs   control path
  error.rs proofs.rs
tests/        bringup, datapath, faults, properties, audit (+ common)
benches/      datapath (NopHal + ArrayMmio + HostDma)
model/        pure-tg3-model: BCM5720 / BCM5761 / BCM5751
```

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M>` | control | BAR0/BAR2 handles, `Config`, `Chip`, `Detected`, `Phy`, `Modes` (register shadows), `Link`, station address, `State` |
| `StatusBlock<D>` | poll | the status block's memory |
| `TxQueue<D, M>` | transmit | the send ring and a BAR0 handle (its mailbox) |
| `RxQueue<D, M>` | receive | the standard and return rings and a BAR0 handle (two mailboxes) |
| `IrqHandle<M>` | interrupt | a BAR0 handle, `misc_host_ctrl`, tagged, 1-shot MSI |
| `Stats` | caller | the 64-bit totals `fetch_stats`/`tick` add into |

The queues get the status block's indices as plain data from whoever owns
the `StatusBlock` (`Status { tag, tx_consumer, rx_producer, .. }`), so the
three data-path values share nothing. Queues expose `state()` (indices);
`TxQueue::from_parts` rebuilds one from its buffer and state
(`DescRing::restore`); `into_buffer(s)` gives every `DmaBuffer` back.

Decisions recorded here because they differ from Linux's shape:

* **Attach reads the revision through BAR0's mirror** of
  `TG3PCI_MISC_HOST_CTRL` and the product-id register (Linux uses
  configuration-space reads; the registers are the same), so `new` needs
  no `PciConfig` and writes nothing. Linux's probe-time configuration
  writes are `init_pci`.
* **`take_irq` always reads `PCISTATE`.** Linux reads it only when the
  status tag has not moved; the interrupt handle owns no host memory, so it
  pays one uncached read per INTx interrupt. MSI parts use `take_msi`,
  which reads nothing (as `tg3_msi()`).
* **The receive path returns buffers by bus address.** Linux keeps
  `rx_std_buffers[]`; the driver reads the address back from the standard
  BD it wrote (synced for the CPU), and checks the cookie names the head of
  the standard ring (the chip consumes and returns in order on one return
  ring); a cookie that does not is `Rx::Foreign`, never a wrong buffer.
* **Linux's abort failures are ignored** in `reset`/`up` (`tg3_halt()`
  ignores `tg3_abort_hw()`), as are the APE PHY/GPIO lock results, the PHY
  reset in `tg3_reset_hw()`, the APE driver-state event, and an NVRAM lock
  never granted at init; each goes through `hw::ignore` and so is an
  `Event::Ignored` an observer sees. A vanished device is never ignored.
* **Each public control operation ends with a presence check**
  (`MISC_HOST_CTRL` all ones is `Gone`): a sequence that read garbage from
  a device leaving part-way never returns `Ok`.
* **`up` and `recover` fence at entry**: the caller's freshly zeroed or
  refilled rings are visible before the first register write (found by the
  fence audit; see below).
* Firmware TSO (the 5705's `tigon/tg3_tso5.bin`) is not loaded: such a part
  runs without TSO and its `rdmac_mode` takes Linux's non-TSO branch, as
  Linux does when ASF is enabled.
* `00:10:18:00:00:00` (`tg3_is_default_mac_address()`) is returned like any
  other address; Linux then asks the platform, which is the caller's.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `ring` index arithmetic | T3 | Kani: `advance` accepts exactly the window and releases the distance (sizes 2..4096, all head/tail/new); `released` is "outside the window"; a frame is not done while in flight and is done once the consumer passes it; the return-ring pending count; proptests against a list model |
| `wire::tx` | T3 | Kani: BD round trip (all fields); the `dma_limit` split covers every segment up to 64 KiB with chunks in `9..=limit`, and sums exactly; `HW_TSO_3`'s header length survives the BD and the flags fit 16 bits; `HW_TSO_1/2` keep the MSS and `TSO_BUG` refuses exactly headers past 80 bytes; proptests and Linux examples |
| `wire::rx`, `wire::status`, `wire::stats` | T3 | Kani: return BD round trip and the verdict's invariants; the posted BD's cookie names its slot; status block round trip; `TG3_STAT_ADD32`'s carry is 64-bit wrapping addition (all inputs); proptests |
| `wire::nvram` | T3 | Kani: the AT45DB0x1B page translation inverts for every address below 4 MiB; MAC word round trips; proptests over every strap of every decoder; examples against `tg3.h`'s vendor codes |
| `phy` composition and decode | T3 | Kani: the PHY id composition is injective; `AUX_STAT` decode is total for a FET and exact otherwise |
| `chip` resolution | T3 | Kani: for every ASIC row and every revision of it, the std-ring post limit, ring sizes, jumbo flags and the BD replenish threshold are consistent; unit tests of the detection and every revision exception |
| `mac` mode words, `quirks` | T1 | unit tests against values worked from `tg3.c`, the multicast hash against `lib/crc32` |
| Data path (`TxQueue`, `RxQueue`, `StatusBlock`, `IrqHandle`) | T2 | scenarios against the model on three chips: single and multi-BD frames, offload flags in the BD, refusals that write nothing, ring full and drain, receive and repost, VLAN stripping, CRC errors, the MAC filter and multicast hash, the tagged interrupt protocol (mask, re-enable with the tag, a stale tag re-interrupts); proptests (random transmit batches and completions against a list model; random receive/repost schedules) |
| Control path | T2 | bring-up on three chips (attach writes nothing; probe reads bootcode config, NVRAM, PHY; tagged status reaches configuration space; the MAC from NVRAM and from the SRAM mailbox; halt posts `MAGIC1` before the reset and waits for the bootcode; gigabit link with GMII port mode; link loss and return through `SD_STATUS_LINK_CHG`); the APE on 5720 and 5761 (host segment, init count, start/unload, every lock released); ASF's pause and `DRV_STATE` handshake; faults: no bootcode (reported once, carries on), stuck MDIO (timeout naming `MiCom`, state `Failed`), NVRAM lock never granted (ignored, address from SRAM), buffer manager never enabled (`up` fails, `recover` succeeds), a block that will not stop (ignored by halt, bounded), an APE holding its locks, chip error through `SD_STATUS_ERROR` → `process_error`, a vanished device in the interrupt path |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean over bring-up, two rounds of traffic, a recovery and close, on the three chips and on the 5720/5761 with the APE; surprise removal (BAR0, BAR2 and configuration space leaving together) at **every** access index of attach + probe + MAC + open + link check: 3927 (5720), 3052 (5761), 3089 (5751), 4435 (5720 + APE), 3215 (5761 + APE) runs, each `Gone` or `Ok` with no read lost, none hung |
| Everything | T0 | `forbid(unsafe_code)`, clippy clean, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the model and demo build for `wasm32-wasip1` and run under wasmtime |

Counts: 41 unit tests (14 of them proptests), 36 integration tests (2
proptests) and 2 model tests; **18 Kani harnesses**
(`scripts/kani.sh -p tg3`). Miri: the 41 unit tests pass under
`MIRIFLAGS=-Zmiri-disable-isolation miri test -p pure-tg3 --lib`
(isolation off for proptest's failure persistence).

### What the audits and proofs found

* **Fence audit:** `recover` after the caller reset and refilled the
  receive rings wrote `TG3PCI_MEM_WIN_BASE_ADDR` (the first `tg3_write_mem()`
  of the halt) with the zeroed return ring and the new standard BDs not yet
  ordered. `up` and `recover` now issue `Fence::DmaWrite` at entry; the
  audit is the regression test.
* **Kani:** Linux's NVRAM address translation uses the AT45DB0x1B's 9-bit
  page position for every Atmel part the 5752/5755/5787 decoders mark
  buffered flash, including 528-byte pages, whose offsets need 10 bits: for
  those, `tg3_nvram_phys_addr()` is not invertible (an offset past 511
  lands in the next page). The translation is kept as Linux has it; the
  harness proves the 264-byte case.

### Control-future sizes

Measured by `faults.rs::control_futures_are_send` (x86_64, `NopHal`,
`PresetMmio`, `HostDma`): `probe` 1152 bytes, `read_mac_addr` 584,
`reset` 656, `check_link` 1416, `tick` 832, `down` 688, `up` 1896,
`recover` 1848. All are `Send` over `Sync` effects.

## Performance

Data-path methods are `#[inline]`, allocation-free and never wait: a
transmit is one BD write per segment (more only under `dma_limit`), one
fence and one mailbox store; completion is window arithmetic on an index
from the status block; a receive is a fence, one 32-byte BD read, an
8-byte address read and the verdict; a pass ends with one fence and at
most two mailbox stores. The status snapshot is an 80-byte sync, a tag
load, a fence and four loads. `benches/datapath.rs` (`tx_transmit`,
`status_read`, `rx_receive_post`) compiles in the gate; no numbers have
been measured.

## Integrating

See the "Wiring it into a kernel" sketch in `lib.rs`. In short: `Config::for_pci(PciKey::read_from(&pci))`,
`Controller::new(bar0, Some(bar2), cfg)`, `init_pci`, `probe`,
`read_mac_addr` + `set_mac_addr`, then per open a `StatusBlock`,
`ctrl.tx_queue(..)`, `ctrl.rx_queue(..)` filled with `rx_pending` buffers
of `RX_STD_MAP_SZ` bytes, and `up`. The poll loop reads the status block,
completes and receives with its indices, hands `SD_STATUS_ERROR` and
`SD_STATUS_LINK_CHG` to the control context, and re-enables the interrupt
with the snapshot's tag. Call `tick` once a second.

## Known gaps

* **Families not brought up** (identified by the info table,
  `Unsupported::Asic` at attach): 5700/5701/5703/5704 (NIC-resident rings,
  the statistics block DMA, PCI-X register workarounds, the 5701 A0
  firmware fix), 5714/5780 (PCI-X, MII SerDes, 40-bit DMA), 5906 (VCPU,
  `GRCMBOX_BASE` mailboxes), 5785/57780 (external PHYs through phylib).
* **SerDes PHYs** (`tg3_setup_fiber_phy()`, `tg3_setup_fiber_mii_phy()`,
  parallel detect): `Unsupported::Serdes` at probe.
* **Jumbo frames**: the jumbo producer ring (extended BDs) is not driven;
  the MTU is at most 1500 and the jumbo ring control block is disabled.
* **One vector**: no MSI-X multi-vector, RSS or TSS (the extra vectors'
  mailboxes are zeroed as Linux does); MSI and INTx only.
* **Firmware downloads**: firmware TSO (5705), the 57766 EEE patch (57766
  without NVRAM runs without it, as Linux does when the download fails).
* **Non-tagged status** (the 5788 board): `StatusBlock::clear_updated` and
  `IrqHandle::enable(0)` follow `tg3_poll()`, but `tg3_int_reenable()`'s
  "work pending, kick `HOSTCC_MODE_NOW`" is the caller's.
* Not ported: PTP/hardware timestamps, Wake-on-LAN power-down beyond the
  APE state (`tg3_power_down_prepare()`), `tg3_phy_pull_config()` (link
  flap avoidance with ASF keeps Linux's EEE reset path only), the APE
  scratchpad/hwmon, VPD and firmware version strings, NVRAM writes, ethtool
  self-tests and loopback, `tg3_chk_missed_msi()`, the transmit-reorder
  recovery (`TX_RECOVERY_PENDING`), the ASF heartbeat, 5700-only link
  polarity and `USE_LINKCHG_REG`.
* The DMA hardware-bug workaround (`tigon3_dma_hwbug_workaround()`, a copy
  into one fresh buffer) is the caller's: `TxError::HwBug` says when.
* The model: one link partner (all modes, PAUSE, optional EEE), no TSO
  segmentation or transmit checksum computation, statistics for frames and
  octets only, the APE answers events after 20 µs.
