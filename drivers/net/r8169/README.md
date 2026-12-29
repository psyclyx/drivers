# halos-r8169

A pure, verified, `no_std` driver for the Realtek RTL8169/8110,
RTL8168/8111, RTL8101/8102/8103/8105/8106/8107, RTL8125/8126/8127 Ethernet
family. It is the hardware knowledge of Linux
`drivers/net/ethernet/realtek/r8169*` (chip identification, the per-version
MAC start and PHY configuration programs, the indirect register windows, the
PHY firmware format and interpreter, descriptor formats, interrupt and
coalescing encodings, ASPM/LTR policy, DASH handoff, every timeout, the PCI
id table) expressed as state machines and `const` tables over plain data,
with every effect behind a trait the caller implements. No allocation, no
locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the RTL8168h, RTL8125B, RTL8169SC and RTL8127A models under
`wasmtime` (`drivers/net/r8169/model/examples/r8169_wasm_demo.rs`).

**QEMU emulates no r8169 device**, so there is no `boot-qemu` scenario: this
driver is tested against its model only (`drivers/net/r8169/model`). It has
not run on silicon.

## Scope

| Implemented | Where |
|-------------|-------|
| Register map with Linux names (`enum rtl_registers`, `rtl8168_8101_registers`, `rtl8168_registers`, `rtl8125_registers`, `rtl_register_content`) as one `hw::regs!` map (`R8169`, interrupt masks marked `unordered`; the model imports it) and `bitfield!` types | `regs.rs` |
| What each chip version does: one `const` behaviour row per `mac_version` (47 rows; quiesce, FIFO-empty wait, probe-time init, jumbo bits and read request, `RxConfig`, exit-L1, D3 PLL, EEE timer, ASPM/CLKREQ/L1.2/LTR, link-change patch, MAC address source, DASH, coalescing block, the `rtl_hw_start_*` and `*_hw_phy_config` programs) | `chip.rs` |
| Tx/Rx descriptors (default and RTL8127 RSS layouts), csum v1/v2 and TSO encodings, VLAN tags, `rtl_rx()`'s verdict, `rtl8169_rx_csum()`, the tally counter block (`ByteSource`) | `wire/` |
| Tx ring: a `hw::DescRing` kicked through `TxPoll.NPQ` / `TxPoll_8125` (`rtl8169_start_xmit()`, `rtl8169_tx_map()`, `rtl8169_doorbell()`), `DescOwn`-last publication, in-order handle reclaim and `rtl_tx()`'s per-slot walk, the "8168 hack" re-poll, stop/wake thresholds | `tx.rs` |
| Rx ring: Linux's `cur_rx` ring (no tail register): post with the `dma_wmb()` before `DescOwn`, receive with `dma_rmb()` after, the buffer address shadow (`rx_buf_dma_addr[]`, kept after the descriptors in the ring memory) that `rtl8169_rx_desc_reset()` re-posts from, both descriptor layouts, `rtl8169_rx_hash()` | `rx.rs` |
| RSS on RTL8127A (`RTL_GIGA_MAC_VER_80`, the only version Linux enables it on): `rtl8169_set_rx_ring_num()`'s ring count (needs `R8127_MIN_NUM_IRQVEC` = 30 vectors; `rounddown_pow_of_two(min(wanted, 8))`), `RSS_CTRL_8125`, the 40-byte key and the 128-entry indirection table (`ethtool_rxfh_indir_default()`), `Q_NUM_CTRL_8125`, `RTL_DESC_TYPE_RSS`, `RDSAR_Q1..7`, the hash in the write-back, the MSI-X layout (Rx ring `i` on vector `i`, Tx on 8, link on 29) | `rss.rs`, `ctrl.rs` |
| Interrupts: the interrupt context's `IrqHandle` (`take_irq`: no `hal`, no driver state; `take_vector`/`enable_vector` for each mapped MSI-X vector: `rtl8169_interrupt_msix()`, `rtl8169_interrupt_other()`, `rtl8169_enable_hw_interrupt_msix()`), 16-bit, 32-bit 8125 and vector-mapped registers, `rtl8169_interrupt()`'s decode, `rtl_coalesce_info`/`rtl_get_coalesce()`/`rtl_set_coalesce()` as pure functions | `irq.rs` |
| `rtl_set_rx_mode()`, the `eth::crc::ether_crc()` hash, `rtl_rar_set()`/`rtl_rar_exgmac_set()` words, `PHYstatus` decode | `mac.rs` |
| Indirect windows: ERI, MAC OCP, GPHY OCP, 8168dp OCP, 8168ep OCP-over-ERI, EPHY, CSI, e-fuse, `PHYAR`, the 8168dp MDIO gate, the 8127 SerDes window | `access.rs` |
| PHY access dispatch (`rtl_writephy()`), `ocp_base` paging, phylib helpers (`phy_modify_paged()`, `r8168d/g_phy_param()`, `rtl8125_phy_param()`, MMD), soft reset, power | `phy.rs` |
| Every `*_hw_phy_config()` (43 versions) as a `const` table, run by one interpreter | `phy_config.rs` |
| Every `rtl_hw_start_*()` (`hw_configs[]`) as a `const` table, the `ephy_info` tables, FIFO/pause/ASPM latency/CLKREQ/LTR/exit-L1 helpers, the FIFO-empty waits | `hw_start.rs` |
| `r8169_firmware.c`: format check, `rtl_fw_data_ok()`, the interpreter as a step function | `fw.rs` |
| PCI configuration space (the PCIe capability through `hw::pci::pcie`): CLKREQ, `pcie_set_readrq()`, bus mastering, ASPM latency, `PCI_STATUS` errors, 8169 latency/cache line | `pcie.rs` |
| Control path: `Controller` (`new` only reads), `reset`, DASH `driver_start`/`driver_stop`, MAC address, `init_phy`, `up`, `hw_start`, `cleanup`, `recover`, `down`, features, filters, coalescing, `irq_handle`, `check_link` (+ `rtl_link_chg_patch()`), tally counters; `Timeouts` as `hw::Bound`s | `ctrl.rs`, `ctx.rs` |
| `rtl_chip_infos` (54 rows + extended), `rtl8169_pci_tbl` (22 rows, `quirks_for(PciKey)`), `enum mac_version` | `quirks.rs` |
| Errors as an `hw::errors!` vocabulary (`Wait`, `Invalid`, `Unsupported`; the device reports no faults of its own) | `error.rs` |

### Linux files covered

* `r8169_main.c`: `rtl_init_one` (hardware half), `rtl8169_get_chip_version`,
  `rtl_init_rxcfg`, `rtl8169_irq_mask_and_ack`, `rtl_hw_initialize`,
  `rtl_hw_init_8168g`, `rtl_hw_init_8125`, `rtl_hw_reset`,
  `rtl8169_set_features`, `rtl_set_rx_config_features`, `rtl_set_d3_pll_down`,
  `rtl_dash_is_enabled`, `rtl8168_driver_start/stop` (dp, ep, 8125bp),
  `rtl_init_mac_address`, `rtl_read_mac_address`, `rtl_rar_set`,
  `rtl8169_init_phy`, `rtl8169_up`, `rtl8169_down`, `rtl_reset_work`,
  `rtl8169_cleanup`, `rtl_hw_start` (+ `_8169`, `_8168`, `_8125`,
  `rtl_hw_config` and every `rtl_hw_start_*`), `rtl_jumbo_config`,
  `rtl_set_eee_txidle_timer`, `rtl_set_rx_mode`, `rtl_set_tx_config_registers`,
  `rtl_set_rx_max_size`, `rtl_set_rx_tx_desc_registers`, `rtl8169_set_magic_reg`,
  `rtl_prepare_power_down` (minus WoL), `rtl8169_interrupt`, `rtl_irq_*`,
  `rtl_mac_link_up` (`rtl_link_chg_patch`, Tx LPI), `rtl8169_do_counters`,
  `rtl8169_update_counters`, `rtl_get/set_coalesce`, `rtl8169_start_xmit`,
  `rtl8169_tx_map`, `rtl_tx`, `rtl_rx`, `rtl8169_mark_to_asic`, the RSS and
  multi-vector functions (`rtl_hw_support_rss`, `rtl_setup_rx_params`,
  `rtl8169_set_rx_ring_num`, `rtl8169_init_rss`, `rtl8169_set_rss_hash_opt`,
  `rtl8169_store_reta`, `rtl8169_store_rss_key`, `rtl_set_rss_config`,
  `rtl8125_set_rx_q_num`, `rtl8169_hw_enable_vec_mapping`,
  `rtl_set_rx_tx_desc_registers`, `rtl8169_rx_hash`, `rtl8169_rx_desc_reset`,
  `rtl8169_interrupt_msix`, `rtl8169_interrupt_other`,
  `rtl8169_request_irq`'s vector roles, `get_min/max_irq_nvecs`), the ASPM/LTR
  and indirect-window helpers.
* `r8169_phy_config.c`: every `*_hw_phy_config()`.
* `r8169_firmware.c`: `rtl_fw_format_ok`, `rtl_fw_data_ok`,
  `rtl_fw_write_firmware`.
* `r8169.h`: `enum mac_version`.

## Layout and ownership

The caller owns four values and synchronises them as it likes; each is
generic over only what it touches (`M: Mmio`, `D: DmaBuffer`), and each
method asks for only the effects it uses (`Sleep + Diag` to wait and log,
`Barrier` to fence, nothing to take an interrupt).
Register waits are `hw::wait::{until, bit}`; the waits whose look is itself
an awaited transaction (`BMCR.RESET` after firmware, the DASH OCP
handshakes) keep their loop over `hw::wait::Paced`, so every wait reports
`Event::Waited`:

* `Controller<M>`: registers, chip identity and behaviour row, `Phy` (with
  `ocp_base`), the `CPlusCmd` shadow, the receive filter, link and
  lifecycle state (`State` is `hw::Staged`; transitions are
  `Event::Entered`). One task.
* `TxQueue<D, M>`: Tx descriptor memory plus a register handle for `TxPoll`;
  `into_buffers` gives both back.
* `RxQueue<D>`, one per Rx ring (`Controller::rx_rings()`: one, or two to
  eight with RSS): descriptor memory, the address shadow and `cur_rx`;
  touches no register;
  `into_buffer` gives it back.
* `IrqHandle<M>`: a register handle and the interrupt masks fixed at
  attach; `take_irq(&self) -> Irq` reads, masks and acknowledges. With
  mapped MSI-X vectors, `take_vector(v)` masks and acknowledges vector `v`
  and says which ring (or link) it serves; `enable_vector(v)` after the poll. An
  interrupt handler owns it while a control operation holds the controller.

Sizes of the main control futures (debug build, over a 4 KiB `Sync`
`Mmio` (the chip is identified from `TxConfig`, so not `ZeroMmio`),
`hw::testing::ZeroConfig`, `NopHal`, `HostDma`;
`tests/bringup.rs::control_futures_are_send`, which also checks they are
`Send` when the caller's types are): `reset` 800 B,
`check_link` 600 B, `dump_counters` 296 B, `down` 776 B, `up` 1352 B
(the RSS pass added the ring slice and the ring-count check).

The queues share no state with each other; the controller methods that
reset or program the rings take them by reference. Fences are the driver's:
`DescOwn | FirstFrag` is stored after `Fence::DmaWrite`, `TxPoll` after
another, Rx `DescOwn` after one, and every descriptor read after seeing
`DescOwn` clear is preceded by `Fence::DmaRead`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/` codecs | T3 | Kani: Tx/Rx descriptors round-trip for all values, the read form is device-owned with the full size and `RingEnd` as asked (`tx_desc_roundtrip`, `rx_desc_roundtrip_and_read_form`); `tx_opts1` field independence (`tx_opts1_fields`); the offload encoding never touches ring bits and refuses exactly the unencodable (`tx_offload_encoding`); `rtl_rx()` verdict consistency for both layouts (`rx_verdict_consistent`, `rx_verdict_rss_consistent`); proptests for the same plus counters |
| Indirect windows | T3 + T2 | Kani: OCP command word and `rtl_ocp_reg_failure()` (`ocp_command_word`), GPHY OCP address mapping (`gphy_ocp_address_mapping`), SerDes address (`sds_address_fields`); scenario tests drive ERI, MAC/GPHY OCP, `PHYAR`, EPHY and CSI against the model, and each window's "flag never flips" fault |
| `chip` behaviour rows | T3 | Kani: one row per version, found by `Chip::of`, sorted (`chip_row_lookup`); the columns Linux derives from one range agree on every row (`chip_columns_agree`); unit test: every column against the range or `switch` it replaced |
| `quirks` chip lookup | T3 | Kani: `rtl8169_get_chip_version()` returns the first matching row (or its 100 Mbit substitute), nothing when none matches (`chip_lookup_is_first_match`); unit tests against `rtl_init_one` cases |
| `irq`, `mac`, `pcie`, `ctrl` pure decisions | T3 | Kani: legacy masks fit 16 bits and `SYSErr` is unmasked only on 8169 (`irq_mask_fits_its_register`), coalesce scale choice (`coalesce_scale_covers_request`), address words (`rar_words_roundtrip`), the read request code (`hw::pci::pcie::readrq_code`, `readrq_field`), feature bits stay local (`feature_bits_are_local`); proptests: coalesce encode/decode, the multicast hash (`eth::crc::ether_crc`, itself checked in `eth` against an MSB-first model) against an independent formulation |
| `fw` | T3 | Kani: action encode/decode, `rlen_word` (`fw_action_and_rlen`); proptest: any validated program runs to completion in bounded steps; unit tests against `rtl_fw_data_ok`/`rtl_fw_write_firmware` |
| `phy_config`, `hw_start` tables | T1 | Unit tests: every version has Linux's table (or Linux's `NULL`), row counts; `RTL8127A_1` was diffed statement by statement against Linux |
| `regs` map | T1 | Unit test: the map names `ChipCmd`, `TxPoll`, `TxPoll_8125`, `PHYstatus`; only the interrupt masks are `unordered` |
| RSS | T3 + T2 | Kani: the ring-count ladder for every chip, vector count and wanted count (`rss_ring_count_ladder`); `RSS_CTRL_8125`/`Q_NUM_CTRL_8125` fields (`rss_control_words`); table and key packing (`rss_table_packing`, `rss_key_packing`); the write-back hash, vector roles and `RDSAR` layout (`rss_decode_and_layout`); the address shadow's layout (`rx_shadow_layout`); proptests for the same. `tests/rss.rs` on the RTL8127A model with 30..32 vectors: Linux's register values (control word, key, table, every ring's address, queue count, descriptor type, vector mapping, the `IMR_SET` mask), 64 TCP flows plus UDP and non-IP frames landing on the ring an independent Toeplitz + `i % rings` names with the hash and type in the write-back, each on its own MSI-X vector; Tx and link vectors; `recover` after the write-back overwrote descriptors on every ring re-posts from the shadow (regression for the old `reset_descriptors`, checked to fail without it); `Invalid::IrqVectors` for 2..29 vectors, `Invalid::RxRings` before any write |
| `TxQueue`, `RxQueue` | T2 | Scenario tests on the 8168h, 8125B and 8169SC model chips: single and scattered frames, offload bits as the device sees them (v1 and v2), ring wrap 3x in both directions with indices agreeing with the device's, ring full, Rx exhaustion (`RxOverflow`) and recovery, CRC errors with and without `RXALL`, checksum verdicts, VLAN stripping, a lost `TxPoll` recovered by the re-poll; a proptest of arbitrary frame splits |
| `Controller` | T2 | Scenario tests: attach writes nothing; reset order (`RxConfig` before `CmdReset`), 8168g/8125 hw init; MAC address from ERI / `MAC0_BKP` / `MAC0` and `Cfg9346` locking (the model counts locked writes: zero); `rtl_hw_start` register values, ring address order, PCI fixups; link down/up through `LinkChg`; multicast hash checked by an independent model hash on both MAR byte orders; coalescing; features; tally counters; down/up cycles; PHY firmware applied |
| Fault handling | T2 | `CmdReset` never clears (bounded at Linux's 10 ms), FIFO never empty and link list never ready at reset, ERI/GPHY OCP/`PHYAR`/EPHY/CSI never answer, PHY reset stuck, counters stuck, FIFO never empty during `down` (`Event::Ignored`, reset anyway, as Linux), vanished device everywhere, 8169 `SYSErr` -> recover; `Failed` state until reset |
| Ordering and cache maintenance | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` are clean against the `R8169` map over bring-up, open, link, a transmitted frame reclaimed and a received frame read back and re-posted, on all four model chips, and over RSS on RTL8127A (four rings, 32 frames read back and re-posted on their rings, a transmit reclaimed, `recover`, the vector handlers). Findings fixed with RSS: `cleanup` wrote registers (`RxConfig`) after the data path's last descriptor stores (a reclaimed Tx descriptor's clear) with no `Fence::DmaWrite` between (Linux's `writel()` orders it); `cleanup` (and so `down`) now fences first, and takes `H: Hal`. `ISR_VEC_MAP_REG` is `unordered` (a per-vector acknowledge publishes nothing). Earlier findings: `RxQueue::fill`/`reset_descriptors` ended without a `Fence::DmaWrite` after the last `DescOwn` store, so the next register write (`GPHY_OCP` in `init_phy`, `Cfg9346` in `hw_start`) could overtake it (Linux orders it with `rtl_hw_start()`'s `writel()`s); `RxQueue::addr_at` read the shared descriptor without `sync_for_cpu` |
| Surprise removal | T2 | `tests/audit.rs`: the register block vanishes (`probe::Faulty` + `probe::fault::Removal`) at every access index of attach, reset, MAC address, rings, `up` and a link check, on all four chips and on RTL8127A bringing up four RSS rings; every run ends `Kind::Gone` (or `Ok` having lost no read), none panics, none hangs (`Sim::run_within`, 60 s of virtual time). Finding fixed: the address read a byte (or ERI word) at a time returned a valid-looking mix of real and all-ones bytes (`00:e0:4c:68:ff:ff`) as `Ok(Some(..))`; `read_mac_addr` now confirms `TxConfig != ~0` after the read (regression `mac_address_from_a_device_leaving_mid_read_is_gone`) |
| Whole stack | T2+ | `r8169_wasm_demo` under `wasmtime` for all four chips |

Counts: 46 unit tests (13 proptests), 39 scenario tests (1 proptest; 4 of them the probe audits and removal sweeps; 6 in `tests/rss.rs`) and 2
model tests; 24 Kani harnesses (`scripts/kani.sh -p halos-r8169`). No QEMU
(no device to emulate against).

## Performance

`cargo bench -p halos-r8169` (criterion, `NopHal` + `ArrayMmio` + `HostDma`,
256-entry rings, 1514-byte frames; x86_64, measured with other builds
running on the machine, before cohesion pass 4 and not re-run since):

| Operation | Time |
|-----------|------|
| `tx_enqueue_kick` (one descriptor, fences, `TxPoll`) | 7.4 ns |
| `tx_enqueue_kick_csum_vlan` | 7.0 ns |
| `tx_transmit_reclaim` (transmit, device completes, reclaim) | 7.9 ns |
| `tx_reclaim_pending` (one load, still owned) | 1.1 ns |
| `rx_receive_repost` (receive one frame, re-post its buffer) | 6.6 ns |
| `rx_poll_empty` (one load) | 2.2 ns |
| `irq_status_decode` (read `IntrStatus`, decode) | 5.6 ns |

## Integrating

See the "Wiring it into a kernel" block in `src/lib.rs`. In short:
`Config::for_pci(PciKey::read_from(&pci))`, `Controller::new(bar, cfg)`, `reset`,
`read_mac_addr` (+ a random address if `None`) and `set_mac_addr`; at open
build the rings, `rx.fill`, `up(hal, &pci, fw, &mut tx, &mut rx)`; in the
interrupt `irq.take_irq()` on the `IrqHandle` (masks and acks; no `hal`),
`check_link` on `link_change` from the control context, poll the rings,
`irq.enable()`; `recover` after `pci_error`, a Tx timeout or
a control-path timeout; `down` at close. PHY firmware is optional:
`Firmware::parse(blob, ctrl.chip_info().fw_name?)`, as Linux's
`request_firmware()`; without it the firmware step is skipped as Linux
skips it.

## Known gaps

* RSS is Linux's: on `VER_80` only, only with 30..32 vectors, the default
  table (`i % rings`; Linux has no `set_rxfh` for r8169 either) and a key
  the caller supplies (Linux: random per boot; `rss::DEFAULT_KEY` is the
  Microsoft test key). The wanted queue count
  (`netif_get_num_default_rss_queues()`) is the caller's `Config::rss_queues`.
  One Tx ring, as Linux. Per-ring statistics are the caller's.
* The Rx address shadow lives in the ring's own memory after the
  descriptors (no allocation, one `DmaBuffer` per ring), so on non-coherent
  DMA a post and an `addr_at` each cost an 8-byte cache operation the
  device never needs; a caller-typed shadow would avoid it at the price of
  a second buffer per ring.
* The model hashes IPv4 and TCP/UDP over IPv4 only; IPv6 frames go
  unhashed to ring 0 there (the driver programs every type Linux does).
* **Model-tested only.** QEMU has no r8169; nothing here has run against
  silicon. The model is written from Linux's register usage (Realtek
  publishes no datasheet), so behaviour Linux does not reveal (exact
  `PHYstatus` speed bits on 2.5G parts, MAR byte order on 8169 vs 8168) is
  the model author's reading.
* Linux continues after most timed-out `rtl_loop_wait_*()` calls; this crate
  returns `Error::Timeout` and marks the controller `Failed`, except in
  `cleanup` where a quiesce timeout is reported through `hw::ignore`
  (`Event::Ignored` under `Wait::Quiesce`) and the reset goes ahead, as in
  Linux.
* Five single-version checks remain as Linux writes them, each one line:
  the Gigabyte RTL8110SCd board fixup (`VER_05` and a subsystem id), the
  8117 OOB base and the 8168dp OCP status register inside the ERI/OCP
  protocols (`access.rs`), and the `VER_34` ERI copy and `VER_40` suspend
  quirk are behaviour-row columns; every `switch`/range ladder is a row
  column.
* Rings have no 256-descriptor ceiling any more: the ring end is a
  descriptor bit (`RingEnd`), so any size of at least 2 the caller's memory
  holds works; `NUM_TX_DESC`/`NUM_RX_DESC` remain as Linux's defaults.
* `fw.rs`: a blob that loops without touching hardware (Linux would spin in
  the kernel) is abandoned after `4 * len + 4` effect-free actions with
  `FwError::OutOfRange`.
* Not implemented: Wake-on-LAN (`rtl_wol_*`, `rtl_prepare_power_down`'s WoL
  half, `rtl_set_d3_pll_down` with WoL), EEE configuration via ethtool,
  LEDs (`r8169_leds.c`), the RTL8127 SFP/SerDes link (`rtl_sfp_*`), RTL8116AF hidden
  functions, `rtl8169_pcierr_interrupt`'s `PCI_STATUS` clearing is the
  caller's (`pcie::status_get_and_clear_errors`), Tx timeout detection is
  the caller's timer, phylink/phy-driver behaviour of
  `drivers/net/phy/realtek/` (link state comes from `PHYstatus`; 2.5G+
  speeds read as no speed).
* The model emulates four chips (8168h, 8125B, 8169SC, 8127A); the other 43
  versions' tables are checked only as data.
* Fixed during completion: Linux's `ether_crc()` is
  `bitrev32(crc32_le(~0, ..))`; the first draft computed `crc32_be`, which
  would have put every multicast group in the wrong `MAR` bit. Several
  inherited unit-test expectations (row counts, the 8110 xid example) were
  wrong and were corrected against the Linux source.
