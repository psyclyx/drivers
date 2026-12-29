# halos-rtw88 (`rtw88`)

A pure, verified, `no_std`, `forbid(unsafe_code)` transport for Realtek's
rtw88 PCIe Wi-Fi parts: the hardware knowledge of Linux
`drivers/net/wireless/realtek/rtw88` without the kernel. Model:
`halos-rtw88-model` (`model/`).

## Scope

The bus transport only (wave 10, closing the rtw88 half of the rtw89
completion gap):

* **Chip rows** for RTL8822BE, RTL8822CE, RTL8821CE, RTL8723DE and
  RTL8814AE ([`chip`](src/chip.rs)): Linux's `struct rtw_chip_info`
  restricted to what the transport reads (firmware CPU, descriptor sizes,
  e-fuse sizes and layout, TX/RX FIFO sizes, reserved pages, `sys_func_en`,
  the PCIe `rqpn`/`page_table` rows, priority-queue counters, PCIe PHY
  parameters, `cfg_ldo25`/`efuse_grant`, LPS deep modes) and every
  `chip->id ==` branch of `pci.c`/`mac.c` as a field (CLKDLY, completion
  timeout, AUX clock from cut D, RFE-keyed tweaks, `PFM_WOWL` double toggle,
  BT-device recovery, RX ASPM). The PCI ids are [`quirks`](src/quirks.rs),
  with Linux's DMI table (`rtw_pci_quirks[]`) as data. RTL8814AE shares the
  3081 shape and is a row; RTL8821AE has no rtw88 PCI id (USB only).
* **Power sequences as data** ([`seq`](src/seq.rs), [`power`](src/power.rs)):
  every chip's `card_enable_flow`/`card_disable_flow` sub-sequences, PCIe
  rows only, extracted mechanically from the Linux sources (values
  unchanged), run by one interpreter with `cut_version_to_mask()`
  filtering and `rtw_pwr_cmd_polling()`'s `PFM_WOWL` retry;
  `rtw_mac_pre_system_cfg()`, `rtw_mac_power_switch()` (resident-firmware
  RPWM toggle, `REG_CR == 0xea`, "already on" → off then on),
  `__rtw_mac_init_system_cfg()` and its 8051 form.
* **E-fuse** ([`wire::efuse`](src/wire/efuse.rs)): the physical dump
  (grant, bank, LDO 2.5 V off, one `EF_FLAG` handshake per byte), the
  physical-to-logical replay as a pure codec, the fields the transport and
  the MAC read per chip layout, with `rtw_chip_efuse_info_setup()`'s
  defaults; the firmware's hardware feature report in `REG_C2HEVT`.
* **Firmware** ([`wire::fw`](src/wire/fw.rs), [`fwdl`](src/fwdl.rs)): the
  3081 header (size check, DMEM/IMEM/EMEM with checksum trailers, version,
  feature word) and the 8051 legacy header; the 3081 download as a pure
  plan of steps (`fwdl::steps`) executed through the reserved page (the
  beacon queue, `BCN_VALID`) and the DDMA engine with its checksum, with
  the six-register backup/restore, platform reset, LTE-coex register 0x38
  save/restore, end flow and `FW_READY` validation (firmware key); the
  8051 download through the `0x1000` window page by page with
  `FWDL_CHK_RPT` and `FW_READY_LEGACY`.
* **MAC init, transport half** ([`fifo`](src/fifo.rs), `mac.rs`): the TX
  FIFO's reserved-page layout (`rtw_set_trx_fifo_info()`) and public-queue
  count as pure arithmetic, `txdma_queue_mapping()`,
  `priority_queue_cfg()` (both CPU families, LLT self-init),
  `init_h2c()` (H2C queue bounds and the empty check),
  `rtw_drv_info_cfg()`, `rtw_pci_interface_cfg()`, the priority-queue
  flush.
* **H2C/C2H channel** ([`wire::h2c`](src/wire/h2c.rs), [`ctrl`](src/ctrl.rs)):
  the four `HMEBOX` mailboxes in turn (sync `try_h2c_command`, async
  `h2c_command` bounded on `HMETFR`), H2C packets with sequence numbers
  on the H2C queue (`submit_h2c_packet`; general-info and PHY-DM-info at
  start), C2H events decoded off the RX ring, and `h2c_query`: an H2C
  whose C2H answer (by id and optional sequence) is awaited while every
  other packet is delivered to the caller (`rtw_coex_info_request()`'s
  shape).
* **PCIe buffer-descriptor rings** ([`tx`](src/tx.rs), [`rx`](src/rx.rs),
  [`rsvd`](src/rsvd.rs)) over the family crate's `realtek::ring::BdIndex`
  (the `wp`/`rp` arithmetic of `avail_desc()`, `rtw_pci_tx_isr()` and
  `rtw_pci_get_hw_rx_ring_nr()`, shared with rtw89; Kani there); a TX queue's ring (two-entry descriptors, the
  packet descriptor in ring memory, the frame as the caller's `Segment`,
  inline payloads for H2C packets, forced queue selects); the RX ring
  (tag check, Linux's descriptor checks and drops, C2H events, NAPI
  budget); the beacon queue as the reserved-page writer;
  `rtw_pci_reset_buf_desc()` + `rtw_pci_dma_reset()` over the remembered
  ring layout; the TX flush.
* **Interrupts** ([`irq`](src/irq.rs)): Linux's masks, `take_irq` (mask,
  read `HISR0/1/3`, acknowledge) returning plain data, `enable` with or
  without `ROK`.
* **PCIe PHY and link** ([`pcie`](src/pcie.rs)): MDIO and DBI windows,
  `rtw_pci_phy_cfg()` (per-cut parameters, CLKREQ, RTL8821CE completion
  timeout, RTL8822CE tweaks), `rtw_pci_link_ps()` with its user count,
  the RFE-6 CLKREQ pad across suspend.
* **Recovery and power save**: `on_c2h_cmd` (the firmware-crash
  interrupt: `REG_MCU_TST_CFG == VAL_FW_TRIGGER` → dump, clear,
  [`Escalation::Restart`](src/ctrl.rs); a PCIe slot reset, `rtw_pci_io_slot_reset()`, the same), `power_mode`/`deep_ps` (the
  RPWM/CPWM LPS-deep handshake with LCLK/PG/TX-wake per firmware features;
  a missing acknowledgement escalates per `Recovery::lps_ack`, Linux's
  "warn and carry on" by default).

Not here (the 802.11 MAC's): mac80211 glue, the chips' `mac_init`
protocol registers (run between [`init_trx`] and [`init_drv_info`]),
`phy_set_param` (BB/RF/AGC tables, calibration), rate control, coex logic,
keys, scanning offload, WoWLAN, the reserved-page *contents* (beacon, null
frames), the firmware crash-dump file (`rtw_fwcd_*`).

[`init_trx`]: src/ctrl.rs
[`init_drv_info`]: src/ctrl.rs

## Linux files covered

`pci.c`, `pci.h` (rings, interrupts, setup/start/stop, deep PS, PHY/link,
reserved page, H2C queue), `mac.c`, `mac.h` (power switch, system config,
download for both CPUs, DDMA, FIFO layout, queue mapping, priority
queues, H2C queue init, drv info, flushes), `fw.c`, `fw.h` (H2C
mailboxes and packets, C2H decode, reserved-page writes, general/PHY-DM
info, BT MP query, BT-device recovery, debug dump registers), `efuse.c`,
`efuse.h`, `main.c` (`rtw_chip_parameter_setup()`,
`rtw_chip_efuse_info_setup()`, `rtw_dump_hw_feature()`, `rtw_power_on()`,
`rtw_power_off()`, firmware info, LPS deep mode), `ps.c`
(`rtw_power_mode_change()`), `tx.c`, `tx.h` (TX descriptor, H2C and
reserved-page descriptors, checksum, AC → queue), `rx.c`, `rx.h`
(`rtw_rx_query_rx_desc()`), `util.c` (`check_hw_ready()`, LTE coex),
`reg.h`, `main.h`, the chip files `rtw8822b.c`, `rtw8822c.c`,
`rtw8821c.c`, `rtw8723d.c`, `rtw8723x.c`, `rtw8814a.c`,
`rtw8814a_table.c` (rows, power sequences, PHY parameters, e-fuse
layouts, LDO/grant ops) and `rtw8822be.c`, `rtw8822ce.c`,
`rtw8821ce.c`, `rtw8723de.c`, `rtw8814ae.c` (PCI ids).

## Layout and ownership

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M>` | control | registers, chip row, cut/RF paths, lifecycle, H2C mailbox index and packet sequence, FIFO layout, firmware image facts, `Detected` (e-fuse, feature report, link control), ASPM users, LPS-deep flag, the ring layout last programmed |
| `TxRing<D, M>` | data (one per TX queue used; the H2C queue's is the control path's) | descriptors, packet-descriptor slots, indexes, doorbell register |
| `RsvdPage<D>` | control | the beacon queue's descriptor and one packet buffer |
| `RxRing<D, M>` | data | descriptors, one buffer per descriptor, indexes, RX tag |
| `IrqHandle<M>` | irq | register handle, masks, whether `HIMR3` exists |

Fences are the driver's: doorbells, `BCN_WORK` and ring programming are
preceded by `Fence::DmaWrite`, buffer reads after the device index by
`Fence::DmaRead`, every descriptor/slot/buffer access by
`sync_for_device`/`sync_for_cpu`. All DMA addresses are 32-bit (Linux
never raises the mask); a buffer the descriptors cannot reach is
`Invalid::BufferAddress`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; wasm demo under wasmtime |
| ring index arithmetic | T3 | in the family crate `realtek::ring` (`BdIndex`, `avail_desc`): its Kani harnesses and proptests check TX avail against `avail_desc()` (one held back), `tx_recalc` against `rtw_pci_tx_isr()`'s count (unpublished indexes refused), RX recalc + advance meeting the device |
| `wire::bd` | T3 | Kani: TX/RX descriptor round trips, `psb_len` is Linux's and covers the packet, RX tag sequence; proptests |
| `wire::efuse` | T3 | Kani: every header decodes into range; replay of any 10-byte map never writes out of bounds; proptest against a direct model of the log; unit: one- and two-byte headers, Linux's defaults |
| `fifo` | T3 | Kani: the layout is stacked below the top with the driver's pages at the boundary (both CPU families, any size, CSI pages), H2C queue inside the FIFO and its free count; unit: every chip row's numbers |
| `wire::txdesc` | T3 | Kani: round trip of every in-range field, checksum cancels; proptests; Linux's H2C and reserved-page descriptors |
| `wire::rxdesc` | T3 | Kani: an accepted packet lies in its buffer past the descriptor, encode/decode round trip; proptests incl. totality; Linux's rules |
| `wire::h2c` | T3 | Kani: H2C packet round trip, feature-report streams always usable; proptests; Linux's layouts (BT MP query, general info) |
| `wire::fw`, `fwdl::steps` | T3 | Kani: download parts tile any memory, parsed memories lie in the file back to back (any header); proptests: parser totality, chunks; unit: both header forms, steps |
| `power`, `pcie` | T3 | Kani: contiguous poll masks are their field, `cut_version_to_mask()`, DBI address word for every address; unit: every table's polls are fields, MDIO pages |
| `irq`, `queue`, `quirks`, `chip` | T1 | unit tests: take/ack/mask over `ArrayMmio`, registers, ids and DMI rows, row consistency |
| bring-up, data path, H2C/C2H, recovery | T2 | 32 scenario tests against the model: every chip row brought up (3081 reserved page + DDMA with memories compared byte for byte; 8051 window), probe (e-fuse, MAC address, feature report, powered off after), PCIe PHY rows per chip and DMI-disabled ASPM, MAC left on, stop/restart, FIFO and queue-map registers; frames out and back, forced queue selects, wrap-around and back-pressure, NAPI budget, C2H on the RX ring, rings moved as buffers + state, interrupt masking, flushes, refused rings and memory; mailboxes in turn and busy, H2C packet sequences, H2C query with other C2Hs delivered and its timeout, reserved pages after bring-up, firmware crash → restart, LPS deep PG/LCLK, TX-idle gating, ASPM L1 users; faults: no power (with the `PFM_WOWL` retry), beacon/DDMA stuck, checksum, firmware hang, bad key, 8051 report and ready, LLT stuck (both families), H2C queue mismatch, e-fuse stuck, bad file, vanish |
| audit | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` over bring-up, a frame round trip with its reclaim, a mailbox command and an H2C packet on RTL8822BE and RTL8723DE: no findings; surprise removal at every one of the 323 (RTL8822BE), 2405 (RTL8723DE, the 8051 window) and 2382 (the RTL8821CE probe, e-fuse dump included) register accesses ends `Gone` or `Ok` with no lost read |

Counts: 36 unit tests (incl. 15 proptests), 37 integration tests, 1 model
test, 17 Kani harnesses (`scripts/kani.sh -p rtw88`, all verified). Miri:
`PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-rtw88
--lib --test bringup --test datapath --test control --test faults`: the
unit tests pass (36); the scenario tests are slow under Miri and were
not run to completion (the first three bring-up tests passed).

The power sequences and PCIe PHY parameter tables (`src/seq.rs`) are
generated from the Linux sources by a table extractor (PCIe rows kept,
order, cut masks and values unchanged); the audit and bring-up scenarios
exercise every chip's tables against the model's power state machine.

## Control-future sizes

Over `ZeroMmio`/`NopHal` (`tests/send.rs`): `probe` 1456 B,
`download_firmware` 1112 B, `bring_up` 1232 B, `power_on` 560 B,
`init_pci` 528 B, `init_trx` 512 B, `stop` 520 B, `write_rsvd_page`
536 B, `h2c_command` 328 B, `h2c_query` 392 B, `power_mode` 264 B,
`deep_ps` 288 B, `link_ps` 408 B. `Controller` is 704 B; a `TxRing` is
its two buffers plus 40 B.

## Benchmarks

`benches/datapath.rs` (transmit + kick + reclaim, H2C packet submit +
kick + reclaim, RX poll + next + release + publish, `take_irq`, ring math,
TX descriptor encode, RX descriptor decode + check, e-fuse replay,
firmware header parse) compiles in the gate; no numbers measured.

## Integrating

```text
cfg   = Config::for_pci(PciKey::read_from(&pci))?        // None: no rtw88 id table binds it
ctrl  = Controller::new(bar2, cfg)?                      // reads the cut, writes nothing
rings = RsvdPage::new(..), TxRing::new(H2c ..), TxRing::new(Be ..), RxRing::new(..)
info  = ctrl.probe(hal, &plans, &mut rsvd, fw, phy, log).await?   // e-fuse, MAC, features
ctrl.init_pci(hal, &pci).await?
ctrl.bring_up(hal, &plans, &mut rsvd, &mut h2cq, fw).await?
irq   = ctrl.irq_handle()                                // take_irq → reclaim / RX / on_c2h_cmd
```

See `lib.rs` "Wiring it into a kernel" for the data path and recovery,
and `model/examples/rtw88_wasm_demo.rs` for all of it running.

## Toward shared wireless crates

What would lift into a `spec/ieee80211` once the wireless lanes agree
(the same list the rtw89 README keeps, seen from the older generation):

* `RxDesc`'s rate, bandwidth, CRC/ICV errors and TSF are an rtw88
  encoding of the radiotap-like receive status every transport produces;
* `TxQueue::for_ac()` is `ac_to_hwq[]`: it takes mac80211's AC numbering
  (`IEEE80211_AC_VO` = 0 .. `_BK` = 3, not 802.11's ACI), the queue is
  the transport's;
* the TX descriptor's rate/aggregation/security fields are decided by the
  MAC from the 802.11 header and station state; a shared TX-control
  record would let one MAC fill rtw88's and rtw89's.

Cohesion pass 5 lifted none of these: no two drivers share any of them
in code (the rate and bandwidth fields are vendor codes, `for_ac()` has
no counterpart in rtw89), so a `spec/ieee80211` would have no second
consumer until a MAC layer exists.

What it did lift: the 12-bit host/device index register format, the
reserved-1 TX ring rule and the `wp`/`rp` arithmetic, which rtw88 and
rtw89 had as copies, are `BdIndex` in the Realtek family crate
(`drivers/wireless/realtek`). The H2C/C2H formats and mailboxes, the
power-sequence forms, the e-fuse (only rtw88 parses one) and the
buffer-descriptor layouts differ between the generations and stay here.

## Known gaps

* **The MAC's half of power-on**: `chip->ops->mac_init` (protocol, EDCA,
  WMAC registers), `phy_set_param` (BB/RF/AGC tables and calibration),
  `mac_postinit`, coex setup and `REG_RCR` are the 802.11 MAC's; the
  reserved-page contents (`rtw_build_rsvd_page()`) and the H2C commands
  that point the firmware at them too.
* **E-fuse**: only the fields the transport and a MAC need first (MAC
  address, RFE/board options, crystal, thermal, PA/LNA types, country)
  are decoded; TX power tables (`txpwr_idx_table`) and RTL8814A's
  RFE/amplifier/RF-type overrides are left in the logical map for the
  caller.
* **Firmware crash dump** (`rtw_fwcd_*`, `rtw_fw_dump_fifo()`): the
  crash is detected, cleared and escalated; the FIFO/register dump file is
  not assembled (the registers Linux prints are in `FwDump`).
* **Deviations from Linux**, deliberate: a power sequence is followed by one presence read of
  `REG_SYS_CFG1` (the removal sweep found a removal during the power-off
  sequence's read-modify-writes went unnoticed); a device index beyond the ring
  (or, on TX, beyond what was published) is `Fault::BadIndex` (Linux
  counts with it); a full H2C queue is reaped before an H2C packet (Linux
  fails with `-ENOSPC` until the interrupt reaps it); an H2C mailbox
  timeout is an error to the caller (Linux logs and drops the command);
  the e-fuse replay bounds a word against `log_idx + 2` (Linux's
  `log_idx + 1` is the same for its even map sizes); `wait::field` looks
  before its first sleep where Linux's e-fuse loop `udelay(1)`s first.
* No 8703B/8723B/8821A/8812A rows (their PCIe parts do not exist in
  rtw88); no USB/SDIO transports.
* No QEMU scenario: QEMU emulates no rtw88 device.
