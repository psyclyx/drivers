# halos-rtw89 (`rtw89`)

A pure, verified, `no_std`, `forbid(unsafe_code)` transport for Realtek's
rtw89 PCIe Wi-Fi parts: the hardware knowledge of Linux
`drivers/net/wireless/realtek/rtw89` without the kernel. Model:
`halos-rtw89-model` (`model/`).

## Scope

The bus transport only (wave 7, "host side only"):

* **Chip rows** for RTL8852AE, RTL8852BE, RTL8851BE, RTL8852CE and
  RTL8922AE ([`chip`](src/chip.rs)): Linux's `struct rtw89_pci_info` per
  chip (DMA register sets `rtw89_pci_ch_dma_addr_set`/`_v1`/`_be`, BD RAM
  tables, ring rules `rx_ring_eq_is_full`/`check_rx_tag`/`no_rxbd_fs`,
  release-report and address-info formats, interrupt layout and masks,
  DMA stop/busy registers, the per-chip pre-init tuning), the descriptor
  formats, the download-mode DLE layout, the firmware file name. Every
  `chip_id ==` branch and `pci_info` function pointer in Linux is a field.
  The PCI id table and subsystem quirks are [`quirks`](src/quirks.rs).
* **Power on/off as data** ([`power`](src/power.rs), [`prog`](src/prog.rs)):
  RTL8852A's `rtw8852a_pwron[]`/`pwroff[]` tables (Linux's
  `struct rtw89_pwr_cfg` form) and the `rtw8852b_pwr_on_func()`,
  `rtw8851b_pwr_on_func()`, `rtw8852c_pwr_on_func()` and
  `rtw8922a_pwr_on_func()` functions (and their power-off halves),
  RTL8922A's `rtw89_mac_reset_pwr_state_be()` and every chip's
  `enable_bb_rf` written as the same `Op` tables (write/set/clear/mask/
  read-modify-write, labelled polls under per-function bounds, delays,
  XTAL SI and MDIO commands, indirect writes, `If` rows on cut, RFE type
  and e-fuse, `IfReg` rows on a register), run by one interpreter.
* **PCIe TX/RX buffer-descriptor rings** ([`ring`](src/ring.rs),
  [`tx`](src/tx.rs), [`fwcmd`](src/fwcmd.rs), [`rx`](src/rx.rs)): the
  `wp`/`rp` arithmetic of `rtw89_pci_dma_recalc()` and friends is the
  Realtek family crate's `realtek::ring::BdIndex` (shared with rtw88;
  Kani there), a TX data channel with its WD page pool (descriptor +
  WD body + WP info + address info, released when both the hardware index
  and the RPQ release report say so), the FWCMD channel with Linux's
  multi-tag hold-back, RXQ/RPQ rings with tag checking, `FS`-less
  segmentation and the `eq_is_full` convention.
* **Firmware file** ([`wire::fw`](src/wire/fw.rs)): the multi-firmware
  container and its cut selection (`rtw89_mfw_recognize()`), header v0/v1
  parsing with sections, checksum trailers, dynamic headers and security
  sections (MSSC signatures and the formatted MSS key pool), and the
  header as downloaded (`__rtw89_fw_download_tweak_hdr_v0/_v1()`).
* **Firmware download** ([`ctrl`](src/ctrl.rs), [`mac`](src/mac.rs)): AX
  `rtw89_mac_disable_cpu_ax()`, `rtw89_mac_enable_cpu_ax(dlfw)`, the
  `H2C_PATH_RDY`/`FWDL_PATH_RDY` handshake, the header as an H2C, sections
  in `FWDL_SECTION_PER_PKT_LEN` parts, `WCPU_FW_INIT_RDY`, five attempts;
  BE (`mac_be.c`) `rtw89_mac_disable_cpu_be()` (hold after reset),
  `set_cpu_en()`/`wcpu_on()` (ROM cut, boot debug registers), the
  secure-boot allocation, `H2C_PATH_RDY`/`DLFW_PATH_RDY` (one second),
  sections in the header's `PART_SIZE`, the `WCPU_FWDL_DONE` check and the
  `fwdl_status_map[]` translation. Before it, `rtw89_mac_partial_init()`'s
  transport half: HCI DMA, `hci_func_en`/`dmac_func_pre_en` as a chip
  table (RTL8852C's HAXI mode, RTL8922A's DMAC address mode), the
  download-mode DLE quotas (AX and BE encoders: start offsets, 13 PLE
  rows, reserved sizes) and HFC H2C path (AX or BE registers), the PCIe
  pre-init (`pci.c`; or `rtw89_pci_ops_mac_pre_init_be()`: IO-recovery
  timers, HAXI stop/clear/idle, mode, rings, BD RAM bound, debounce, LDO,
  PCIe settings, PCIe SER), and `rtw89_mac_fwdl_preconfig_be()`.
* **H2C/C2H channel**: a sync `submit_h2c` (sequence numbers, the AX
  every-fourth receive-ack), done-ack matching (`H2cTicket`), the `async`
  `h2c_command` wrapper that polls RXQ under a bound and hands every other
  packet to the caller; the register mailbox (`rtw89_fw_msg_reg()`).
* **Interrupts** ([`irq`](src/irq.rs)): the three layouts
  (`recognize_intrs`, `_v1`, `_v2`), normal and recovery masks,
  `IrqHandle::take_irq` (mask, read, acknowledge, decode) returning plain
  data.
* **SER** ([`ser`](src/ser.rs)): `rtw89_ser_notify()`'s classification
  and the state machine of `ser.c` as a sync value returning a `Plan` of
  actions in Linux's order and an `Escalation` (none, level-1 handshake in
  progress, level-2 restart); `Controller::ser_handle` performs the
  register actions (post-M0/M2/M4 messages, level-1 DMA stop/start) under a
  `Recovery` policy and hands the ring resets and queue stops to the caller;
  `fw_error` reads and folds the error code, `fw_dump` the state Linux prints.

* **Start** ([`ctrl`](src/ctrl.rs), [`pcie`](src/pcie.rs)): the chip's
  `enable_bb_rf` table (RTL8852C's includes XTAL SI writes, so `start` is
  `async`), the PCIe post-init (`rtw89_pci_ops_mac_post_init_ax()`, or
  `_be()` with `rtw89_pci_ltr_set_v2()` and `rtw89_pci_configure_mit_be()`),
  interrupts on. `stop` runs `rtw89_pci_ops_deinit()` for either
  generation.

Not here (the 802.11 MAC's, by the wave's rules): mac80211 glue, rate
control, scanning, keys, the DMAC/CMAC `sys_init`/`trx_init`, BB/RF, coex,
power save, WoWLAN.

## Linux files covered

`pci.c`, `pci.h` (rings, interrupts, pre/post-init, LTR, level-1 recovery
steps), `pci_be.c` (BE register set, interrupt layout, pre/post-init,
deinit, LTR v2, mitigation), `mac.c`, `mac.h` (power switch, DLE/HFC
download layout, CPU enable, download handshake, halt-register SER
messages, register mailbox), `mac_be.c` (power-state reset, BE DLE/HFC
encoders, `dmac_func_pre_en`, CPU disable/enable, download status and
path ready, XTAL SI), `fw.c`,
`fw.h` (file formats, download, H2C/C2H headers, acks), `ser.c`,
`core.c`/`core.h`/`txrx.h` (TX WD body, FWCMD descriptor, RX descriptor
decode, queue-selector map), `reg.h`, `rtw8852a.c`, `rtw8852b.c`,
`rtw8851b.c`, `rtw8852c.c`, `rtw8922a.c` (power sequences, DLE rows, chip
facts), `rtw8852ae.c`, `rtw8852be.c`, `rtw8851be.c`, `rtw8852ce.c`,
`rtw8922ae.c` (PCI rows and ids).

## Layout and ownership

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M>` | control | registers, chip row, lifecycle, H2C sequence and mailbox counters, SER machine, the ring layout last programmed |
| `TxRing<D, M, P>` | data (one per TX channel used) | descriptors, `P` WD pages, page states, doorbell register |
| `FwCmdRing<D, M>` | control (command channel) | descriptors, one buffer slot per descriptor, the multi-tag window |
| `RxRing<D, M>` ×2 | data (RXQ, RPQ) | descriptors, one buffer per descriptor, tag and segment state |
| `IrqHandle<M>` | irq | register handle, layout, masks of the current mode |

Release reports are plain `Rpp`s applied to the named `TxRing`; C2Hs are
RX packets matched to `H2cTicket`s. Fences are the driver's: doorbells
and ring publication are preceded by `Fence::DmaWrite`, buffer reads after
a hardware index by `Fence::DmaRead`, every descriptor/page/buffer access by
`sync_for_device`/`sync_for_cpu`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; wasm demo under wasmtime |
| `ring` (`Holdback`) | T3 | Kani: the multi-tag window never lets the host reach a held slot; proptest over random reclaim/fill sequences |
| ring index arithmetic | T3 | in the family crate `realtek::ring` (`BdIndex`): its Kani harnesses and proptests check TX avail/advance and recalc against `rtw89_pci_get_avail_txbd_num()` and `rtw89_pci_dma_recalc()`, RX recalc/next/advance (both `eq_is_full` conventions, Linux's unwrapped `wp + 1`), reset, index fields |
| `wire::bd` | T3 | Kani: TX/RX BD round trip (40-bit), RX info round trip and tag sequence, v1 address-info split (coverage, `LS`, addresses), release reports v0/v1; proptests |
| `wire::h2c` | T3 | Kani: H2C header and both acks round trip, mailbox length; proptests incl. totality |
| `wire::rxdesc`, `wire::txwd` | T1 | proptests: AX/BE descriptor round trips, payload offsets, decode never reads past its source; WD body v0/v1 round trip, FWCMD descriptors against Linux's bit layout |
| `wire::fw` | T1 | proptests: parser totality and bounds on arbitrary bytes, built suits round trip; unit tests: rejections, security trailers, container cut selection |
| `mac` (DLE encoders, BE status map) | T3 | Kani: AX and BE `PKTBUF_CFG` fields (BE start bounds from `srt_ofst`), quota encoding, BE WDE rows (row 2 zeroed, WCPU max never below its min), `fwdl_status_map[]` (only field 3 is ready, failures exactly fields 4..=7); unit: every DLFW layout (8852A/B/C, 8922A) fills its FIFO, Linux's 256-page BE pre-cost encodes as 0 |
| `prog` | T3 | Kani: a contiguous mask is its field; unit: conditions; every power, `enable_bb_rf`, PCIe and BE MAC table's polled masks are fields and poll values lie inside them |
| `ser` | T3 | Kani: classification totality, crash codes are level 2, over any three events an alarm is pending exactly outside idle and the escalation matches the state; unit: Linux's level-1 sequence, timeouts to level 2, pre-M0 |
| `irq` | T1 | unit tests over `ArrayMmio`: read, mask, acknowledge, modes, gone |
| bring-up, data path, H2C/C2H, SER | T2 | 45 scenario tests against the model: RTL8852B/8852A/8851B/8852C/8922A bring-up (function and table power forms; 8852C over HAXI, 8922A through the BE MAC, PCIe and download), frames through each after bring-up, stop and restart of each, MAC-left-on retry (AX) and power-state reset without retry (BE), the model refusing another chip's power sequence (8852B's on 8852C, 8852C's on 8922A), 8922A without its secure-boot allocation failing security, BE checksum/hang/no-path faults, container firmware, stop/restart, frames out/back/released, wrap-around, back-pressure, reset drops, H2C done-acks/echo/failure/200 commands through the multi-tag window, register mailbox, firmware events, an RX ring moved as buffers + `state()` (`from_parts`), SER level 1 (with and without pre-M0), level-2 escalation, watchdog, crash dump; RTL8852C (HAXI) and RTL8922A (BE: `eq_is_full`, tags, no `FS`) ring round trips and tag faults; faults: checksum after 5 attempts, hang, no H2C path, no power, stuck DLE, no acks, bad file, vanish, out-of-order calls |
| audit | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` over bring-up, a frame round trip with its release, and an H2C, on RTL8852B (`AX` map), RTL8852C (`AX_V1`) and RTL8922A (`BE`): no findings; surprise removal at every one of the 337 / 350 / 394 register accesses ends `Gone` or `Ok` with no lost read |

Counts: 40 unit tests (incl. 15 proptests), 48 integration tests, 13
Kani harnesses (`scripts/kani.sh -p rtw89`, all verified). Miri:
`PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-rtw89
--lib --test bringup --test datapath --test ser --test faults --test rings`.

Findings the audit produced: `prepare` (and SER's ring reprogramming, and
`Controller::program_rings`) now issue `Fence::DmaWrite` before writing
ring registers: the zeroed descriptors must be visible before the device
learns where they are (Linux's `writel()` orders them implicitly).

## Control-future sizes

Over `ZeroMmio`/`NopHal` (`tests/send.rs`): `power_on` 640 B, `prepare`
728 B, `download_firmware` 2016 B (the 208-byte header copy), `start`
568 B, `bring_up` 2152 B, `stop` 560 B, `h2c_command` 312 B, `msg_reg`
408 B, `fw_error` 296 B, `ser_handle` 584 B, `ser_tick` 568 B.
`Controller` is 1128 B (its `Timeouts` carry the BE bounds); a
`TxRing` carries 4 B of page state per page plus its FIFOs (8256 B for
`P = 4` with `HostDma<[u8; 4096]>` buffers inline).

## Benchmarks

`benches/datapath.rs` (transmit+kick+reclaim+release, H2C
submit+kick+reclaim, RX poll+next+release+publish, `take_irq`, ring math,
RPP and RX descriptor decode, firmware header parse) compiles in the gate;
no numbers measured.

## Integrating

```text
cfg   = Config::for_pci(PciKey::read_from(&pci))?        // None: no rtw89 id table binds it
ctrl  = Controller::new(bar2, cfg)?                      // reads the cut, writes nothing
rings = FwCmdRing::new(..), RxRing::new(Rxq ..), RxRing::new(Rpq ..), TxRing::new(Ach0 ..)
ctrl.bring_up(hal, &pci, &[plans..], &mut fwcmd, firmware_file).await?
irq   = ctrl.irq_handle()                                // take_irq → rxq / rpq / fw_error / wdt
```

See `lib.rs` "Wiring it into a kernel" for the data path and SER loop,
and `model/examples/rtw89_wasm_demo.rs` for all of it running.

## Toward shared wireless crates

What would lift into a `spec/ieee80211` once the wireless lanes agree:

* the RX status this crate decodes as plain fields (`RxDesc`: rate, bandwidth,
  GI/LTF, CRC/ICV errors, A1 match, A-MPDU, PPDU type, free-run counter) is
  an rtw89 encoding of a radiotap-like record every Wi-Fi transport
  produces; a shared `RxStatus` would let the MAC consume any of them;
* access categories → queues: Linux's `qsel_to_txch()` maps BE/BK/VI/VO
  and the management/high queues per band (not implemented here: the
  caller picks the `TxCh`); the AC/TID numbering itself is 802.11's;
* TX completion status (`TxStatus`: acked, retry limit, lifetime, dropped)
  is the transport-neutral half of `ieee80211_tx_status`;
* frame-control and header-length helpers (`hdr_llc_len` in the WD body is
  computed from the 802.11 header the MAC builds).

None of these are 802.11 MAC logic; they are the vocabulary between a
transport and a MAC. Cohesion pass 5 lifted none of them: no second
driver shares any in code (the RX rate, bandwidth and GI/LTF fields are
rtw89's codes, `TxStatus` is the release report's, and no driver here
parses an 802.11 header), so `spec/ieee80211` waits for a MAC consumer.
What rtw88 and rtw89 did share, the ring index arithmetic, is now the
Realtek family crate (`drivers/wireless/realtek`).

## Known gaps

* **BE (RTL8922A) beyond transport bring-up**: only the normal firmware
  is downloaded, as Linux's probe-time `rtw89_mac_partial_init(.., false,
  false)` does. `rtw89_mac_init()`'s `include_bb` path (the BB MCU suit,
  `rtw8922a_bb_preinit()`'s BB/PHY registers, `bb_postinit`) is the
  802.11 MAC's. The BE register mailbox (`msg_reg` returns
  `Unsupported::Sequence`), the BE level-1 SER DMA steps
  (`rtw89_pci_lv1rst_stop/start_dma_be()`; SER's register actions are AX's)
  and `rtw89_pci_ops_mac_pre_deinit_be()` (probe teardown) are not done.
* **Deviations in the new sequences**, deliberate:
  `rtw89_mac_reset_pwr_state_be()`'s `switch` on `R_BE_IC_PWR_STATE` is
  three `IfReg` rows, each reading the register (Linux reads it once; an
  arm that powers the MAC off leaves "off", which no later arm matches);
  `hfc_h2c_cfg_be()` writes Linux's `u32_encode_bits(256, 6-bit field)`,
  i.e. 0, as Linux does; `wcpu_on()`'s debug prints of `R_BE_UDM1` and
  `R_BE_HISR0` are reads with no log.
* **rtw88** (RTL8822BE/CE, RTL8723DE, RTL8821CE): the index-register
  format is the same (host 11:0, hardware 27:16; both use
  `realtek::ring::BdIndex`), but the transport is not rows of this one: TX descriptors are
  in front of the frame rather than in WD pages, there is no release-report
  queue, firmware download goes through the reserved page and DDMA
  (`rtw_download_firmware()`), and H2C goes through the HMEBOX registers
  and an H2C queue with its own CSR. It needs its own crate.
* **Secure boot**: e-fuse is not read; security sections' signatures are
  skipped (Linux's path with `secure_boot` off). Key selection, the
  chip blacklist and RTL8852B's `len_override` are not done.
* **E-fuse** in general: the power sequences take an `Efuse` value from
  the caller (`Efuse::UNREAD` behaves as Linux with an invalid map); the
  RTL8851B CAV cut refinement through `rtw89_read_efuse_ver()` is not done.
* **PCIe**: `rtw89_pci_auto_refclk_cal()` (885xB) and the DMI-keyed
  `rtw89_pci_ber()` are not run; ASPM/CLKREQ/L1SS (`rtw89_pci_link_cfg()`),
  AX interrupt mitigation (BE's `rtw89_pci_configure_mit_be()` is done), the low-power index switch and RTL8852C's
  `ltr_set_v1` are not implemented.
* **H2C**: Linux's per-condition wait table (`rtw89_wait_for_cond`) is
  replaced by matching done-acks to the one outstanding `H2cTicket`;
  firmware features (`RTW89_CHK_FW_FEATURE`) are not tracked, so SER uses
  the feature-less paths (`SER_L1_BY_EVENT`, `SER_POST_RECOVER_DMAC` off).
* **SER**: the level-2 pre-handler's memory dumps (`ser_l2_reset_st_pre_hdl()`:
  PLE/backtrace devcoredump) and `err_imr_ctrl` are the caller's/MAC's;
  only the `rtw89_fw_st_dbg_dump()` registers are read.
* **Deviations from Linux**, deliberate: a device index beyond the ring is
  `Fault::BadIndex` (Linux turns it into a count); a download waits a
  bounded time for FWCMD room (Linux fails with `-ENOSPC`); a terminal
  download status (checksum, security, cut) ends the ready wait at once
  (Linux polls out 400 ms); an RX tag mismatch is reported as "not yet"
  and becomes `Fault::RxTag` after `Retries::rx_tag` looks instead of
  re-reading in a loop; receive-acks are consumed by `h2c_command`.
* No QEMU scenario: QEMU emulates no rtw89 device.
