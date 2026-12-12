# pure-mt76

A pure, verified, `no_std` host-side transport for MediaTek connac2 PCIe
WiFi chips: the hardware knowledge of Linux
`drivers/net/wireless/mediatek/mt76` below mac80211 (the WFDMA descriptor
rings and their register blocks, the chip address remap, power ownership,
the WiFi subsystem and WPDMA resets, the MCU command channel with its
descriptor, sequence numbers and response matching, ROM patch and RAM
firmware download, interrupts, firmware-assert detection and the recovery
ladder) as plain values with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`.

It is the layer an 802.11 MAC (mt7921's `main.c`/`mac.c`/`mcu.c` above
`mt76_mcu_send_msg()`) talks through: frames are opaque `Segment`s on the
data rings (the TXD/TXP the MAC builds is just the first segment), MCU
commands opaque payloads behind a `Cmd`. Brought up end to end for
MT7921, MT7922, MT7920 and MT7902; MT7915/MT7916 are rows (layout,
interrupt map, firmware names, response parser, recovery decisions)
without a bring-up.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the chip model under `wasmtime`
(`model/examples/mt76_wasm_demo.rs`). QEMU emulates no MediaTek WiFi: the
crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| BAR0 registers with Linux's names (`hw::regs!` map `MT76`): `MT_WFDMA0_{RST,BUSY_ENA,GLO_CFG,HOST_INT_STA,HOST_INT_ENA,RST_DTX_PTR,RST_DRX_PTR,GLO_CFG_EXT0,PRI_DLY_INT_CFG0}`, `MT_MCU_CMD`, `MT_MCU2HOST_SW_INT_ENA`, the 32 transmit and 8 receive ring blocks (`struct mt76_queue_regs`), the prefetch `EXT_CTRL` arrays, `MT_WFDMA_DUMMY_CR`, `MT_DMASHDL_SW_CONTROL`, `MT_CONN_ON_LPCTL`/`MISC`, `MT_PCIE_MAC_INT_ENABLE`/`PM`, `MT_HIF_REMAP_L1` and its window; bitfields `GloCfg`, `McuCmd` (with MT7915's WDT bits), `Lpctl`, `WfdmaRst`, `ConnOnMisc`, `WfsysRst`, `TopLpcr`; the chip-space addresses (`MT_HW_CHIPID`, `MT_WFSYS_SW_RST_B`, `MT_TOP_LPCR_HOST_BAND0`, ..) | `regs.rs` |
| `__mt7921_reg_addr()`: the 44-row fixed map (with Linux's inclusive bound), the L1 ranges and window, `l1_split` | `remap.rs` |
| `struct mt76_desc`: the `MT_DMA_CTL_*` bits, `mt76_dma_add_buf()` packing two buffers per descriptor (`SD_LEN0/1`, `LAST_SEC0/1`, `SDPx_H`), `mt76_dma_add_rx_buf()`, `mt76_dma_get_buf()`, `mt76_dma_should_drop_buf()` | `wire/desc.rs` |
| `MCU_CMD`/`MCU_EXT_CMD`/`MCU_UNI_CMD`/`MCU_CE_CMD`/`QUERY`/`WA` encodings (`Cmd`), the `msg_seq` rule (`next_seq`), `struct mt76_connac2_mcu_txd` and `_uni_txd` (`encode_txd`/`Txd`), `struct mt76_connac2_mcu_rxd` (`Rxd`), `mt7921_mcu_rx_event()`'s classification (`classify`), `mt7921_mcu_parse_response()` / `mt7915_mcu_parse_response()` (`answer`), the patch semaphore codes | `wire/mcu.rs` |
| `struct mt76_connac2_patch_hdr`/`_patch_sec` (big-endian) and `_fw_trailer`/`_fw_region` (little-endian) decoders with bounds checks Linux lacks; `mt76_connac2_get_data_mode()`, `mt76_connac_mcu_gen_dl_mode()`, the `FW_START_REQ` option/override rule, `__mt76_mcu_send_firmware()`'s chunking; builders for tests | `wire/fw.rs` |
| `mt7921_coredump_work()`'s concatenation into the caller's buffer (`Coredump`) | `wire/coredump.rs` |
| Chip rows (`Chip`): MT7921, MT7920, MT7922, MT7902 (`struct mt7921_dma_layout`, the prefetch branches, `struct mt792x_irq_map`), MT7915, MT7916 (`mt7915_dma_config()`, `mt7915_reg[]`/`mt7916_reg[]`); `Caps` (`hw::flags!`); `Chip::identify` (`MT_HW_BOUND` → MT7920, `MT_HW_CHIPID` → MT7902) | `chip.rs` |
| `mt7921_pci_device_table` + `mt7915_pci_device_table` → rows | `quirks.rs` |
| `TxRing` (data, caller segments, `push`/`kick`/`reclaim` = `mt76_dma_tx_queue_skb`'s ring half / `mt76_dma_kick_queue` / `mt76_dma_tx_cleanup`), `RxRing` (`post`/`kick`/`take` = `mt76_dma_add_rx_buf`/`mt76_dma_dequeue`), `McuRing` (staging slots, `mt76_dma_tx_queue_skb_raw`), `EventRing` (ring-owned event buffers, copy-out and re-offer); `mt76_dma_queue_reset()` + `mt76_dma_sync_idx()`, flush | `queue.rs` |
| `Controller<M, D>`: `power_on` (`mt792xe_mcu_fw_pmctrl`, `__mt792xe_mcu_drv_pmctrl` with `MT792x_DRV_OWN_RETRY_COUNT`, chip id/rev, `mt792x_wfsys_reset`, interrupt gates), `dma_init` (`mt792x_dma_disable(force)`, every ring, `TX_RING0_EXT_CTRL`, `mt792x_dma_enable`), `mcu_init` (`mt7921e_driver_own`, L0s, `mt792x_load_firmware`: `NIC_POWER_CTRL`, `FW_PWR_ON`, `load_patch`, `load_ram`, `FW_N9_RDY`), the MCU channel (`submit_mcu`/`poll_mcu` sync, `mcu`/`mcu_send` async with `max_retry` resends), `reset` (`mt7921e_mac_reset`), `recover` (`mt7921_mac_reset_work`'s 10 tries), `reinit_if_needed` (`mt792x_wpdma_reinit_cond`), `stop`; `IrqHandle::take_irq`/`rearm`, `on_irq` (`mt792x_irq_tasklet`, `mt7915_irq_tasklet`'s SER/WDT decode); `escalation` | `ctrl.rs` |
| `hw::errors!` vocabulary: waits (`FwOwn`, `DrvOwn`, `DriverOwn`, `WfsysInit`, `DmaIdle`, `McuPowerOn`, `N9Ready`, `FwState`, `Response(Cmd)`, `McuRing`), `Invalid`, `Unsupported`, `Fault` (MCU status, patch semaphore, ownership, firmware assert, watchdog, SER, ..) | `error.rs` |

### Linux files covered

* `dma.h`, `dma.c`: the descriptor, queue reset/sync, add (tx, rx), kick, tx cleanup, dequeue/get_buf, drop rule, rx fill/reset (no WED, RRO, NPU, page pool).
* `mcu.c`: `mt76_mcu_skb_send_and_get_msg()` (wait, sequence match, retry), `__mt76_mcu_send_firmware()`.
* `mt76_connac_mcu.c`/`.h`: `mt76_connac2_mcu_fill_message()`, patch semaphore, `init_download`, `start_patch`, `start_firmware`, `mt76_connac2_load_patch()`, `mt76_connac2_load_ram()`, `send_ram_firmware`, `gen_dl_mode`, `get_data_mode`, `mcu_restart`, `reg_rr`; the command/event id tables used.
* `mt76_connac.h`, `mt76_connac2_mac.h`: chip predicates as rows, `MT_TXD0/1` fields for commands, `enum rx_pkt_type`, `MT_RXD0` fields, coredump size.
* `mt792x_regs.h`, `mt792x_dma.c`, `mt792x_core.c` (`drv/fw_pmctrl`, `load_firmware`), `mt792x.h` (firmware names, `dma_need_reinit`), `mt792x_mac.c` (`mt792x_reset`).
* `mt7921/pci.c` (device table, `__mt7921_reg_addr`, `dma_init`, probe), `pci_mcu.c`, `pci_mac.c` (`mt7921e_mac_reset`), `mcu.c` (`parse_response`, `rx_event`, `run_firmware`), `mac.c` (`coredump_work`, `mac_reset_work`), `regs.h`, `mt7921.h`.
* `mt7915/mmio.c` (`mt7915_reg[]`, `mt7916_reg[]`, irq tasklet), `dma.c` (`mt7915_dma_config`), `mcu.c` (`send_message` routing, `parse_response`, `load_firmware`, timeouts), `mac.c` (`mt7915_reset`), `regs.h`, `pci.c`: as rows and decisions only.
* `util.c`/`mt76.h`: the poll ticks behind each `Bound`.

## Layout and ownership

```
Controller<M, D>          control context: regs, Config (chip row), State, Detected,
  └ MCU channel           WM ring + staging, FWDL ring + staging, event rings + buffers,
                          sequence counter, the pending command, a 2 KiB event buffer
TxRing<M, D>, RxRing<M,D> data context: band 0 data rings, each with its register handle
IrqHandle<M> (Clone)      irq context: mask, read + acknowledge status and MT_MCU_CMD
```

Every `DmaBuffer` comes back: `Controller::into_buffers()` → `McuBuffers`,
`TxRing/RxRing::into_buffer()`, `McuRing/EventRing::into_buffers()`; data
rings expose `state()` (`TxRing::from_parts` rebuilds one).

Decisions recorded here:

* **Event rings own their buffers.** MCU events are read by the driver
  (sequence, status), so each event ring offers its own buffers; an event
  is copied into the controller's 2 KiB buffer and the slot is offered
  again at once. Data receive buffers are the caller's and are never read
  by the driver.
* **Command rings own staging slots.** A command or a firmware chunk is
  copied into the slot of the descriptor it rides; the caller's bytes (a
  firmware file) are only borrowed during the call.
* **A full MCU ring waits** (`Timeouts::mcu_ring`, after reclaiming)
  instead of failing as Linux's `-ENOMEM` does.
* **MCU waits check presence.** Event rings are memory; a removed device
  stops answering rather than reading all ones. Every `Timeouts::presence`
  (10 ms) an MCU wait reads `GLO_CFG` so removal ends it as `Gone`
  (Linux learns this from AER).
* **Interrupt masking is collapsed.** Linux unmasks per NAPI context; here
  `take_irq` masks every source and `rearm` unmasks them all after the
  owner drained what `on_irq` named.
* **The L1 window is set once per wait**, not once per poll read as
  Linux's `mt7921_rr()` does; nothing else moves it while `&mut self` is
  held.
* **`SDPx_H` per descriptor.** Linux ORs every pair's high address bits
  into one `info` word that carries across descriptors; here each
  descriptor carries its own pair's (identical below 4 GiB, which is all
  an MT7921 is given).
* **Firmware files are parsed whole before the download starts**, with
  bounds checks; a malformed file fails before any `FW_SCATTER`, and the
  patch semaphore is still released.
* **MT7915-family bring-up is refused** (`Unsupported::BringUp`) by
  `Controller::new`; the rows serve escalation and identification.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::desc` | T3 | Kani: 1–4 segment frames pack and read back exactly with only the last descriptor ending the frame; rx descriptor round trip over all 16-byte values; proptests (packing, round trip, segment checks, drop rule) |
| `wire::mcu` | T3 | Kani: `next_seq` never 0 (all u32); descriptor encode/decode round trip (all commands, lengths ≤ 8 KiB); event header round trip and classifier totality; answers only match their sequence; proptests of the same and decoders over arbitrary bytes |
| `wire::fw` | T3 | Kani: the patch parser over any 168-byte file and the RAM parser over any 100-byte file stay in bounds and plan only in-file downloads; 4 KiB chunks tile any download up to 16 MiB; every mode word asks `NEED_RSP` and sets only `DL_MODE_*`; section/region records round-trip; proptests: patch/RAM build-parse round trips, decoders never panic, chunk tiling |
| `wire::coredump` | T1 | unit + proptest against a list model |
| `remap` | T3 | Kani: every fixed-map translation lands in BAR0 (all u32, 44 rows); L1 routes recompose; proptests against a window model. Finding: Linux's inclusive bound maps chip `0x7c010000` to BAR `0x100000`, one past BAR0; guarded (it takes the L1 window), with a regression test |
| `queue` | T3/T2 | Kani: `Reclaimed::covers` is arc membership; unit tests (push/kick/reclaim, Linux's room rule, corrupt and all-ones `dma_idx`, rx `DMA_DONE`, staging, geometry, `state`/`from_parts` round trip); index math is `hw::DescRing`'s (T3 there) |
| `chip`, `quirks` | T1 | unit tests: layouts against Linux's indices, no ring collisions, `identify`, the table |
| `ctrl` | T2 | scenarios against the model: bring-up byte-exact downloads and Linux's command order, preloaded patch, register read through the firmware, unsolicited events while waiting, sync submit/poll, stale answer skipped, data echo (multi-segment, multi-buffer), interrupts mask/ack/rearm, stop and restart, MT7902 layout, MT7920 detection; faults: ownership stuck (11 `LPCTL` writes), subsystem reset stuck, DMA busy, silent firmware, resend keeps its sequence, semaphore busy, failed patch releases the semaphore, firmware never ready, truncated patch, firmware assert collected then recovered, recovery ladder, lost WFDMA configuration, removal mid-command, wrong data rings; Kani: the escalation table |
| Audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `sync` clean over bring-up, a command, a data round trip and stop; surprise removal at each of the 274 register accesses ends `Gone` (or `Ok` having lost no read), never a hang |
| Property | T1 | `tests/prop.rs`: random frame batches (1–5 segments, 1–699 bytes each) echo byte for byte in order with the ring fully reclaimed; random register reads answered in sequence |

Counts: 49 unit tests, 31 scenario/property/audit tests, 2 model tests;
15 Kani harnesses (`scripts/kani.sh -p mt76`). Miri: not run (no
`unsafe`, no raw memory). wasm: `cargo build -p pure-mt76 --target
wasm32-unknown-unknown`; the demo runs under `wasmtime`.

## Control-future sizes

`tests/send.rs` (over `ZeroMmio`, `HostDma`, `NopHal`; all `Send`):

| Future | Bytes |
|--------|------:|
| `power_on` | 840 |
| `dma_init` | 376 |
| `mcu_init` | 1784 |
| `start` | 1872 |
| `mcu` | 768 |
| `load_patch` | 1288 |
| `load_ram` | 1200 |
| `reset` | 1840 |
| `recover` | 1976 |
| `reinit_if_needed` | 880 |
| `stop` | 968 |

`Controller` itself is 3096 bytes (the 2 KiB event buffer).

## Benchmarks

`benches/datapath.rs` (`ArrayMmio` + `HostDma` + `NopHal`, x86_64, one
short run): two-segment push + kick + reclaim 7.7 ns; empty receive poll
4.5 ns; receive descriptor decode 5.8 ns; transmit descriptor encode
4.6 ns; MCU descriptor encode 2.5 ns; event classify 3.1 ns.

## Integrating

See the crate docs ("Wiring it into a kernel"). The caller provides BAR0
as `Mmio`, buffers sized by `Config::geometry.sizes()` (Linux's ring
sizes need about 1.6 MiB for the MCU channel, most of it the 512 × 2 KiB
post-download event ring; tests use 16-entry rings), the firmware files'
bytes (`chip.patch`, `chip.ram_wm` are Linux's file names), and posts its
receive buffers after `start`/`reset`. Interrupts: `take_irq` in the
handler, `on_irq` to learn what to drain, `rearm` after.

## Known gaps

* MT7915/MT7916 bring-up: two WFDMAs, `hif2`, WA firmware download and
  the `MT_TOP_MISC` state machine, the L1/L2 remap of `mt7915/mmio.c`,
  the SER handshake (`mt7915_mac_reset_work`). Rows and decisions only.
* MT7925/MT7927/MT7928 (connac3): unified-command framing
  (`mt7925_mcu_fill_message`), their DMA layouts and CB patch.
* SDIO and USB transports; WED, RRO, NPU queues; the page pool; runtime
  power save (`pm` work) beyond `reinit_if_needed`.
* Receive frames split over several buffers on an event ring are dropped
  (MCU events fit one 2 KiB buffer).
* The MAC layer: TXD/TXP construction, rx descriptor (RXD) parsing, the
  commands after `FW_N9_RDY` (`GET_NIC_CAPAB`, CLC, thermal, firmware
  log), tx-free and tx-status events.
* T4 (trace equivalence with Linux) not attempted.

## Toward shared wireless crates

What a cohesion pass could lift into `spec/ieee80211` (or a wireless
family crate) once the four wireless lanes have landed:

* Nothing 802.11 is parsed here: frames are opaque. A shared crate would
  give the MAC layer above this transport frame control and header
  codecs, a radiotap-like receive status, and rate/bandwidth enums (what
  mt76's RXD groups and TXD fields encode).
* Firmware-download plumbing common to the lanes: "parse whole, then
  chunk through a staging ring" (`wire::fw::chunk`, the staging
  `McuRing`) and a core-dump accumulator into a caller buffer
  (`wire::coredump`) look the same in iwlwifi, ath11k and rtw89.
* A host-command channel shape (sequence numbers, a pending command,
  stray/unsolicited classification, `Response(cmd)` wait labels) is a
  candidate for an `hw`-level helper if two lanes converge on it.
