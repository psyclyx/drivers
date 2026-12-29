# halos-mt76

A pure, verified, `no_std` host-side transport for MediaTek mt76 PCIe
WiFi chips (connac2 clients, the connac3 MT7925/MT7927/MT7928, the
connac2 AP chips MT7915/MT7916): the hardware knowledge of Linux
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
MT7921, MT7922, MT7920, MT7902, MT7925 (connac3 framing and remap),
MT7927 (the combo chip's semaphore-guarded subsystem reset, its own
receive layout and WFDMA setup), MT7928 (its own fixed map, light DMA
scheduler and four-file firmware: CBMCU patch, ROM patch, PHY RAM, WM
RAM), MT7915 (two WFDMA engines, WM + WA firmware, optional second PCIe
function) and MT7916 (one engine, WM + WA), with the MT7915 family's
DBDC band 1 (its transmit ring, receive ring and WA transmit-free ring,
on the second function's engine copies when it has one), SER handshake
and full restart.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the chip model under `wasmtime`
(`model/examples/mt76_wasm_demo.rs`). QEMU emulates no MediaTek WiFi: the
crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| BAR0 registers with Linux's names (`hw::regs!` map `MT76`): `MT_WFDMA0_{RST,BUSY_ENA,GLO_CFG,HOST_INT_STA,HOST_INT_ENA,RST_DTX_PTR,RST_DRX_PTR,GLO_CFG_EXT0,PRI_DLY_INT_CFG0}`, `MT_MCU_CMD`, `MT_MCU2HOST_SW_INT_ENA`, the 32 transmit and 8 receive ring blocks (`struct mt76_queue_regs`), the prefetch `EXT_CTRL` arrays, `MT_WFDMA_DUMMY_CR`, `MT_DMASHDL_SW_CONTROL`, `MT_CONN_ON_LPCTL`/`MISC`, `MT_PCIE_MAC_INT_ENABLE`/`PM`, `MT_HIF_REMAP_L1` and its window; bitfields `GloCfg`, `McuCmd` (with MT7915's WDT bits), `Lpctl`, `WfdmaRst`, `ConnOnMisc`, `WfsysRst`, `TopLpcr`; the chip-space addresses (`MT_HW_CHIPID`, `MT_WFSYS_SW_RST_B`, `MT_TOP_LPCR_HOST_BAND0`, ..); MT7925's rows (`MT_HIF_REMAP_L1`/`_L2`, its 2 MiB BAR's L1 window, `MT_WFDMA0_INT_RX_PRI`/`TX_PRI`); MT7927's and MT7928's (`MT_WFDMA_PREFETCH_CTRL`/`CFG0..3`, `MT_WFDMA0_GLO_CFG_EXT1`, `MT_WFDMA0_WPDMA_PAUSE_RXQ_TH*`, the `MT7927_CBINFRA_*`, `MT7927_ROMCODE_INDEX`, `MT7927_PCIE2AP_REMAP_WF_0_54`, `MT_DMASHDL_LITE`, MT7928's PCIe MAC; `regs::mt7927`, `regs::mt7928` values); the MT7915 family's second map `ap::MT7915` (WFDMA1, the PCIe1 copies, `MT_INT_*`/`MT_INT1_*` CSRs, `MT_PCIE_RECOG_ID`, `MT_MCU_INT_EVENT`, `MT_WFDMA0_MCU_HOST_INT_ENA`, both families' remap selectors and windows), `TopPwr`, `McuIntEvent`, `fw_state`, and its chip addresses (`ap_chip`, `connac3_chip`) | `regs.rs` |
| Chip address → BAR for every family as one pure `route()` to a [`Route`] (a BAR offset, or "program this selector, access that offset"): `__mt7921_reg_addr()` (44-row fixed map, inclusive bound, L1), `__mt7915_reg_addr()`/`__mt7915_reg_remap_addr()` (`mt7915_reg_map[]`, `mt7916_reg_map[]`, exclusive bound, L1 ranges with the `CONN_INFRA` alias, `mt7915_reg_map_l1()`, both `mt7915_reg_map_l2()` variants), `__mt7925_reg_addr()` (2 MiB BAR, L1 selector in bits 31:16, L2 through the L1 window), MT7928's `mt7928_fixed_map` (79 rows, MT7925's windows); `window_target()` is the chip's side of the same (the model's decoder) | `remap.rs` |
| `struct mt76_desc`: the `MT_DMA_CTL_*` bits, `mt76_dma_add_buf()` packing two buffers per descriptor (`SD_LEN0/1`, `LAST_SEC0/1`, `SDPx_H`), `mt76_dma_add_rx_buf()`, `mt76_dma_get_buf()`, `mt76_dma_should_drop_buf()` | `wire/desc.rs` |
| Connac3 framing (`mt7925_mcu_fill_message()`: no `LONG_FORMAT`, `MCU_CMD_UNI_QUERY_ACK`, no ACK for `HIF_CTRL`/`CHIP_CONFIG`; `struct mt7925_mcu_rxd`, 44 bytes) as `Framing`; per-family classification (`mt7915_mcu_rx_event()`'s extended-id rule and `WA_TX_STAT` exception, `mt7925_mcu_rx_event()`'s `UNSOLICITED` option and `MCU_UNI_EVENT_COREDUMP`) and parsing (`mt7925_mcu_parse_response()`) | `wire/mcu.rs` |
| `MCU_CMD`/`MCU_EXT_CMD`/`MCU_UNI_CMD`/`MCU_CE_CMD`/`QUERY`/`WA` encodings (`Cmd`), the `msg_seq` rule (`next_seq`), `struct mt76_connac2_mcu_txd` and `_uni_txd` (`encode_txd`/`Txd`), `struct mt76_connac2_mcu_rxd` (`Rxd`), `mt7921_mcu_rx_event()`'s classification (`classify`), `mt7921_mcu_parse_response()` / `mt7915_mcu_parse_response()` (`answer`), the patch semaphore codes | `wire/mcu.rs` |
| `struct mt76_connac2_patch_hdr`/`_patch_sec` (big-endian) and `_fw_trailer`/`_fw_region` (little-endian) decoders with bounds checks Linux lacks; `mt76_connac2_get_data_mode()`, `mt76_connac_mcu_gen_dl_mode()`, the `FW_START_REQ` option/override rule, `__mt76_mcu_send_firmware()`'s chunking; builders for tests | `wire/fw.rs` |
| `mt7921_coredump_work()`'s concatenation into the caller's buffer (`Coredump`) | `wire/coredump.rs` |
| `struct mt76_connac3_multi_header_v2_raw_format`/`_sec_raw_format` (MT7928's CBMCU patch) with bounds checks Linux lacks: the signature image and the sections `mt76_connac3_load_cb_patch()` downloads; a builder for tests | `wire/cbpatch.rs` |
| Chip rows (`Chip`): MT7921, MT7920, MT7922, MT7902 (`struct mt7921_dma_layout`, the prefetch branches, `struct mt792x_irq_map`), MT7925 (`mt7925_dma_layout`, `mt7925_dma_prefetch_setup()`, `mt7925_irq_map`), MT7927 (`mt7927_dma_layout` + `MT7927_RXQ_DATA2`, `mt7927_dma_prefetch_setup()`, `mt7927_irq_map`), MT7928 (`mt7928_dma_layout`, `mt7928_dma_prefetch_setup()`, `mt7928_irq_map`, `mt7928_pcie_reg`, the CBMCU patch and PHY RAM names), MT7915, MT7916 (`mt7915_dma_config()` incl. MT7916's `MT_RXQ_MAIN_WA` and both chips' band 1 rings as a `Band1Layout`, `MT_INT_BAND1_RX_DONE`, `__mt7915_dma_prefetch()`, `mt7915_dma_start()`'s mask, `mt7915_reg[]`/`mt7916_reg[]` as an `Ap` row: second engine, `INT1`, `MT_MCU_INT_EVENT`, `MT_SWDEF_MODE`, `MT_PCIE1_MAC_INT_ENABLE`); the subsystem reset kind (`Wfsys`, incl. MT7927's); `mt792x_dma_enable()`'s per-chip setup (`WfdmaSetup`); `Caps` (`hw::flags!`: WA, SER, `RST_DRX_PTR`, `HW_BOUND`, `EMI_SLPPROT`, `DISABLE_RST_PTR`, `MCU_INIT_OWN_CYCLE`, `NO_REINIT`, `NO_ASPM`, `DMASHDL_LITE`); `Chip::identify` | `chip.rs` |
| `mt7921_pci_device_table`, `mt7915_pci_device_table`, `mt7925_pci_device_table` (MT7925, MT7927, MT7928 ids) → rows; `mt7915_hif_device_table` (`is_hif2`) | `quirks.rs` |
| `TxRing` (data, caller segments, `push`/`kick`/`reclaim` = `mt76_dma_tx_queue_skb`'s ring half / `mt76_dma_kick_queue` / `mt76_dma_tx_cleanup`), `RxRing` (`post`/`kick`/`take` = `mt76_dma_add_rx_buf`/`mt76_dma_dequeue`), `McuRing` (staging slots, `mt76_dma_tx_queue_skb_raw`), `EventRing` (ring-owned event buffers, copy-out and re-offer); `Band1` (band 1's `TxRing` + `RxRing`); `mt76_dma_queue_reset()` + `mt76_dma_sync_idx()`, flush | `queue.rs` |
| `Controller<M, D>`: `power_on` (`mt792xe_mcu_fw_pmctrl`, `__mt792xe_mcu_drv_pmctrl` with `MT792x_DRV_OWN_RETRY_COUNT`, chip id/rev, `mt792x_wfsys_reset`, interrupt gates), `dma_init` (`mt792x_dma_disable(force)`, every ring, `TX_RING0_EXT_CTRL`, `mt792x_dma_enable`), `mcu_init` (`mt7921e_driver_own`, L0s, `mt792x_load_firmware`: `NIC_POWER_CTRL`, `FW_PWR_ON`, `load_patch`, `load_ram`, `FW_N9_RDY`), the MCU channel (`submit_mcu`/`poll_mcu` sync, `mcu`/`mcu_send` async with `max_retry` resends), `reset` (`mt7921e_mac_reset`), `recover` (`mt7921_mac_reset_work`'s 10 tries), `reinit_if_needed` (`mt792x_wpdma_reinit_cond`), `stop`; `IrqHandle::take_irq`/`rearm`, `on_irq` (`mt792x_irq_tasklet`, `mt7915_irq_tasklet`'s SER/WDT decode); `escalation` | `ctrl.rs` |
| The MT7915 family (`Controller` methods in `ctrl/ap.rs`): `pair_hif2` (`MT_PCIE_RECOG_ID`), `power_on` (`MT_HW_REV`, `mt7915_wfsys_reset()`: the keyed `MT_TOP_PWR_CTRL` sequence and the ROM's `MT_MCU_DUMMY_DEFAULT` handshake on MT7915, `MT_WF_SUBSYS_RST` on MT7916; `MT_PCIE_MAC_INT_ENABLE`/`PCIE1`; `mt7915_band_config()`; interrupt reset), `dma_init` (`mt7915_dma_disable()`/`_enable()`/`_start()` over WFDMA0, WFDMA1 and their PCIe1 copies, `MT_WFDMA_HOST_CONFIG`, prefetch, busy enables, `HIF_MISC` idle), `mcu_init` (`MT_SWDEF_MODE`, `mt7915_driver_own()` per band, `mt7915_load_firmware()`: semaphore release, restart, `FW_STATE_FW_DOWNLOAD`, patch, WM, WA, `FW_STATE_RDY`), commands to WA once running (`mt7915_mcu_send_message()`), `ser` (`mt7915_mac_reset_work()`'s partial reset), `reset`/`recover` (`mt7915_mac_restart()`, watchdogs off around `mt7915_mac_full_reset()`), `stop` (`mt7915_mcu_exit()`, `mt7915_dma_cleanup()`); `IrqHandle` takes `MT_INT1_SOURCE_CSR` with a second function | `ctrl/ap.rs` |
| MT7915-family DBDC band 1 (`Controller::band1_layout`, the `band1` argument of `dma_init`/`start`/`reset`/`recover`/`ser`/`stop`): `mt7915_dma_init()`'s `phy2` transmit queue (`MT_TXQ_BAND1`) and `dbdc_support` receive queues (`MT_RXQ_BAND1`, `MT_RXQ_BAND1_WA`, `+ hif1_ofs` with a second function) programmed with the rest; `mt7915_dma_start()`'s `MT_INT_BAND1_RX_DONE` unmasked (both functions' masks), flushed and re-programmed by `mt7915_dma_reset()` (restart and SER) and `mt7915_dma_cleanup()`; `on_irq`'s `rx_band1` (`napi[MT_RXQ_BAND1]`); band 1's transmit-free events through `poll_mcu` | `ctrl/mod.rs`, `ctrl/ap.rs` |
| MT7927: `mt7927_wfsys_reset()` (`mt7927_sema_status_read()` around the CBInfra reset, `MT7927_CBINFRA_MCU_OWN_SET`, the ROM's idle value), `mt792x_dma_disable()`'s pointer resets, `mt7927_dma_prefetch_setup()`, `mt7927_wfdma_setup()`, `mt76_pci_disable_aspm()` (the function's Link Control) in `init_pci`, the chip id forced to `0x7927`. MT7928: `mt7928_dma_shdl_lite_init()`, `mt792x_dma_enable()`'s MT7928 branch and `mt7928_wfdma_setup()`, `skip_wpdma_reinit`, the PCIe MAC behind its fixed map, `mt792x_load_firmware()`'s CBMCU patch (`mt76_connac3_load_cb_patch()`, `load_cb_patch`) and PHY RAM (`mt76_connac3_load_phy_ram()`, `load_phy_ram`), `mt7925_mcu_parse_response()`'s MT7928 rule (`Parse::Mt7928`) | `ctrl/mod.rs`, `chip.rs`, `wire/mcu.rs` |
| MT7925: `MT_HW_EMI_CTL_SLPPROT_EN`, the connac3 subsystem reset address, `mt7925_wfdma_setup()`, firmware/driver ownership in `mcu_init`/`reset` (`mt7925e_mcu_init()`, `mt7925e_mac_reset()`), the remap selector restored after each windowed access (`mt7925_reg_remap_restore()`) | `ctrl/mod.rs` |
| `hw::errors!` vocabulary: waits (`FwOwn`, `DrvOwn`, `DriverOwn`, `WfsysInit`, `DmaIdle`, `McuPowerOn`, `N9Ready`, `FwState`, `Response(Cmd)`, `McuRing`), `Invalid`, `Unsupported`, `Fault` (MCU status, patch semaphore, ownership, firmware assert, watchdog, SER, ..) | `error.rs` |

### Linux files covered

* `dma.h`, `dma.c`: the descriptor, queue reset/sync, add (tx, rx), kick, tx cleanup, dequeue/get_buf, drop rule, rx fill/reset (no WED, RRO, NPU, page pool).
* `mcu.c`: `mt76_mcu_skb_send_and_get_msg()` (wait, sequence match, retry), `__mt76_mcu_send_firmware()`.
* `mt76_connac_mcu.c`/`.h`: `mt76_connac2_mcu_fill_message()`, patch semaphore, `init_download`, `start_patch`, `start_firmware`, `mt76_connac2_load_patch()`, `mt76_connac2_load_ram()`, `send_ram_firmware`, `gen_dl_mode`, `get_data_mode`, `mcu_restart`, `reg_rr`; the command/event id tables used.
* `mt76_connac.h`, `mt76_connac2_mac.h`: chip predicates as rows, `MT_TXD0/1` fields for commands, `enum rx_pkt_type`, `MT_RXD0` fields, coredump size.
* `mt792x_regs.h`, `mt792x_dma.c`, `mt792x_core.c` (`drv/fw_pmctrl`, `load_firmware`), `mt792x.h` (firmware names, `dma_need_reinit`), `mt792x_mac.c` (`mt792x_reset`).
* `mt7921/pci.c` (device table, `__mt7921_reg_addr`, `dma_init`, probe), `pci_mcu.c`, `pci_mac.c` (`mt7921e_mac_reset`), `mcu.c` (`parse_response`, `rx_event`, `run_firmware`), `mac.c` (`coredump_work`, `mac_reset_work`), `regs.h`, `mt7921.h`.
* `mt7915/mmio.c` (`mt7915_reg[]`, `mt7916_reg[]`, `mt7915_reg_map[]`, `mt7916_reg_map[]`, `__mt7915_reg_addr()`, `__mt7915_reg_remap_addr()`, `_map_l1()`, `_map_l2()`, `mt7915_mmio_init()`, irq handler and tasklet, `mt7915_dual_hif_set_irq_mask()`), `dma.c` (`mt7915_dma_config()`, `__mt7915_dma_prefetch()`, `mt7915_dma_disable()`, `_start()`, `_enable()`, `_init()`, `_reset()`, `_cleanup()`), `mcu.c` (`send_message` routing, `parse_response`, `mt7915_mcu_rx_event()`, `mt7915_driver_own()`, `mt7915_firmware_state()`, `mt7915_load_firmware()`, `mt7915_mcu_init_firmware()` up to `MCU_RUNNING`, `mt7915_mcu_exit()`, `mt7915_mcu_set_ser()`'s id), `init.c` (`mt7915_wfsys_reset()`, `mt7915_band_config()`, `mt7915_init_hardware()`'s hardware half, `mt7915_stop_hardware()`), `mac.c` (`mt7915_wait_reset_state()`, `mt7915_mac_restart()`, `mt7915_mac_full_reset()`, `mt7915_mac_reset_work()`, `mt7915_reset()`), `pci.c` (both device tables, `mt7915_pci_init_hif2()`, `mt7915_pci_get_hif2()`, probe), `regs.h`, `mt7915.h`.
* `mt7925/pci.c` (device table, `__mt7925_reg_addr()` with `default_fixed_map` and `mt7928_fixed_map`, `mt7925_reg_map_l1()`/`_l2()`, `mt7925_reg_remap_restore()`, `mt7925_dma_layout`, `mt7927_dma_layout`, `mt7928_dma_layout`, `mt7927_dma_init()`, `mt7928_dma_shdl_lite_init()`, `mt7925_dma_init()`, the three irq maps, `mt7928_pcie_reg`, probe incl. the forced chip ids), `pci_mcu.c` (`mt7925_mcu_send_message()`, `mt7925e_mcu_init()`), `pci_mac.c` (`mt7925e_mac_reset()`), `mcu.c` (`mt7925_mcu_fill_message()`, `mt7925_mcu_parse_response()`, `mt7925_mcu_rx_event()`), `mac.c` (`mt7925_queue_rx_skb()`'s dispatch), `regs.h`, `mt7925.h`, `mcu.h` (`struct mt7925_mcu_rxd`, `struct mt7925_mcu_uni_event`); `mt76_connac3_mac.h` (`MT_RXD0_*`); `mt792x_dma.c`'s MT7925/MT7927/MT7928 prefetch and WFDMA setup, `mt792x_dma_enable()`'s MT7928 branch, `mt792x_dma_disable()`'s MT7927 pointer resets, `mt7927_sema_status_read()`, `mt7927_wfsys_reset()`, `mt792x_wpdma_reinit_cond()`'s `skip_wpdma_reinit`; `mt792x_core.c`'s `mt792x_load_firmware()` (CBMCU patch, PHY RAM); `mt792x.h`'s MT7927/MT7928 file names; `mt76_connac_mcu.c` (`mt76_connac_cb_mcu_patch_sem_ctrl()`, `_start_patch()`, `_init_download()`, `mt76_connac3_load_cb_patch()`, `mt76_connac_mcu_send_phy_ram_firmware()`, `mt76_connac3_load_phy_ram()`, `mt76_connac_mcu_init_download()`'s MT7927/MT7928 addresses); `mt76_connac.h` (`is_connac3()`, `is_mt7927()`, `is_mt7928()`); `pci.c` (`mt76_pci_disable_aspm()`, the function's half).
* `mt7915/dma.c` band 1: `mt7915_dma_config()`'s `MT_RXQ_BAND1`/`MT_RXQ_BAND1_WA`/`TXQ_CONFIG(1, ..)` rows, `mt7915_init_tx_queues(phy2, ..)`, `mt7915_dma_init()`'s `dbdc_support` queues with `hif1_ofs`, `mt7915_dma_start()`'s `MT_INT_BAND1_RX_DONE`; `mt7915/mmio.c`'s tasklet (`MT_RXQ_BAND1`); `mt7915/regs.h` (`MT_INT_RX_DONE_BAND1*`, `MT_INT_RX_DONE_WA_EXT*`, `MT_INT_TX_DONE_BAND1`); `mt7915/init.c` (`mt7915_alloc_ext_phy()`'s condition).
* `util.c`/`mt76.h`: the poll ticks behind each `Bound`.

## Layout and ownership

```
Controller<M, D>          control context: regs, Config (chip row), State, Detected
                          (chip, rev, firmware versions, DBDC, paired second function),
  └ MCU channel           WM ring + staging, FWDL ring + staging, (WA ring + staging),
                          up to four event rings + buffers (band 1's WA ring), MCU_RUNNING,
                          sequence counter, the pending command, a 2 KiB event buffer
TxRing<M, D>, RxRing<M,D> data context: band 0 data rings, each with its register handle
Band1<M, D>               band 1's data context (MT7915 family, DBDC): its TxRing + RxRing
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
* **One controller, three families.** The MT7915 family's sequences are
  methods of the same `Controller` (in `ctrl/ap.rs`), chosen by the row's
  `Family`; MT7925's differences are row fields and `Caps`. Code never
  asks which chip it is.
* **The second PCIe function is a BAR, not a device.** Linux probes it as
  a `struct mt7915_hif` and pairs it through `MT_PCIE_RECOG_ID`; here the
  caller hands its BAR0 to `pair_hif2` (the handshake is one write and
  one read), and every engine-wide step then also programs the PCIe1
  copies through the first function's BAR, as Linux does (`hif1_ofs`).
* **SER polls `MT_MCU_CMD` with the host interrupts masked.** Linux's
  `mt7915_wait_reset_state()` sleeps until the interrupt tasklet stores
  `MT_MCU_CMD`; `ser` reads and acknowledges it itself (every
  `Timeouts::ser_step` poll), so the IRQ context must not race it (it
  will not fire: the mask is zero). A step that times out is reported
  through `hw::ignore` and the handshake goes on, as Linux's `WARN` does.
* **MT7915 reads no status from download requests.**
  `mt7915_mcu_parse_response()` returns 0 for everything but the
  semaphore and thermal commands; a refused download is invisible to the
  driver (the model logs it). Kept as Linux has it.
* **MT7925's remap selector is restored right after each windowed
  access** (Linux restores it before the next one). Linux's
  `mt7925_reg_map_l2()` saves `MT_HIF_REMAP_L1` into `backup_l2` and
  `mt7925_reg_remap_restore()` writes that into `MT_HIF_REMAP_L2`, and it
  skips a zero backup; here the L1 selector gets its own old value back,
  always (the evident intent).
* **Band 1 is an argument, not a mode.** Every call that programs the
  rings (`dma_init`, `start`, `reset`, `recover`, `ser`, `stop`) takes
  `band1: Option<&mut Band1>`; given (on a DBDC chip, built at
  `band1_layout()`), band 1 comes up with the rest exactly where
  `mt7915_dma_init()` puts it and `MT_INT_BAND1_RX_DONE` is unmasked on
  both functions; `None` leaves it down (a MAC with one band). Once up,
  a call that re-programs the rings without it is refused (`NoQueue`):
  the hardware would lose band 1's rings while the interrupt handle still
  unmasked them. `stop` and `power_on` take it down. Linux always brings
  band 1 up when `dbdc_support`; here that is the caller's choice.
* **Band 1's WA ring belongs to the MCU channel.** `MT_RXQ_BAND1_WA`
  carries the WA's transmit-free events, like `MT_RXQ_MCU_WA` does for
  band 0 on MT7915, so its buffers are `McuBuffers::band1_wa_events` and
  its events come out of `poll_mcu` as `Inbound::Packet`. With a second
  function it moves to the PCIe1 copy (`EventRing::retarget`).
* **The interrupt handle is taken after `dma_init`.** Its mask includes
  band 1's bits only when band 1 is up.
* **MT7927/MT7928 are rows, not modes.** Their differences from MT7925
  are row fields (`Wfsys::Mt7927`, `WfdmaSetup`, the layouts, prefetch
  tables, remap, `cb_patch`/`phy_ram`, `Parse::Mt7928`) and `Caps`
  (`DISABLE_RST_PTR`, `NO_REINIT`, `NO_ASPM`, `DMASHDL_LITE`); the PCI id
  picks the row and `power_on` forces the chip id in `Detected::rev`
  as `mt7925_pci_probe()` does (an MT7927 reads its die's `0x6639`).
* **MT7928's 34-bit DMA mask.** Linux sets `DMA_BIT_MASK(34)`; data and
  staging buffers here may sit anywhere the descriptor's 36 bits reach,
  but descriptor rings stay below 4 GiB (`desc_base` is one 32-bit
  register; this crate never relied on an extension register).
* **ASPM:** `init_pci` clears the MT7927 function's own
  `PCI_EXP_LNKCTL_ASPMC`; `mt76_pci_disable_aspm()` also clears the
  upstream port's, which is the bus layer's (a function driver cannot
  reach its parent's configuration space).
* **MT7928's firmware does not report a refused `FW_START_REQ`.**
  `mt7925_mcu_parse_response()` reads no status for it; a WM image
  refused for want of the PHY RAM shows as `N9Ready` timing out, as on
  Linux (the model logs the refusal).
* **Two findings while porting:** a surprise removal during
  `mt7927_wfsys_reset()`'s final semaphore read (whose value Linux
  discards) ended `stop` `Ok` having read all ones; the read now reports
  `Gone` after restoring the window (the MT7927 sweep is its
  regression). `mt7921_dma_init()`'s `MT_WFDMA0_TX_RING0_EXT_CTRL = 0x4`
  had been applied to MT7925 too, which `mt7925_dma_init()` does not do;
  now MT7921-family only.
* **A finding while porting:** `ap_dma_start()` first told WFDMA1
  from WFDMA0 by `base & !hif1_ofs`, which never matches (clippy's
  constant-comparison lint caught it before a test did); WFDMA1 now gets
  `OMIT_RX_INFO`, WFDMA0 `OMIT_RX_INFO_PFET2`, with a test.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::desc` | T3 | Kani: 1–4 segment frames pack and read back exactly with only the last descriptor ending the frame; rx descriptor round trip over all 16-byte values; proptests (packing, round trip, segment checks, drop rule) |
| `wire::mcu` | T3 | Kani: `next_seq` never 0 (all u32); descriptor encode/decode round trip (all commands, lengths ≤ 8 KiB); event header round trip and classifier totality; answers only match their sequence (MT7921; MT7915 with its `WA_TX_STAT` exception; MT7925; MT7928 but for the CBMCU semaphore and finish); connac3: descriptor round trip without `LONG_FORMAT` and with Linux's ACK rule, 44-byte header round trip and classification by the `UNSOLICITED` option; proptests of the same and decoders over arbitrary bytes |
| `wire::fw` | T3 | Kani: the patch parser over any 168-byte file and the RAM parser over any 100-byte file stay in bounds and plan only in-file downloads; 4 KiB chunks tile any download up to 16 MiB; every mode word asks `NEED_RSP` and sets only `DL_MODE_*`; section/region records round-trip; proptests: patch/RAM build-parse round trips, decoders never panic, chunk tiling |
| `wire::coredump` | T1 | unit + proptest against a list model |
| `wire::cbpatch` | T3 | Kani: any 232-byte file parses only into a two-section patch whose signature image and section lie inside it; unit tests of Linux's checks and ours; proptests: build-parse round trip, never reads outside arbitrary bytes |
| `remap` | T3 | Kani: every fixed-map translation lands in BAR0 (all u32, 44 rows); for MT7921, MT7915, MT7916, MT7925 and MT7928, every route of every u32 lands in the BAR, programs only its selector's field, and decodes back through the chip's `window_target` (MT7915's `CONN_INFRA` alias included); MT7925's and MT7928's fixed maps stay in their 2 MiB BAR; proptests against a window model for all five. Finding: Linux's inclusive bound maps chip `0x7c010000` to BAR `0x100000`, one past BAR0; guarded (it takes the L1 window), with a regression test |
| `queue` | T3/T2 | Kani: `Reclaimed::covers` is arc membership; unit tests (push/kick/reclaim, Linux's room rule, corrupt and all-ones `dma_idx`, rx `DMA_DONE`, staging, geometry, `state`/`from_parts` round trip); index math is `hw::DescRing`'s (T3 there) |
| `chip`, `quirks` | T1 | unit tests: layouts against Linux's indices (MT7915/MT7916 incl. band 1 with and without a second function, MT7925, MT7927, MT7928), interrupt masks against `mt7915_dma_start()`, no ring collisions, every prefetch row an `EXT_CTRL` of an engine the chip has, `identify`, the tables |
| `ctrl` | T2 | scenarios against the model: bring-up byte-exact downloads and Linux's command order, preloaded patch, register read through the firmware, unsolicited events while waiting, sync submit/poll, stale answer skipped, data echo (multi-segment, multi-buffer), interrupts mask/ack/rearm, stop and restart, MT7902 layout, MT7920 detection; faults: ownership stuck (11 `LPCTL` writes), subsystem reset stuck, DMA busy, silent firmware, resend keeps its sequence, semaphore busy, failed patch releases the semaphore, firmware never ready, truncated patch, firmware assert collected then recovered, recovery ladder, lost WFDMA configuration, removal mid-command, wrong data rings; Kani: the escalation table |
| `ctrl` (MT7915 family) | T2 | `tests/ap.rs` against the model: MT7915 boots on two engines and MT7916 on one with byte-exact patch, WM and WA downloads (WA's with `DL_MODE_WORKING_PDA_CR4`), Linux's command order, both engines' `mt7915_dma_start()` bits, the interrupt mask; commands go to WA once running and WA answers come on the WA event ring; the second function pairs, its engine copies and band 1 are brought up and the handle takes `INT1`; the SER handshake in order (`DMA_STOPPED`, `DMA_INIT`, `RESET_DONE`) with no download, then data and commands; a stuck SER step carried on from; a watchdog's full restart with the watchdogs gated; stop hands the bands back and starts again; refused: commands before band ownership, a WM image once WM runs, a ROM that never restarts (`FwState`); band ownership stuck |
| `ctrl` (MT7925) | T2 | `tests/mt7925.rs`: connac3 bring-up with byte-exact downloads, ring 15/16 commands, MT7925 prefetch, `RST_DRX_PTR`, `mt7925_wfdma_setup()`, the selector put back; unified commands with 44-byte events and unsolicited news; a core dump then the reset; stop and start with data; rows that get it wrong are refused by the model (connac2 descriptors, a selector left open, no sleep protection) |
| `ctrl` (DBDC band 1) | T2 | `tests/dbdc.rs`: MT7915 (one function and with its second: receive rings on the PCIe1 copies, both masks, completions in `MT_INT1_SOURCE_CSR`) and MT7916 bring band 1 up with Linux's ring blocks and `MT_INT_BAND1_RX_DONE`; band 1 frames echo on band 1 only with a transmit-free event on `MT_RXQ_BAND1_WA`; band 1 kept through SER and a full restart (refused without its rings once up); refused: band 1 rings on a single-band MT7915, rings built at the single-function place with a second function paired; the model carries no band 1 traffic for a ring never programmed or programmed without `hif1_ofs`, and drops band 1 frames on a single-band chip |
| `ctrl` (MT7927, MT7928) | T2 | `tests/connac3.rs`: MT7927 boots through the semaphore-guarded reset (status read before and after, window put back), its prefetch, `mt7927_wfdma_setup()` bits, pointer resets, ring 4/6/7 layout, chip id forced from `0x6639`, ASPM off; MT7928 boots from four files byte for byte in Linux's order (CBMCU signature then sections, ROM patch, PHY RAM in the WA mode started on the DSP, WM RAM), its `GLO_CFG`/`GLO_CFG_EXT0`, thresholds, light scheduler and PCIe MAC, no WPDMA re-init; reset reloads all four; a preloaded CBMCU patch is skipped; refused by the model: MT7925's reset or WFDMA setup on an MT7927, a ROM that never idles (`RomIdle`), MT7928 without its CBMCU patch, PHY RAM or light scheduler, a malformed CBMCU file |
| Audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `sync` clean over bring-up, a command, a data round trip and stop, for MT7921, MT7925, MT7927 and MT7928 (map `MT76`), MT7915 and MT7916 (map `ap::MT7915`), and with band 1 up (MT7915, MT7916, MT7915 with its second function: band 1 frame round trip and transmit-free event), with no protocol violation logged by the model; surprise removal at every register access ends `Gone` (or `Ok` having lost no read), never a hang: 274 accesses (MT7921), 302 (MT7915), 253 (MT7916), 265 (MT7925), 298 (MT7927), 380 (MT7928), 415 (MT7915 + second function + band 1) |
| Property | T1 | `tests/prop.rs`: random frame batches (1–5 segments, 1–699 bytes each) echo byte for byte in order with the ring fully reclaimed; random register reads answered in sequence |

Counts: 62 unit tests, 71 scenario/property/audit tests, 3 model tests;
27 Kani harnesses (`scripts/kani.sh -p mt76`). Miri: not run (no
`unsafe`, no raw memory). wasm: `cargo build -p halos-mt76 --target
wasm32-unknown-unknown`; the demo runs under `wasmtime`.

## Control-future sizes

`tests/send.rs` (over `ZeroMmio`, `HostDma`, `NopHal`; all `Send`):

| Future | Bytes |
|--------|------:|
| `power_on` | 1424 |
| `dma_init` | 656 |
| `mcu_init` | 2264 |
| `start` | 2360 |
| `mcu` | 1008 |
| `load_patch` | 1528 |
| `load_ram` | 1496 |
| `reset` | 2344 |
| `recover` | 2496 |
| `reinit_if_needed` | 1416 |
| `stop` | 1520 |
| `ser` | 632 |
| `load_ram_wa` | 1496 |
| `load_cb_patch` | 1384 |
| `load_phy_ram` | 1496 |

The same futures on an MT7915 row with band 1 (`start` 2360, `recover`
2496, `ser` 632) are the same types: the family is chosen inside, and a
`Band1` is one more borrowed argument. `Controller` itself is 3984 bytes
(the 2 KiB event buffer).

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
bytes (`chip.patch`, `chip.ram_wm`, `chip.ram_wa`, `chip.cb_patch`,
`chip.phy_ram` are Linux's file names; `Firmware::with_wa` for the
MT7915 family, `Firmware::with_cb` for MT7928), band 1's rings and
`McuBuffers::band1_wa_events` for a DBDC MT7915-family chip that runs
band 1, and posts its receive buffers (band 1's too) after
`start`/`reset`/`ser`. Interrupts: take the handle after `dma_init`;
`take_irq` in the handler, `on_irq` to learn what to drain (`rx_band1`
for band 1), `rearm` after.

## Known gaps

* MT7915 family: band 1 through WED (`MT_INT_WED_*`, the WED ring
  bases) and the MT798x single-band-on-band-1 case (`band_idx` 1); the
  firmware's memory-region core dump (`mt7915_mac_dump_work()`, `coredump.c`) is not
  read; `MT_SWDEF_MODE` other than normal; the MT798x WMAC.
* Connac3: what Linux does above the transport for MT7927/MT7928 is
  the MAC layer's (MT7927's `mt7925_mcu_set_dbdc()` after `mcu_init`,
  MT7928's WTBL registers and transmit-status events, the AXI-DMA
  calibration cache `mt7925e_axidma_cal_cache_init()`); the upstream
  port's ASPM (above); MT7928 descriptor rings above 4 GiB.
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

Cohesion pass 5 looked for the 802.11 items across iwlwifi, ath11k,
mt76, rtw88 and rtw89 and lifted none: no driver parses an 802.11
header, and the RX status, TX status and queue fields each carries are
vendor codes, so a `spec/ieee80211` would have no two consumers until a
MAC layer exists.
