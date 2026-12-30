# halos-ath11k

A pure, verified, `no_std` host transport for Qualcomm 802.11ax/be PCIe
chips: the bus half of Linux `drivers/net/wireless/ath/ath11k` (QCA6390,
WCN6855 hw2.0/2.1, QCA2066, QCA6698AQ, QCN9074) with `ath12k` (WCN7850,
QCC2072, QCN9274 hw1.0/2.0) as rows of the same tables where the hardware
shape matches, and Peach v2 (WCN786x, PCI `17cb:110e`, the OnePlus 15's
chip) as a revision of WCN7850 booted the way Qualcomm's `cnss2` boots it. No allocation, no locks, no atomics, no `unsafe`.

It takes a chip from PCIe attach to "WMI ready": SoC identification, the
BAR register window, the PCIe software reset, the firmware download and
boot over MHI (`halos-mhi`: BHI SBL, BHIe image, mission mode), the QRTR/QMI
firmware boot Linux runs before the firmware works (host capabilities,
the firmware's memory from a caller pool with Linux's "delayed" fallback,
board data picked from `board-2.bin` down Linux's board-name ladder, the
regulatory database and calibration data where Linux sends them, the M3
image, `FW_READY`, then the Copy Engine layout and mission mode), the
Copy Engine rings over HAL SRNGs (WCN7850 over its shadow registers), the
HTC endpoint handshake and credits, and WMI command/event framing; plus the crash path
(MHI SYS_ERR → RDDM dump → restart). The 802.11 MAC (mac80211, WMI/HTT
message *content*, the data-path REO/TCL/WBM rings) is out of scope:
WMI bodies and HTT frames are opaque bytes to this crate.

The crate builds for `wasm32-unknown-unknown` and the bare-metal targets;
the same code boots the chip model under `wasmtime`
(`model/examples/ath11k_wasm_demo.rs`). QEMU emulates none of these chips:
model-only (roadmap "M").

## Scope

| Implemented | Where | Linux |
|-------------|-------|-------|
| BAR0 registers with Linux's names (`hw::regs!` map `ATH11K`: window register, global reset, wake, BHIe vector registers, `TCSR_SOC_HW_VERSION`, the 36 shadow registers, the three windows); SoC addresses (`WLAON_*`, `PCIE_*` PHY, `GCC_*`, CE/UMAC bases); the SRNG register blocks | `regs.rs` | `pci.h`, `pcic.h`, `mhi.h`, `hal.h` |
| The register window: pure `Window::route` (dynamic window 1, static CE/UMAC windows 2/3, ath12k's MHI alias), `Bar` (select + read-back flush, restore after reset, static select) | `window.rs` | `ath11k_pci_window_{read,write}32`, `ath11k_pci_select_{,static_}window`, `ath11k_pci_get_window_start`, `ath12k_pci_read32` |
| The per-chip table: 12 `Chip` rows (`ath11k_hw_params[]` + ath12k's + Peach from the vendor driver), the columns the transport reads (CE host/target tables, service-to-pipe maps, `*_regs` CE/PCIe/REO columns, shadow, windowing, credit flow, `fix_l1ss`, MSI plan, MHI table, QMI instance, wake-for-access); the PCI id table and the SoC-version ladder (`TCSR_SOC_HW_SUB_VER` for QCA2066/QCA6698AQ) | `quirks.rs` | `core.c`, `hw.c`, `ce.c`, `pcic.c`, `pci.c`, `ath12k/wifi7/{hw,ce,pci,hal_*}.c` |
| The MHI controller tables (`ath11k_mhi_config_{qca6390,qcn9074}`, `ath12k_wifi7_mhi_config_{wcn7850,qcn9274}`) and `ath11k_mhi_register()`'s parameters (FBC, 512 KiB SBL/segments, RDDM, 36-bit window, `MHI_TIMEOUT_DEFAULT_MS`) | `mhi_cfg.rs` | `mhi.c`, `ath12k/wifi7/mhi.c` |
| HAL SRNG pointer arithmetic: `SrcRing` (`hp`, `cached_tp`, `reap_hp`: `src_num_free`, `get_next_entry`, `reap_next`, `get_next_reaped`), `DstRing` (`tp`, `cached_hp`: `dst_get_next_entry`, `dst_num_free`), device pointers range-checked | `srng.rs` | `hal.c` |
| CE ring layout: ring ids (ath12k's numbering programmed on ath12k), R0/R2 register addresses, the shadow-register plan (ath11k: 20 non-CE rings; WCN7850: its 29 UMAC non-CE rings; then the CE rings in pipe order: the `shadow_reg_v2`/`_v3` list `WLAN_CFG` sends), the setup program of `ath11k_hal_srng_{src,dst}_hw_init` + `ath11k_hal_ce_dst_setup` as data | `hal.rs` | `hal.c`, `ce.c` |
| Copy Engine pipes: `TxPipe` (send a `Segment` or staged bytes, reap completions, `state`/`restore`), `RxPipe` (own slot pool, replenish, receive + re-post, zero/oversize length refused) with fences and syncs | `ce.rs` | `ath11k_ce_send`, `ath11k_ce_rx_post_pipe`, `ath11k_ce_completed_{recv,send}_next`, `ath11k_ce_recv_process_cb` |
| HTC: header, READY, CONNECT_SERVICE(+RESP), SETUP_COMPLETE_EX, credit trailers (codecs); `Htc` endpoint table, credit allocation (one credit on shadow chips), tx credit accounting with refund, the receive demultiplexer | `wire/htc.rs`, `htc.rs` | `htc.h`, `htc.c` |
| `Link`: the pipes + HTC as the command channel: sync `send`/`send_wmi`/`poll`, async `wait_ready`, `connect`, `start`, `wmi_send` (waits for credits), `wmi_event` | `link.rs` | `ath11k_htc_*`, `ath11k_wmi_cmd_send` |
| WMI framing: command header, TLV build/walk with the policy minimum lengths, `WMI_READY_EVENTID` decode | `wire/wmi.rs` | `wmi.h`, `ath11k_wmi_tlv_iter` |
| Every WLFW message of the firmware boot: `IND_REGISTER`, `HOST_CAP` (incl. ath12k's MLO, feature list, dynamic memory), `PHY_CAP`, `REQUEST_MEM_IND`/`RESPOND_MEM`, `CAP` (target info), `BDF_DOWNLOAD` (6 KiB segments, EEPROM form), `M3_INFO`, `WLAN_INI`, `WLAN_CFG` (target CE pipes, service map, `shadow_reg_v2`/`_v3`), `WLAN_MODE`; encoders and decoders both ways | `wire/qmi.rs` (QRTR packets: `spec/qrtr`; QMI header and TLVs: `spec/qmi`) | `qmi_encdec.c`, ath11k/ath12k `qmi.c`/`qmi.h` |
| `board-2.bin`: the container (magic, IEs, NAME/DATA sub-IEs), the board-name ladder (`bus=pci,vendor=..,qmi-chip-id=..,qmi-board-id=..,variant=..` and its fallbacks, per family and search mode), selection with the `board.bin`/`regdb.bin` API-1 fallback, ELF detection | `wire/board.rs` | `ath11k_core_fetch_bdf()`, `_fetch_regdb()`, `_fetch_board_data_api_n()`, `_parse_bd_ie_board()`, `__ath11k_core_create_board_name()` (and ath12k's) |
| Firmware memory: `FwMem<D, N>` over the caller's buffers; pure `place` (first fit, page/64 KiB alignment, ath12k's provided types, Linux's "delayed" rule: ath11k at most 5 segments, ath12k above `qmi_max_chunk_size`), sync + fence before the answer, ath12k's MLO chunk zeroed | `fwmem.rs` | `ath11k_qmi_alloc_target_mem_chunk()`, `ath12k_qmi_alloc_chunk()`, `_respond_fw_mem_request()` |
| The firmware boot sequence: `Controller::qmi_bring_up(hal, link, &mut FwFiles, scratch)`; the pure `host_cap` / `num_radios` / `mlo_capable` | `boot.rs` | `ath11k_qmi_driver_event_work()` and its handlers, `ath11k_core_qmi_firmware_ready()` up to `ath11k_qmi_firmware_start()`; ath12k's |
| `QmiClient` (HELLO answer, WLFW `NEW_SERVER`, one transaction, `RESUME_TX` for `confirm_rx`) and `QmiLink` over the MHI `IPCR` channels (20/21): one packet per poll, a latch for indications that arrive early, requests laid out in the caller's scratch | `qmi.rs`, `qmi_link.rs` | `qmi.c`, `qmi_interface.c`, `net/qrtr/mhi.c`, `af_qrtr.c` |
| The crash dump file (`ath11k_dump_file_data` + TLV sections): header encode/decode, section walk, size | `wire/dump.rs` | `coredump.h`, `ath11k_pci_coredump_*` |
| `Controller`: `identify`, `init_pci` (ASPM off, MSI on) / `restore_aspm`, `sw_reset` (LTSSM, hot reset, interrupt clear, QFPROM power, L1SS PHY fix, BHIe vector clear, debug registers, SoC global reset, `MHICTRL_RESET`), `power_up`, `power_down`, `read32`/`write32` with the MHI wake vote, `ce_doorbell`, `tx_pipe`/`rx_pipe`, `qmi_bring_up`, `htc_bring_up`, `wmi_init`, `irq_handle`/`on_irq`, `poll_mhi`, `crash_info`, `collect_dump`, `Escalation` | `ctrl.rs` | `pci.c`, `pcic.c`, `mhi.c`, `core.c` |

### Linux files covered

* `ath11k/pci.c`, `pci.h`: probe ladder, window access, global reset, debug registers, L1SS fix, LTSSM, interrupt clear, QFPROM, force wake, power up/down, ASPM.
* `ath11k/pcic.c`, `pcic.h`: register access with wakeup, MSI tables, service-to-pipe map.
* `ath11k/mhi.c`, `mhi.h`: the MHI tables and registration parameters, vector clear, `MHICTRL_RESET`, the RDDM callback.
* `ath11k/ce.c`, `ce.h`: host CE tables, pipe setup, send/receive/complete, shadow configuration order.
* `ath11k/hal.c`, `hal.h`, `hal_desc.h`: SRNG config template (CE rows + the non-CE rows for the shadow plan), SRNG arithmetic, hardware init, CE descriptors.
* `ath11k/htc.c`, `htc.h`: all of it except suspend/wakeup handling beyond reporting.
* `ath11k/wmi.c`, `wmi.h`: framing, the TLV iterator, ready event, the service-ready minimum length.
* `ath11k/hw.c`, `core.c`: the hw-params and register tables (transport columns).
* `ath11k/qmi.c`, `qmi.h`: the whole PCIe firmware boot: indication registration, host capabilities, memory request/response (allocation and the delayed fallback), target capabilities, regdb/BDF/caldata download, M3 info, FW_READY/FW_INIT_DONE, WLAN_INI, WLAN_CFG, WLAN_MODE. Not: `DEVICE_INFO` (hybrid bus only), the DT reserved-memory assignment (`ath11k_qmi_assign_target_mem_chunk()`), `fixed_bdf_addr` (AHB), cold-boot calibration (factory-test mode only on these chips).
* `ath11k/core.c`: `ath11k_core_fetch_bdf()`, `_fetch_regdb()`, the board-2.bin parser, the board names.
* `ath12k/qmi.c`, `core.c`: the same for WCN7850/QCN9274, plus `PHY_CAP`, the MLO advertisement for a single-device group, `feature_list`, `dynamic_mem_support`, `shadow_reg_v3`, 64 KiB chunk alignment. Not: multi-device MLO groups.
* `ath12k/qmi.c` `ath12k_qmi_wlanfw_aux_uc_info_send()`, `wifi7/hal_qcc2072.c`: QCC2072's row and its auxiliary microcode.
* `ath11k/coredump.h`: the dump file format.
* `ath12k/pci.c`, `ath12k/wifi7/{pci,hw,ce,mhi,hal,hal_wcn7850,hal_qcn9274}.c`: the rows, the window with static-bit preservation and the MHI alias, WCN7850's SRNG template (`ath12k_hal_srng_create_config_wcn7850()`) for its shadow plan, `ath12k_wifi7_hal_srng_update_shadow_config()`.

### Peach (vendor sources)

Mainline has no row for this chip. Everything here is from the SM8850
vendor modules, `qcom/opensource/wlan`:

| Fact | From |
|------|------|
| device 0x110e, v2 only | `platform/cnss2/main.h`, `hif` (`hif_get_device_type()`: only `PEACH_V2` has a target table) |
| window register 0x3278, SoC version at BAR 0x224 | `cnss2/reg.h`, `cnss2/pci.c` |
| Copy Engine block, UMAC ring pointers and shadow block where WCN7850 has them | `fw-api/hw/peach/v2`, `hal/wifi3.0/peach/hal_peach.c` |
| CE pipes: WCN7850's with 3520-byte WMI buffers | `hif/src/ce/ce_assignment.h` `*_ce_config_wlan_kiwi`, without `FEATURE_PKTLOG` and `WLAN_FEATURE_WMI_DIAG_OVER_CE7` |
| MHI: 32 channels, 10 s, QRTR pair, unmoderated data ring, doorbells held in M2 (`m2_no_db`) | `cnss2/pci.c` `cnss_mhi_config_no_diag` without `CONFIG_MHI_SATELLITE` |
| AMSS starts at `sbl_size` in the file, whatever is there (`mhi_cfg::fw_split`) | `cnss2/pci.c` `cnss_is_tme_supported()`, `mhi/host/boot.c` |
| no software reset: WLAN_EN is dropped between boots (`Chip::power_cycled`) | `cnss_qca6290_powerup()`, `cnss_power_off_device_host()` |
| `IND_REGISTER` without `FW_READY`; no `PHY_CAP`; `HOST_CAP` with one chip of two links in group 0, the wake MSI, platform name and build type (`Config::platform`) | `cnss2/qmi.c` |
| every requested memory type provided, no "delayed" answer | `cnss_pci_alloc_fw_mem()` |
| regulatory database failure ignored; `AUX_UC_INFO` when `CAP` says the firmware takes it (`FwMem::with_aux_uc`) | `cnss_fw_mem_ready_hdlr()`, `cnss_is_aux_support_enabled()` |

`cnss2` picks one board file by board id (`bdwlan.e<id>`, `regdb.bin`): the
caller passes them as `FwFiles::board` and `FwFiles::regdb`.

Deviations from Linux, each deliberate:

* **Selecting window 1 keeps the static pages** (ath12k's
  `WINDOW_STATIC_MASK`); ath11k's `ath11k_pci_select_window()` overwrote
  them on static-window chips.
* **Each CE ring owns its device-pointer word** (after its descriptors, 8-byte
  aligned) instead of a slot of the shared `hal->rdp` array: the hardware
  takes a per-ring address, and no two pipes then share memory.
* **Device-written ring pointers are range-checked** (`Fault::RingPointer`);
  Linux trusts them.
* **The receive tail is written only when an entry was consumed** (Linux's
  `access_end` writes it on every call).
* **Waits whose condition lives in DMA memory** (QMI, HTC, WMI) read
  `MHISTATUS` between polls so a removed device ends them `Gone` instead
  of running out the bound.
* The power-up fences before its first register write: the image the
  caller placed in memory is the device's from then on (Linux gets it from
  `writel()`).
* `init_pci` (ASPM off, MSI on) is a separate call before `power_up`;
  Linux does it inside `ath11k_pci_power_up()` after the software reset.
* **The QMI boot is one sequence**: Linux reacts to indications from a
  workqueue; here `qmi_bring_up` walks the same steps in Linux's order and
  latches indications that arrive early (`Latch`). Linux waits for the
  memory and ready indications without a bound; here the QMI bound applies.
* **Ignored failures stay ignored but a gone device is not**: ath11k's
  regdb download, ath12k's `PHY_CAP` and calibration download go through
  `hw::ignore`, except a `Gone` result, which ends the boot.
* **Bad packets are dropped, as Linux drops them**: a wrong QRTR header or
  length, a QMI message too short or, when it is one we handle, not
  decodable. The first is logged, all are counted (`QmiLink::dropped`), and
  the wait goes on under its own deadline. Messages without a handler are
  skipped by their header. An answer that does not decode fails its request.
* **`RESUME_TX` comes from the address the packet was sent to** (as
  `qrtr_node_rx_work()` does); the previous version built it from the
  control port and then dropped it, which stalls a firmware that asks for
  flow-control credit.
* **Firmware memory is carved from caller buffers** instead of one
  `dma_alloc_coherent()` per segment: a segment no buffer can hold is the
  failed allocation Linux's fallback is about. The same request places
  the same way, which is Linux's chunk reuse across restarts.

## Layout and ownership

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M, D, E>` | control | the BAR (`Bar<M>`: window state), the `mhi::Host` (context, command and event ring buffers), the chip row, the shadow plan, the lifecycle |
| `QmiLink<D>` | control | the two `IPCR` MHI channels, uplink/downlink slot pools (8 KiB slots), the `QmiClient`, the indication `Latch` |
| `FwMem<D, N>` | control (lent to the firmware) | the caller's firmware-memory buffers and the current grants; untouched by the host until power-down |
| `FwFiles<'_, D, N>` | control (borrowed for `qmi_bring_up`) | `board-2.bin`, `board.bin`, `regdb.bin`, calibration data, the variant, `m3.bin` in DMA memory, the `FwMem` |
| `Link<D>` | data | `Htc` and every `TxPipe`/`RxPipe` (ring buffers, staging slots, receive pools) |
| `mhi::IrqHandle<M>` | irq | a register handle; `take_irq` reads MHI state and EE |

The Copy Engine interrupts carry no status register (Linux masks the line
and schedules a tasklet): their owner just polls the pipes
(`Link::poll`). The MHI interrupt goes `take_irq` → `Controller::on_irq`
→ `Escalation`.

## Lifecycle

| Stage | Here | Linux |
|-------|------|-------|
| attach | `Config::for_pci`, `Controller::new` (no I/O), `identify`, `init_pci` | `ath11k_pci_probe()` |
| reset | `sw_reset` (inside `power_up`/`power_down`) | `ath11k_pci_sw_reset()` |
| handoff | `power_up`: MHI to mission mode | `ath11k_pci_power_up()`, `ath11k_mhi_start()` |
| calibrate | `qmi_calibrate`, then `power_down`, once after the chip was without power, with the same `FwMem` for the start after it (cnss2 on phones with `qcom,wlan-cbc-enabled`) |
| configure | `qmi_bring_up` (server, `PHY_CAP`, `IND_REGISTER`, `HOST_CAP`, memory, `CAP`, regdb/BDF/caldata, `M3_INFO`, `FW_READY`, `WLAN_INI`/`WLAN_CFG`/`WLAN_MODE`), `tx_pipe`/`rx_pipe`, `htc_bring_up` | `ath11k_qmi_driver_event_work()`, `ath11k_core_qmi_firmware_ready()`, `ath11k_ce_init_pipes()`, `ath11k_htc_*` |
| start | `wmi_init` → `State::Running` | `ath11k_core_start()` up to WMI ready |
| stop | `power_down` | `ath11k_pci_power_down()` |
| recover | `on_irq`/`poll_mhi`/`escalation` → `collect_dump` → `power_down` → bring-up again | `ath11k_mhi_op_status_cb()`, `reset_work`, `ath11k_core_reset()` |

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `srng` | T3 | Kani: source-ring operations keep pointers valid and never over-free (all reachable triples, ≤ 8 entries of ≤ 4 dwords); device pointers accepted exactly when valid; destination ring hands out what was produced. Proptests against queue models |
| `window` | T3 | Kani: every SoC address below 32 MiB routes inside the BAR and the shown page + offset is the address, for every window register state, static or dynamic. Proptest of the same plus static-bit preservation |
| `wire::ce` | T3 | Kani: all three descriptors round-trip for every field value; proptests |
| `wire::htc` | T3 | Kani: `Frame::parse` on any ≤ 16-byte input stays in bounds; proptests (round trips, parse never panics) |
| `wire::{wmi, qmi, dump}` | T1 (QMI memory decode T3) | proptests: build/walk round trips (`HOST_CAP` incl. MLO, `REQUEST_MEM_IND`, `RESPOND_MEM`, `CAP`, `BDF_DOWNLOAD` segmentation reassembles every length and type), every decoder never panics on arbitrary bytes; byte-exact unit tests against Linux layouts (`HOST_CAP`, `RESPOND_MEM`, `WLAN_MODE`, `WLAN_CFG`). Kani: `MemRequest::decode` on any ≤ 24-byte body stays in bounds and never claims more segments than fit |
| `wire::board` | T3 | Kani: the IE walk (`ies`) over any ≤ 20-byte body never panics and yields only IEs inside it. Proptests: built files find every entry (first wins), parse/find never panic, names always fit `BOARD_NAME_SIZE`; unit tests: Linux's names for both families and search modes, `%d` of large ids, the ladder order, the API-1 fallback, ELF detection |
| `fwmem` | T3 | Kani: for any ≤ 3-segment request over two buffers, every placed segment is inside a buffer, aligned for its family, disjoint from the others; unprovided ath12k types get address zero. Proptest of the same over 20 segments and 3 buffers; unit tests of the delayed rule per family |
| `boot` (`host_cap`, `num_radios`, `mlo_capable`) | T1 | unit tests against Linux's `HOST_CAP` per chip (QCA6390 `nm_modem` 0x1e, QCN9074 mode 2 without `nm_modem`, WCN7850 feature list and MLO over two links, QCN9274 low-memory mode and firmware-feature MLO) |
| `quirks`, `hal`, `mhi_cfg` | T1 | unit tests against Linux counts and addresses (shadow plan indices, ring programs, service pipes, identification ladder, MHI tables validate) |
| `ce`, `htc`, `link`, `qmi`, `qmi_link`, `boot`, `ctrl` | T2 | scenarios against a model whose firmware refuses to come up without the boot exchange (host caps with memory indications registered, memory it can reach and stamps, the board data/regdb/caldata byte for byte, the M3 image it reads back, `RESUME_TX` for every `confirm_rx`; `WLAN_CFG`/`WLAN_MODE` refused before `FW_READY`; HTC silent before `WLAN_MODE`): QCA6390, QCN9074, WCN6855 hw2.1, WCN7850 (over its shadow registers), QCN9274 to WMI ready; the QMI sequence in Linux's order; the name ladder's fallback, `board.bin`/`regdb.bin`, a board-2.bin for another board, a missing regdb (ignored on ath11k, so the firmware stays down; fatal on ath12k), calibration data and the EEPROM form, a wrong or missing M3, the delayed-memory fallback on QCA6390 and WCN7850 (64 KiB), a pool too small, the same grants after a restart, removal mid board download; WMI echo, HTT echo; faults (crash → RDDM dump → restart, refused QMI, an answer that does not decode, every kind of bad packet before every message, a flood of them, refused HTC connect, silent target, zero-length receive, bad device pointer, BHI image mismatch, removal mid-flight); fence and sync audits clean over the whole QCA6390, QCN9074, WCN7850 and Peach bring-ups; surprise removal at each of the 909 register accesses of the QCA6390 bring-up and the 715 of Peach's ends `Gone` (or `Ok` only after the last read) |

Counts: 68 unit tests, 56 integration tests, 12 Kani harnesses
(`scripts/kani.sh -p ath11k`), wasm demo under wasmtime.

Control-future sizes (`tests/send.rs`, `NopHal`, `ZeroMmio`, `HostDma`):
`power_up` 968 B, `power_down` 736 B, `qmi_bring_up` 2160 B (requests are
laid out in the caller's scratch), `htc_bring_up` 856 B, `wmi_init` 904 B,
`collect_dump` 296 B; `Controller<_, _, 2>` 1920 B. All `Send`.

Benchmarks (`benches/datapath.rs`: SRNG send/reap, CE descriptor encode,
window route, one CE send against `ArrayMmio`) compile in every gate; no
numbers recorded.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci))?          // None: not ours
ctrl = Controller::new(bar0, ctx, cmd, [er0, er1], cfg)?
ctrl.init_pci(&pci); chip = ctrl.identify(hal)?
// the firmware file in DMA memory, cut by mhi_cfg::fw_split(): SBL (first 512 KiB) + BHIe segments + vector table
ctrl.power_up(hal, &mut Image { sbl, amss: Some(Bhie { segments, vector }) }).await?
qmi  = QmiLink::new(mhi_cfg::table(chip.mhi), ul_ring, dl_ring, ul_pool, dl_pool, SLOT, chip.qmi_service_ins_id)?
// the files from /lib/firmware/ath11k/<chip.fw_dir>/ (the caller reads them), m3.bin copied into DMA memory,
// and buffers the firmware may have (zeroed, contiguous each; e.g. a few MiB in 512 KiB-2 MiB pieces)
mem  = FwMem::new([buf0, buf1, ..])
files = FwFiles { board2: Some(&board_2_bin), board: None, regdb: None, caldata, variant: bdf_ext, m3: Some((&m3_buf, m3_len)), mem: &mut mem }
ctrl.qmi_bring_up(hal, &mut qmi, &mut files, &mut scratch /* SCRATCH bytes */).await?   // firmware running
// keep `mem` and the M3 buffer until power_down: the firmware owns them
link = Link::new(Htc::new(chip, 1)?); for each CE in chip.host_ce: link.add_tx(ctrl.tx_pipe(..)?) / add_rx(ctrl.rx_pipe(..)?)
eid  = ctrl.htc_bring_up(hal, &mut link, &mut buf).await?
ready = ctrl.wmi_init(hal, &mut link, eid, &init_tlvs, &mut buf, &mut deliver).await?
// data/control traffic: link.send_wmi / link.poll (sync) or link.wmi_send / wmi_event (async)
// interrupt: irq = handle.take_irq(); match ctrl.on_irq(hal, irq) { CollectDump => .., Restart => .., None => link.poll(..) }
```

## Toward shared wireless crates

Nothing here is 802.11 framing; what a `spec/ieee80211` would take from
this crate is nothing yet. Candidates for other shared layers:

* `spec/qrtr` supplies the QRTR packets (both header versions; what the
  host sends is v1). What `qrtr_endpoint_post()` refuses is dropped, not an error. The name-service exchange and the one-request
  tracker in `qmi.rs` could move to a `subsys/qrtr`.
* `spec/qmi` supplies the QMI header, the TLV walk and the builder. A
  message that is handled is checked whole before any of it is used: the
  length must match and every TLV must fit. Of a repeated TLV the last
  counts, as in `qmi_decode()`. The WLFW messages
  stay here: `qmi::wlfw` has the ones the integrated chips use, with other
  fields.
* `spec/qca-fw` now supplies HTC framing, WMI-TLV codecs and the aligned
  board container for ath10k, ath11k and ath12k. This crate retains its
  public wire types, the 12-byte HTC reply requirement, firmware credit
  padding, WMI event minima and PCI-specific name selection. The WMI
  builder rejects values whose padded length exceeds a 16-bit field.

## Known gaps

* The QMI boot is the PCIe one. Not done: `DEVICE_INFO` (hybrid-bus
  WCN6750), firmware memory from DT reserved regions
  (`ath11k_qmi_assign_target_mem_chunk()`, `memory-region` on IPQ boards)
  and `fixed_bdf_addr`, cold-boot calibration (`coldboot_cal_mm` is off on
  every PCIe row; QCN9074 calibrates only in factory-test mode), multi-device MLO groups (one device is
  advertised as group `0xff`), the `firmware-N.bin` container (the caller
  passes the parsed M3 and sets `Config::fw_mlo`), and the SMBIOS/DT/ACPI
  variant lookup (the caller passes `bdf_ext`).
* The model's firmware validates what the host sends but is not a real
  firmware: QMI layouts are checked against Linux's element tables by
  hand, not against a capture.
* Peach: cold-boot calibration (`WLAN_MODE` calibration, then a power
  cycle), the calibration-database reuse from an RDDM dump (not claimed in
  the feature list), the audio processor's direct link (MHI satellite
  channels, the `kiwi_direct_link` CE tables), QDSS traces (their configuration is
  sent), WMI diagnostics on CE7, the on/off times in `WLAN_MODE` and the
  PCIe generation switch are not done. The bandwidth-scale event ring is
  not set up.
* IPQ5332/IPQ5424 and the AHB chips (IPQ8074 row kept for the
  tables) are not driven.
* No CE interrupt-enable registers (`CE_HOST_IE_*`, AHB only), no
  `HAL_SRNG_FLAGS_CACHED` prefetch, no CE4 shadow-timer workaround
  (`ath11k_dp_shadow_*`), no big-endian byte swapping beyond the flag.
* No suspend/resume (MHI M3, HTC suspend), no MSI single-vector fallback
  logic (the plan table is there), no devcoredump assembly beyond the
  file-format codec.
* The WMI `INIT` body (resource configuration) and every WMI/HTT message
  body are the MAC layer's.
* The surprise-removal sweep covers QCA6390 and Peach (one removal per
  run); QCN9074 also loses the device in the middle of its board
  download.
