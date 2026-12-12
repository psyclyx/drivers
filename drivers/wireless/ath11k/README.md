# pure-ath11k

A pure, verified, `no_std` host transport for Qualcomm 802.11ax/be PCIe
chips: the bus half of Linux `drivers/net/wireless/ath/ath11k` (QCA6390,
WCN6855 hw2.0/2.1, QCA2066, QCA6698AQ, QCN9074) with `ath12k` (WCN7850,
QCN9274 hw1.0/2.0) as rows of the same tables where the hardware shape
matches. No allocation, no locks, no atomics, no `unsafe`.

It takes a chip from PCIe attach to "WMI ready": SoC identification, the
BAR register window, the PCIe software reset, the firmware download and
boot over MHI (`pure-mhi`: BHI SBL, BHIe image, mission mode), the QRTR/QMI
exchange that tells the firmware the Copy Engine layout and brings it to
`FW_READY`, the Copy Engine rings over HAL SRNGs, the HTC endpoint
handshake and credits, and WMI command/event framing; plus the crash path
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
| The per-chip table: 10 `Chip` rows (`ath11k_hw_params[]` + ath12k's), the columns the transport reads (CE host/target tables, service-to-pipe maps, `*_regs` CE/PCIe/REO columns, shadow, windowing, credit flow, `fix_l1ss`, MSI plan, MHI table, QMI instance, wake-for-access); the PCI id table and the SoC-version ladder (`TCSR_SOC_HW_SUB_VER` for QCA2066/QCA6698AQ) | `quirks.rs` | `core.c`, `hw.c`, `ce.c`, `pcic.c`, `pci.c`, `ath12k/wifi7/{hw,ce,pci,hal_*}.c` |
| The MHI controller tables (`ath11k_mhi_config_{qca6390,qcn9074}`, `ath12k_wifi7_mhi_config_{wcn7850,qcn9274}`) and `ath11k_mhi_register()`'s parameters (FBC, 512 KiB SBL/segments, RDDM, 36-bit window, `MHI_TIMEOUT_DEFAULT_MS`) | `mhi_cfg.rs` | `mhi.c`, `ath12k/wifi7/mhi.c` |
| HAL SRNG pointer arithmetic: `SrcRing` (`hp`, `cached_tp`, `reap_hp`: `src_num_free`, `get_next_entry`, `reap_next`, `get_next_reaped`), `DstRing` (`tp`, `cached_hp`: `dst_get_next_entry`, `dst_num_free`), device pointers range-checked | `srng.rs` | `hal.c` |
| CE ring layout: ring ids, R0/R2 register addresses, the shadow-register plan (20 non-CE rings, then the CE rings in pipe order: the `shadow_reg_v2` list `WLAN_CFG` sends), the setup program of `ath11k_hal_srng_{src,dst}_hw_init` + `ath11k_hal_ce_dst_setup` as data | `hal.rs` | `hal.c`, `ce.c` |
| Copy Engine pipes: `TxPipe` (send a `Segment` or staged bytes, reap completions, `state`/`restore`), `RxPipe` (own slot pool, replenish, receive + re-post, zero/oversize length refused) with fences and syncs | `ce.rs` | `ath11k_ce_send`, `ath11k_ce_rx_post_pipe`, `ath11k_ce_completed_{recv,send}_next`, `ath11k_ce_recv_process_cb` |
| HTC: header, READY, CONNECT_SERVICE(+RESP), SETUP_COMPLETE_EX, credit trailers (codecs); `Htc` endpoint table, credit allocation (one credit on shadow chips), tx credit accounting with refund, the receive demultiplexer | `wire/htc.rs`, `htc.rs` | `htc.h`, `htc.c` |
| `Link`: the pipes + HTC as the command channel: sync `send`/`send_wmi`/`poll`, async `wait_ready`, `connect`, `start`, `wmi_send` (waits for credits), `wmi_event` | `link.rs` | `ath11k_htc_*`, `ath11k_wmi_cmd_send` |
| WMI framing: command header, TLV build/walk with the policy minimum lengths, `WMI_READY_EVENTID` decode | `wire/wmi.rs` | `wmi.h`, `ath11k_wmi_tlv_iter` |
| QRTR v1 packets and name-service control packets; QMI header/TLVs; the WLFW `IND_REGISTER`, `WLAN_CFG` (target CE pipes, service map, shadow list), `WLAN_MODE` encoders; indication ids | `wire/{qrtr,qmi}.rs` | `af_qrtr.c`, `qmi_encdec.c`, `qmi.c`/`qmi.h` |
| `QmiClient` (HELLO answer, WLFW `NEW_SERVER`, one transaction, `RESUME_TX`) and `QmiLink` over the MHI `IPCR` channels (20/21) | `qmi.rs`, `qmi_link.rs` | `qmi.c`, `net/qrtr/mhi.c` |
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
* `ath11k/qmi.c`, `qmi.h`: indication registration, WLAN_CFG, WLAN_MODE, FW_READY.
* `ath11k/coredump.h`: the dump file format.
* `ath12k/pci.c`, `ath12k/wifi7/{pci,hw,ce,mhi,hal_wcn7850,hal_qcn9274}.c`: the rows, the window with static-bit preservation and the MHI alias.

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

## Layout and ownership

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M, D, E>` | control | the BAR (`Bar<M>`: window state), the `mhi::Host` (context, command and event ring buffers), the chip row, the shadow plan, the lifecycle |
| `QmiLink<D>` | control | the two `IPCR` MHI channels, uplink/downlink slot pools, the `QmiClient` |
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
| configure | `qmi_bring_up`, `tx_pipe`/`rx_pipe`, `htc_bring_up` | `ath11k_qmi_*`, `ath11k_ce_init_pipes()`, `ath11k_htc_*` |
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
| `wire::{wmi, qmi, qrtr, dump}` | T1 | proptests: build/walk round trips, parsers never panic on arbitrary bytes; byte-exact unit tests against Linux layouts |
| `quirks`, `hal`, `mhi_cfg` | T1 | unit tests against Linux counts and addresses (shadow plan indices, ring programs, service pipes, identification ladder, MHI tables validate) |
| `ce`, `htc`, `link`, `qmi`, `qmi_link`, `ctrl` | T2 | scenarios against the model: QCA6390, QCN9074, WCN6855 hw2.1, QCN9274 to WMI ready; WCN7850 to `FW_READY`; WMI echo, HTT echo; faults (crash → RDDM dump → restart, refused QMI, refused HTC connect, silent target, zero-length receive, bad device pointer, BHI image mismatch, removal mid-flight); fence and sync audits clean over the whole QCA6390 and QCN9074 bring-ups; surprise removal at each of the 839 register accesses of the QCA6390 bring-up ends `Gone` (or `Ok` only after the last read) |

Counts: 40 unit tests (Miri clean), 19 integration tests, 6 Kani harnesses
(`scripts/kani.sh -p ath11k`), wasm demo under wasmtime.

Control-future sizes (`tests/send.rs`, `NopHal`, `ZeroMmio`, `HostDma`):
`power_up` 968 B, `power_down` 736 B, `qmi_bring_up` 3120 B (a 2 KiB QRTR
packet buffer), `htc_bring_up` 856 B, `wmi_init` 904 B, `collect_dump`
296 B; `Controller<_, _, 2>` 1624 B. All `Send`.

Benchmarks (`benches/datapath.rs`: SRNG send/reap, CE descriptor encode,
window route, one CE send against `ArrayMmio`) compile in every gate; no
numbers recorded.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci))?          // None: not ours
ctrl = Controller::new(bar0, ctx, cmd, [er0, er1], cfg)?
ctrl.init_pci(&pci); chip = ctrl.identify(hal)?
// the firmware file in DMA memory: SBL (first 512 KiB) + BHIe segments + vector table
ctrl.power_up(hal, &mut Image { sbl, amss: Some(Bhie { segments, vector }) }).await?
qmi  = QmiLink::new(mhi_cfg::table(chip.mhi), ul_ring, dl_ring, ul_pool, dl_pool, SLOT, chip.qmi_service_ins_id)?
ctrl.qmi_bring_up(hal, &mut qmi, &mut scratch).await?    // FW_READY
link = Link::new(Htc::new(chip, 1)?); for each CE in chip.host_ce: link.add_tx(ctrl.tx_pipe(..)?) / add_rx(ctrl.rx_pipe(..)?)
eid  = ctrl.htc_bring_up(hal, &mut link, &mut buf).await?
ready = ctrl.wmi_init(hal, &mut link, eid, &init_tlvs, &mut buf, &mut deliver).await?
// data/control traffic: link.send_wmi / link.poll (sync) or link.wmi_send / wmi_event (async)
// interrupt: irq = handle.take_irq(); match ctrl.on_irq(hal, irq) { CollectDump => .., Restart => .., None => link.poll(..) }
```

## Toward shared wireless crates

Nothing here is 802.11 framing; what a `spec/ieee80211` would take from
this crate is nothing yet. Candidates for other shared layers:

* `subsys/qrtr`: the QRTR packet codecs, the name-service exchange and a
  QMI transaction tracker (`wire/qrtr.rs`, `wire/qmi.rs` framing,
  `qmi.rs`) are bus- and device-independent; modems over MHI and the
  Qualcomm remoteproc drivers use the same protocol.
* A Qualcomm `family` crate (`drivers/wireless/ath-common`?) if ath10k is
  added: HTC (`wire/htc.rs`, `htc.rs`) and WMI framing (`wire/wmi.rs`) are
  shared by ath10k/ath11k/ath12k.

## Known gaps

* QMI bring-up is the transport subset: no `HOST_CAP`, `RESPOND_MEM`
  (firmware memory), `BDF_DOWNLOAD`, `M3_INFO`, `CAP`/`DEVICE_INFO`,
  cold-boot calibration; a real firmware needs them before `WLAN_MODE`.
  The encoders are a `qmi::Writer` away.
* ath12k WCN7850 (and QCC2072): its non-CE SRNG layout differs, so the
  shadow plan is not tabled and its CE pipes are refused
  (`Unsupported::ShadowLayout`); it boots to `FW_READY`. IPQ5332/IPQ5424
  and the AHB chips (IPQ8074 row kept for the tables) are not driven.
* No CE interrupt-enable registers (`CE_HOST_IE_*`, AHB only), no
  `HAL_SRNG_FLAGS_CACHED` prefetch, no CE4 shadow-timer workaround
  (`ath11k_dp_shadow_*`), no big-endian byte swapping beyond the flag.
* No suspend/resume (MHI M3, HTC suspend), no MSI single-vector fallback
  logic (the plan table is there), no devcoredump assembly beyond the
  file-format codec.
* The WMI `INIT` body (resource configuration) and every WMI/HTT message
  body are the MAC layer's.
* The surprise-removal sweep covers QCA6390 only (one removal per run;
  839 runs).
