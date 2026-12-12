# drivers

Pure, verified, high-performance Rust reimplementations of Linux device
drivers that any kernel can embed, and that compile to WebAssembly.

A driver here never touches hardware, memory it did not receive, time, or a
lock. It is a state machine over plain data; every effect goes through a trait
the caller implements. The hardware knowledge comes from the Linux sources
(register sequences, timeouts, quirks); Linux's concurrency, allocation and
scheduling do not come along.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the contract and
[`CLAUDE.md`](CLAUDE.md) for the working rules.

## Layout

Directories group crates by layer (`ARCHITECTURE.md`, "Layers of the
workspace"), drivers by device class, and each model sits in `model/`
inside its crate. Every crate declares its layer in
`[package.metadata.drivers] role`; packages keep the `pure-` prefix, code
names the bare lib (`use hw::..`, `use nvme::..`). A dependency may only
point down the layers, and never from one driver to another.

### Base (`base/`): effect traits, verified primitives, observation, the simulator

| Crate | Role |
|-------|------|
| `pure-hw` | The boundary: `Mmio`, `PortIo`, `DmaBuffer`, `Clock`/`Sleep`/`Barrier`/`Diag` (`Hal` is their blanket alias), `PciConfig` with capability walks, `PciKey` and `ConfigMmio`, AMBA ids, typed registers and `regs!` maps, verified ring math, `DescRing` and `TagSet`, labelled waits (`wait::{bit, field, until, backoff, Paced}` with `Bound`), `errors!`, `Event`s and lifecycle stages, `exec::Task`, `Segment`, `ByteSource`, `flags!`, `NopHal` and `testing::{ZeroMmio, ZeroConfig}`. `no_std`, no deps, no unsafe |
| `pure-probe` | Observation without driver code: `Traced`/`TracedConfig`/`TracedDma`/`TracedHal` adapters into a `Sink` (`CellRing`, `LogSink`), fence and sync auditors, `regs!`-map decoding, metrics, `query` scans, fault injection (`Faulty`/`FaultyConfig` with `Removal`, `GoneAfter`, `Stuck`, `DropWrites`, `Flip`; `FaultyHal`). `no_std`, no alloc, no unsafe |
| `pure-sim` | Deterministic simulator: virtual clock, bus memory, the `Device` trait over a `Ctx` (interrupt line and MSI-X vectors), dword register files, PCI configuration bytes, `run`/`run_within`; every access, fence, DMA access and sync recorded as `probe` records |

### Spec (`spec/`): pure codecs of one external specification

| Crate | Role |
|-------|------|
| `pure-scsi` | SCSI CDB, sense, INQUIRY, READ CAPACITY, MODE SENSE codecs (`scsi_common.c`, `sd.c`) for virtio-scsi, USB BOT, UAS and UFS + `pure-scsi-model` (a SCSI disk target with unit attentions, sense and fault injection, used by the transport models) |
| `pure-hid` | HID 1.11 class codecs for every HID transport: report-descriptor items and report sizes, report types, class requests, the HID descriptor, usage pages, boot keyboard/mouse reports (`hid-core.c` sizing, `usbkbd.c`/`usbmouse.c`) |
| `pure-fb` | Framebuffer primitives for display drivers: DRM fourccs and format info, Linux's pixel conversions, clip rects and damage, fill/copy/glyph/damage blits, EDID decoding (`drm_fourcc.c`, `drm_format_helper.c`, `drm_rect.c`, `drm_edid.c`, fbdev `cfb*.c`) |
| `pure-eth` | IEEE 802.3 for every NIC: MAC addresses, Ethernet CRC, speed/duplex, pause resolution (Annex 28B), clause-22/45 MII registers, Ethernet/VLAN/ARP/IPv4/UDP/TCP framing and checksums, the Toeplitz RSS hash |
| `pure-rtc` | Real-time-clock vocabulary: `RtcTime`, seconds ↔ date over the proleptic Gregorian calendar, leap years, weekday, BCD (`drivers/rtc/lib.c`, `include/linux/bcd.h`) |
| `pure-spi-nor` | SPI NOR flash vocabulary: JESD216 SFDP (header, Basic Flash Parameter Table, 4-byte Address Instruction Table, Sector Map), the opcode set, read/program command selection and the erase planner (`drivers/mtd/spi-nor/{sfdp,core}.c`) + `pure-spi-nor-model` (a flash with NOR program semantics, status register, busy times and an SFDP image) |
| `pure-sff` | SFP module management (SFF-8472 / SFF-8079): the `0xA0` serial ID and `0xA2` diagnostics pages, identifier and compliance codes, vendor OUI, the ethtool module-info decision and dump layout (`ixgbe_get_module_info()`, `igb_get_module_info()`) for ixgbe and igb |
| `pure-nvme-spec` | NVMe codecs every host shares: SQE/CQE, status (with the fabrics codes), Identify, features, admin and NVM commands, SGLs with fabrics subtypes, the `CAP`/`VS`/`CC`/`CSTS`/`CRTO` property layouts, fabrics Connect/Property Get/Set and NQNs (`include/linux/nvme.h`, `drivers/nvme/host/fabrics.c`), lifted from `pure-nvme` for the PCIe and TCP hosts |

### Subsystems (`subsys/`): cores other drivers plug into

| Crate | Role |
|-------|------|
| `pure-pci` | PCI/PCIe core: ECAM, enumeration and bus numbering, BAR and bridge-window sizing, resource assignment, capabilities, MSI/MSI-X, PM, FLR, AER, native hotplug, ASPM/L1SS, DPC, PTM/ACS/ARI, SR-IOV (`drivers/pci/{probe,setup-bus,setup-res,pci,access,iov,quirks}.c`, `msi/msi.c`, `pcie/{aer,aspm,dpc,ptm}.c`, `hotplug/pciehp_*.c`) + `pure-pci-model` (routed PCIe hierarchy behind ECAM with slots, AER, DPC) |
| `pure-usb` | USB core over a `HostController` trait: Linux's tolerant descriptor parser, hub driver and `PortMachine`, enumeration, quirks, LPM, streams and isochronous transfers, lossless `Backpressure` polling; features `hid` (boot keyboard/mouse over `pure-hid`) and `storage` (Bulk-Only over `pure-scsi`) (`drivers/usb/core/{hub,message,config,quirks,generic}.c`, `hid/usbhid/usb{kbd,mouse}.c`, `usb/storage/transport.c`) + `pure-usb-model` (HCD-level bus with hubs, keyboards, disks, UAS, NCM and audio devices) |
| `pure-i2c` | I2C/SMBus core: messages, `I2C_FUNC_*`, SMBus protocols and data, the `I2c`/`Smbus` adapter traits, `i2c_smbus_*` client helpers, PEC, SMBus-over-I2C emulation (`include/linux/i2c.h`, `i2c-core-smbus.c`) + `pure-i2c-model` (event-level targets, SMBus EEPROM, ideal adapter) |
| `pure-bt-hci` | Bluetooth HCI host core: command/event/ACL/SCO/ISO codecs, command and buffer credits, `Control`/`Data` split fed by a sync `Demux`, the `hci_init1..4_sync` bring-up with `HCI_QUIRK_*`, inquiry, LE scan, (LE) connections over a `Transport` trait (`net/bluetooth/hci_{core,sync,event}.c`) + `pure-bt-hci-model` (software controller with peers and fault injection) |
| `pure-mhi` | Qualcomm MHI host bus core: BHI/BHIe firmware download (BHI, BHIe, FBC), the MHI/PM state machine and transition table, context arrays, command/transfer/event rings, wake vote, SYS_ERR recovery and RDDM dumps, with `Escalation` (`drivers/bus/mhi/host/{boot,init,main,pm}.c`) + `pure-mhi-model` (embeddable `MhiEngine` with a `Firmware` hook; model-only) |
| `pure-iommu` | IOMMU core: the contracts a DMA layer programs against, implemented by `pure-smmu-v3` and `pure-intel-iommu`: `Domain` (map/unmap returning the flush they owe, `flushed`, `iova_to_phys`, `PageSizes`), `Invalidate`/`InvalidationQueue` (async, and sync submit/poll), `Attach` (device → domain, blocking), `Fault` as plain data, `Prot` (`include/linux/iommu.h`, `iommu_pgsize()`) |

### Drivers (`drivers/<class>/<dev>/`)

| Class | Crate | Role |
|-------|-------|------|
| storage | `pure-nvme` | NVMe PCIe host driver with sync admin submit/poll under the async wrapper (`drivers/nvme/host/{pci,core}.c`) + `pure-nvme-model` |
| storage | `pure-nvme-tcp` | NVMe/TCP host over a caller-provided non-blocking byte stream: PDU codecs and CRC32C digests, ICReq/ICResp, Connect, the property bring-up, in-capsule and R2T-driven writes, C2H reassembly into caller buffers, keep-alive, the reconnect `Escalation` (`drivers/nvme/host/{tcp,fabrics}.c`) + `pure-nvme-tcp-model` (an NVMe/TCP target over in-memory streams, independent PDU framing); model-only |
| storage | `pure-ahci` | SATA AHCI host driver (`drivers/ata/{ahci,libahci,libata-core,libata-eh}.c`) + `pure-ahci-model` (HBA with a disk, NCQ, fault injection) |
| storage | `pure-ufs` | UFS host controller (UFSHCI 3.1/4.x): HCE, UIC/DME, legacy doorbell list and MCQ, UPIU codecs, query/descriptors/`fDeviceInit`, SCSI via `pure-scsi`, task management, `ufshcd_err_handler` as an `Escalation` (`drivers/ufs/core/{ufshcd,ufs-mcq}.c`, `ufshcd-pci.c`) + `pure-ufs-model` (UFSHCI + device with a LU0 RAM disk, MCQ) |
| storage | `pure-sdhci` | SD Host Controller (SDMA/ADMA2, Auto CMD12/23, Linux's recovery) with SD and eMMC card bring-up and block I/O (`drivers/mmc/host/sdhci{,-pci-core}.c`, `drivers/mmc/core/{core,sd,sd_ops,mmc,mmc_ops}.c`) + `pure-sdhci-model` (SD/SDHC/eMMC cards) |
| storage | `pure-usb-uas` | USB Attached SCSI over `pure-usb`: IU codecs, detection and quirks with the Bulk-Only fallback, streams at SuperSpeed, Read/Write Ready at high speed, task management (`drivers/usb/storage/{uas.c,uas-detect.h,unusual_uas.h}`); model in `pure-usb-model` |
| storage | `pure-megaraid-sas` | LSI/Broadcom MegaRAID SAS, one `Controller<X: Transport>` over both interfaces: MFI (xscale, ppc, gen2, skinny as chip-table rows; INIT and the reply queue, LD I/O and SCSI pass-through frames with 32/64-bit and IEEE SGLs) and Fusion (Thunderbolt, Invader, Ventura, Aero as generation rows; IOC INIT with RDPQ or contiguous reply queues, request descriptors (64-bit or Aero atomic), one reply queue per MSI-X vector, RAID context v1/v2, IEEE SGLs with chain frames, PD fast path, DCMDs by MFI pass-through); firmware state machine and doorbells, polled DCMDs with Linux's fallbacks, diagnostic resets, both OCR ladders as `Recovery` + `Escalation` (`drivers/scsi/megaraid/megaraid_sas_base.c`, `megaraid_sas_fusion.c`) + `pure-megaraid-sas-model` (gen2 MFI and Fusion firmware with boot states, diagnostic resets, QEMU-compatible mode, `pure-scsi-model` logical drives and system PDs) |
| storage | `pure-mpt3sas` | LSI/Broadcom MPT Fusion SAS 2.0/3.0 HBAs (SAS2004..SAS3916, MPI 2.0/2.5/2.6; `mpt3sas_pci_table` with per-id flags): IOC state machine, doorbell handshake (IOC Facts, Port Facts, IOC Init), message unit and diagnostic resets, request/reply descriptor queues over up to 32 MSI-X vectors (combined reply queue registers), SCSI IO with MPI or IEEE chained SGLs via `pure-scsi`, config pages (IOC 8, SAS IO Unit 0, SAS Device 0), events and SAS topology discovery with acks, task management and the abort → LUN → target → host reset ladder as `Recovery` + `Escalation` (`drivers/scsi/mpt3sas/`) + `pure-mpt3sas-model` (MPI 2.x IOC with a word-by-word handshake, diagnostic reset, reply queues, config pages, discovery and hot-plug events, `pure-scsi-model` end devices) |
| storage | `pure-smartpqi` | Microchip/Adaptec SmartRAID and SmartHBA over PQI (`pqi_pci_id_table`, 275 subsystems + wildcard): the SIS handshake into PQI mode (mailbox commands, base struct, driver scratch, revert to SIS), the admin queue pair, operational queue creation and deletion, a control queue group for BMIC/CISS discovery (REPORT LUNS formats 2 and 4, IDENTIFY CONTROLLER / PHYSICAL DEVICE), the configuration table with firmware feature negotiation, one queue group per MSI-X vector with RAID and AIO path IUs (spanned and chained SG lists) via `pure-scsi`, the error buffer, the event queue with acknowledgements, heartbeat lockup detection and LUN reset / abort as `Recovery` + `Escalation` (`drivers/scsi/smartpqi/`) + `pure-smartpqi-model` (SIS and PQI firmware, admin and operational queues, config table and heartbeat, events, `pure-scsi-model` volumes and AIO drives); model-only |
| net | `pure-intel-eth` | Family crate for e1000e/igb/igc: MDIC, EERD/EEWR, SW/FW semaphores, advanced descriptors, ITR, RSS, receive filters, statistics |
| net | `pure-e1000e` | Intel 82571/82574/ICH8–PCH gigabit Ethernet, chip behaviour as per-generation info rows (`drivers/net/ethernet/intel/e1000e/`) + `pure-e1000e-model` (82574L with PHY, EEPROM, frame injection) |
| net | `pure-igb` | Intel 82575/82576/82580/I350/I354/I210/I211 gigabit Ethernet (`drivers/net/ethernet/intel/igb/`) + `pure-igb-model` (82576 with IGP3 PHY, NVM, MSI-X) |
| net | `pure-igc` | Intel I225/I226 2.5GbE: GPY PHY with MMD access, flash NVM, link-debounce/L1.2/PTM errata, EEE, LTR, RSS, MSI-X (`drivers/net/ethernet/intel/igc/`) + `pure-igc-model`; model-only (QEMU has no igc) |
| net | `pure-ixgbe` | Intel 82599/X540/X550/X550EM 10GbE: per-generation reset and semaphores, EERD and firmware host-interface NVM with the three checksums, SFP+ identification over bit-banged I2C and the 82599 init sequence, `AUTOC` and clause-45 PHY link, RSS (128/512-entry), MSI-X `IVAR` (`drivers/net/ethernet/intel/ixgbe/`) + `pure-ixgbe-model`; model-only (QEMU has no ixgbe) |
| net | `pure-i40e` | Intel X710/XL710/XXV710/X722 40GbE: PF reset and global-reset handling, the Admin Queue (send/receive rings, indirect buffers, sync submit/poll, ARQ events), firmware version/capabilities, NVM through SRCTL or the AQ with the resource lock and checksum, the HMC (direct segment descriptors, packed LAN queue contexts), switch config and main VSI queue map, LAN rings with head write-back, MSI-X/legacy cause lists, link via AQ events (`drivers/net/ethernet/intel/i40e/`) + `pure-i40e-model` (XL710/X722 with a minimal firmware); model-only (QEMU has no i40e) |
| net | `pure-ice` | Intel E810/E822/E823/E825/E830 (E800): PF and core/global reset, the admin queue and mailbox (rings, indirect buffers, sync submit/poll + async wrapper, events, retry ladder), capabilities, NVM Shadow RAM, the DDP package (verified parser, signed and unsigned download order under the global config lock), Tx scheduler default topology and the VSI branch, PF VSI and MAC rules, packed Rx/Tx queue contexts, LAN rings, misc/queue MSI-X with `take_irq`, link events (`drivers/net/ethernet/intel/ice/`) + `pure-ice-model` (E810/E823/E830 with a minimal firmware); model-only (QEMU has no E800) |
| net | `pure-mlx5` | NVIDIA/Mellanox ConnectX-4+ core and Ethernet host side: big-endian init segment, command queue with mailbox chains (sync submit/poll, async exec), ENABLE_HCA/ISSI/SET_HCA_CAP/INIT_HCA, firmware pages from a caller pool (boot, init, run-time requests, reclaim), async and completion EQs, CQs, SQ/RQ pairs with TIS/TIR, LSO, receive steering (Linux's L2 table and traffic-type classifier as the NIC RX root) and RSS (RQT + Toeplitz TIRs), ACCESS_REG (host endianness, DTOR timeouts, PAOS, PMTU), health poll as an `Escalation` and Linux's firmware-reset recovery, teardown (`drivers/net/ethernet/mellanox/mlx5/core/`) + `pure-mlx5-model` (minimal firmware); model-only (QEMU has no ConnectX) |
| net | `pure-bnxt` | Broadcom NetXtreme-C/E (BCM573xx/574xx P3/P4, BCM575xx P5, BCM576xx P7): HWRM channel (window or short requests, DMA responses with valid byte, sync submit/poll under async exec, firmware statuses), VER_GET/FUNC_QCAPS/QCFG/RESOURCE_QCAPS/DRV_RGTR bring-up, ring reservation and RING_ALLOC (TX, RX, aggregation, completion, NQ; ring groups before P5; page tables), every doorbell format (legacy keys, P5 64-bit, P7 epoch/toggle), TX short/long BDs, RX with aggregation buffers, completion rings and NQs by valid bit, VNIC + L2 filter + RX mask, link events, firmware health watchdog as an `Escalation` and Linux's reset ladder (`drivers/net/ethernet/broadcom/bnxt/`) + `pure-bnxt-model` (minimal HWRM firmware); model-only (QEMU has no NetXtreme) |
| net | `pure-tg3` | Broadcom Tigon3 (BCM5705/5750/5755/5761/5784/5717/5719/5720/57765/5762): chip revision and the family flag ladder as per-ASIC info rows, bootcode handshake, chip reset quirks, NVRAM, APE locks and driver state, copper PHY with EEE, tagged status block, host send ring, standard + return rings, TSO/checksum BD encodings, statistics (`drivers/net/ethernet/broadcom/tg3.c`) + `pure-tg3-model` (BCM5720/5761/5751); model-only (QEMU has no Tigon3) |
| net | `pure-r8169` | Realtek RTL8169/8168/8101/8125/8126/8127 Ethernet, chip behaviour as per-version info rows (`drivers/net/ethernet/realtek/r8169*`) + `pure-r8169-model` (RTL8168h/RTL8125B/RTL8169SC); model-only |
| net | `pure-usb-ncm` | CDC-NCM over `pure-usb`: NTB16/NTB32 framing, parameter negotiation, allocation-free tx aggregation, zero-copy rx parsing (`drivers/net/usb/cdc_ncm.c`, parts of `cdc_ether.c`/`usbnet.c`); model in `pure-usb-model`, model-only |
| usb | `pure-xhci` | xHCI host controller; feature `usb` implements `usb::HostController` (`XhciHost`) (`drivers/usb/host/xhci*.c`) + `pure-xhci-model` (xHC with root hub and virtual devices) |
| usb | `pure-dwc3` | Synopsys DesignWare USB3 DRD (DWC_usb3/31/32): core bring-up, event buffer, dual-role switch handing the xHCI window to the caller, gadget mode (endpoint commands, TRB rings, ep0 SETUP/DATA/STATUS machine, halts, dequeue), `dwc3-pci`/`dwc3-haps` glue tables (`drivers/usb/dwc3/{core,gadget,ep0,drd,host,dwc3-pci}.c`) + `pure-dwc3-model` (core with event buffer, endpoint commands, TRB processing, a virtual host on the cable, the xHCI model in its window) |
| usb | `pure-thunderbolt` | Thunderbolt/USB4 host: NHI DMA rings with interrupt mapping and throttling, the control channel (CRC-32C frames, sync submit/poll, Linux's retries, plug events and notifications acknowledged), router and adapter configuration space, USB4 router operations and buffer allocation, paths and PCIe/USB3 tunnels with credits and USB3 bandwidth, the software connection manager with hot plug (`drivers/thunderbolt/{nhi,pci,ctl,switch,usb4,cap,path,tunnel,tb}.c`) + `pure-thunderbolt-model` (NHI and a tree of USB4 routers); model-only |
| bluetooth | `pure-btusb` | Bluetooth USB transport over `pure-usb` and `pure-bt-hci`: `btusb_table`/`quirks_table` (408 rows), endpoint and SCO altsetting policy, event/ACL reassembly, CSR-clone and BCM92035 setup (`drivers/bluetooth/btusb_main.c`) + `pure-btusb-model`; model-only |
| sound | `pure-hda` | Intel HD Audio controller and codecs with the scoped generic parser; sync verb submit/poll, `Escalation` command-mode ladder (`sound/hda/{core,common,controllers/intel.c,codecs/generic.c}`) + `pure-hda-model` (controller, virtual codec, stream DMA) |
| sound | `pure-usb-audio` | USB Audio Class 1/2 over `pure-usb`: class descriptors, format/rate selection, the UAC2 clock walk, isochronous sizing with feedback (`sound/usb/{card,stream,format,clock,endpoint,pcm,quirks}.c`); model in `pure-usb-model` |
| media | `pure-uvc` | USB Video Class 1.0/1.1/1.5 over `pure-usb`: VC/VS descriptor parsing and the chain scan, `uvc_ids` (86 rows) and `uvc_ctrls` (43 rows) tables, probe/commit negotiation with Linux's fix-ups, altsetting selection, isochronous and bulk payload reassembly into caller frame buffers, controls, the status endpoint (`drivers/media/usb/uvc/`) + `pure-uvc-model` (camera with YUYV/NV12/MJPEG/H.264); model-only (QEMU has no UVC device) |
| sound | `pure-sof` | Sound Open Firmware host side for Intel cAVS 1.5–2.5 / ACE 1.0–3.0 DSPs: chip rows, core power/reset/stall, ROM handshake and HD Audio code-loader download, `FW_READY`, IPC3 and IPC4 channels (sync submit/poll + `async` wrapper), D0i3, firmware image parsing (`XMan`, Reef, `$AE1`/`$AM1`), panic/oops decode → `Escalation` (`sound/soc/sof/{ipc3,ipc4,loader,core}*.c`, `sound/soc/sof/intel/{hda-dsp,hda-loader,hda-ipc,hda-stream,hda-ctrl,cnl,mtl,lnl}.c`) + `pure-sof-model` (DSP, ROM, minimal IPC3/IPC4 firmware) |
| display | `pure-bochs` | Bochs/QEMU DISPI display over the MMIO BAR or I/O ports: mode set, byte order, panning, blanking, EDID (`drivers/gpu/drm/tiny/bochs.c`) + `pure-bochs-model` |
| display | `pure-simplefb` | Firmware framebuffer: `screen_info`/EFI GOP/`simple-framebuffer` validation, formats, BAR relocation (`simplefb.c`, `sysfb/{simpledrm,efidrm}.c`, `firmware/sysfb*.c`) + `pure-simplefb-model` |
| virtio | `pure-virtio` | virtio PCI (modern/legacy) and MMIO transports, split/packed virtqueues; device classes as features: net, blk, scsi, console, rng, input, gpu (2D), balloon (`drivers/virtio/`, `virtio_{net,blk,scsi,console}.c`, `virtio-rng.c`, `drm/virtio/`) + `pure-virtio-model` |
| input | `pure-i8042` | i8042 controller, PS/2 protocol, AT keyboard, PS/2 mice (`drivers/input/serio/{i8042,libps2}.c`, `keyboard/atkbd.c`, `mouse/psmouse-base.c`) + `pure-i8042-model` |
| input | `pure-i2c-hid` | HID over I2C over any `i2c::I2c` adapter: descriptors, reset handshake, reports, power, quirks (`drivers/hid/i2c-hid/i2c-hid-core.c`) + `pure-i2c-hid-model`; model-only |
| i2c | `pure-i2c-designware` | Synopsys DesignWare I2C master: timing math, FIFO transfers, abort decoding, SDA recovery, the dw PCI table and platform (`platdrv`) configuration; an Intel LPSS function composes with `pure-intel-lpss` (`drivers/i2c/busses/i2c-designware-*.c`) + `pure-i2c-designware-model`; model-only |
| i2c | `pure-i2c-i801` | Intel ICH/PCH SMBus host: every transaction type, block buffer and byte-by-byte, PEC, kill, Host Notify (`drivers/i2c/busses/i2c-i801.c`) + `pure-i2c-i801-model` (ICH9 SMBus with SPD EEPROMs) |
| spi | `pure-intel-spi` | Intel PCH/PCU SPI flash controller: hardware and software sequencers, flash descriptor, regions, access permissions, protected ranges, BIOS write protection, the flash through `pure-spi-nor` (`drivers/spi/spi-intel{,-pci}.c`) + `pure-intel-spi-model`; model-only |
| platform | `pure-intel-lpss` | Intel LPSS glue for the I2C/UART/SPI functions: identification, reset and remap, the fractional clock divider, LTR, SSP DMA glue, suspend context, the PCI and ACPI tables; hands the host controller window to its own driver (`drivers/mfd/intel-lpss{,-pci,-acpi}.c`) + `pure-intel-lpss-model`; model-only |
| serial | `pure-uart8250` | 8250/16550-family UART: autoconfig, startup, termios, FIFO data path (`drivers/tty/serial/8250/8250_port.c`, `8250_pci.c` class rows) + `pure-uart8250-model` |
| serial | `pure-pl011` | Arm PrimeCell PL011 UART with the ST, NVIDIA and SBSA variants (`drivers/tty/serial/amba-pl011.c`) + `pure-pl011-model` |
| timer | `pure-pit` | Intel 8253/8254 PIT: clockevent, clocksource latch, TSC-calibration arithmetic (`drivers/clocksource/i8253.c`, `arch/x86/kernel/{i8253,tsc}.c`) + `pure-pit-model` |
| timer | `pure-hpet` | IA-PC HPET: enable/validate, counter, clockevent comparators, FSB/MSI route (`arch/x86/kernel/hpet.c`) + `pure-hpet-model` |
| timer | `pure-arm-timer` | Arm generic timer: rate, counter width, one-shot clockevent, event stream, errata table (`drivers/clocksource/arm_arch_timer.c`) + `pure-arm-timer-model` |
| irq | `pure-apic` | x86 local APIC (xAPIC MMIO, x2APIC MSRs behind a caller trait), its timer and IPIs, and the I/O APIC (`arch/x86/kernel/apic/{apic,io_apic,ipi,x2apic_*}.c`) + `pure-apic-model` |
| irq | `pure-gic` | Arm GICv3 (distributor, redistributors, system-register CPU interface behind a caller trait) and GICv2 (`drivers/irqchip/irq-gic{-v3,,-common}.c`) + `pure-gic-model` |
| rtc | `pure-rtc-cmos` | MC146818 RTC + CMOS NVRAM: update-safe time read/set, alarms, interrupts, NVRAM, calendar from `pure-rtc` (`drivers/rtc/{rtc-cmos,rtc-mc146818-lib}.c`) + `pure-rtc-cmos-model` |
| rtc | `pure-pl031` | Arm PrimeCell PL031 RTC with the ST variants, calendar from `pure-rtc` (`drivers/rtc/rtc-pl031.c`) + `pure-pl031-model` |
| security | `pure-tpm` | TPM 2.0 over TIS (FIFO) and CRB: localities, burst-count transfers, cancel/idle, startup, self test, PCRs, GetRandom (`drivers/char/tpm/{tpm_tis_core,tpm_crb,tpm2-cmd,tpm-interface}.c`) + `pure-tpm-model` |
| bmc | `pure-ipmi` | IPMI KCS and BT system interfaces: state machines stepped by `step(now)`, recovery, Get Device ID / BT capabilities, BCD via `pure-rtc` (`drivers/char/ipmi/{ipmi_kcs_sm,ipmi_bt_sm,ipmi_si_intf}.c`) + `pure-ipmi-model` |
| misc | `pure-mei` | Intel MEI (HECI) host transport: ME circular buffers, reset/ready handshake, HBM version/enumeration/connect/flow control, fragmentation, fixed-address clients, D0i3, PCI table and SKU quirks (`drivers/misc/mei/{hw-me,hbm,client,interrupt,init,pci-me}.c`) + `pure-mei-model` |
| iommu | `pure-amd-iommu` | AMD-Vi DMA remapping, host (v1) translation: the ACPI IVRS table, EFR and PCI capability decode with Linux's CPU errata, device table entries written in Linux's half order, the command buffer (`COMPLETION_WAIT` store, DTE/pages/IOTLB/all invalidations; sync submit/poll) and event log, AMD v1 page tables in caller pages with every page size (next-level-7 encoding) and all-or-nothing map/unmap returning `Flush` values under Linux's `NpCache` rules (`drivers/iommu/amd/{init,iommu}.c`, `generic_pt/fmt/amdv1.h`) + `pure-amd-iommu-model` (IOMMU with DTE cache and IOTLB, v1 walker, command buffer, event log, faults) |
| iommu | `pure-intel-iommu` | Intel VT-d DMA remapping, legacy mode: root/context tables, second-level page tables in caller pages with all-or-nothing map/unmap, register and queued invalidation (sync submit/poll) under Linux's caching-mode rules as returned `Flush` values, fault records, the ACPI DMAR table (`drivers/iommu/intel/{iommu,dmar,cache}.c`) + `pure-intel-iommu-model` (unit with context cache and IOTLB, CM, QI, faults) |
| iommu | `pure-smmu-v3` | Arm SMMUv3: ID decode with Linux's errata and options, bring-up and disable, command queue (sync submit/poll, `CMD_SYNC`, error skip) and event queue as values, linear and two-level stream tables, hitless STE/CD updates, stage-1 LPAE page tables in caller pages with all-or-nothing map/unmap returning `Flush` values, range TLBI, GERROR (`drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c`, `io-pgtable-arm.c`) + `pure-smmu-v3-model` (SMMU with STE/CD/TLB/walk caches, stage-1 walker, event queue, faults) |
| wireless | `pure-mt76` | MediaTek connac2 PCIe WiFi transport (MT7921/7922/7920/7902; MT7915/7916 as rows): WFDMA descriptor rings, chip address remap, power ownership, subsystem and WPDMA resets, MCU command channel (sync submit/poll, sequence matching), ROM patch and RAM firmware download, interrupts, core dump and recovery ladder (`drivers/net/wireless/mediatek/mt76/{dma,mcu,mt76_connac_mcu,mt792x_dma,mt792x_core}.c`, `mt7921/pci*.c`) + `pure-mt76-model` (WFDMA, minimal MCU firmware, rx/tx echo, faults) |
| wireless | `pure-ath11k` | Qualcomm ath11k/ath12k PCIe transport (QCA6390, WCN6855, QCA2066, QCA6698AQ, QCN9074; WCN7850, QCN9274 as rows): per-chip table, BAR window, PCIe software reset, firmware boot over `pure-mhi`, QRTR/QMI to `FW_READY`, Copy Engines over HAL SRNGs, HTC credits and handshake, WMI framing, crash → RDDM dump → restart (`drivers/net/wireless/ath/ath11k/{pci,pcic,mhi,ce,hal,htc,wmi,qmi,hw,core}.c`, `ath12k/wifi7/{pci,hw,ce,mhi}.c`) + `pure-ath11k-model` (window, MHI engine, WLFW QMI firmware, CE engine, HTC/WMI target, faults) |
| wireless | `pure-iwlwifi` | Intel Wi-Fi PCIe transport (7000 to Bz/Sc as family rows; 22000, AX210 and Bz boot): PCI table, NIC ownership and power-up, firmware TLV parsing, context-info v1/v2 + IML self-load, alive, host command queue (sync submit/poll, sequence matching), multi-queue RX ring, gen2 TX queues and allocation, MSI-X/ICT cause decode, error tables → restart escalation (`drivers/net/wireless/intel/iwlwifi/{pcie/*,iwl-trans,iwl-drv,fw/dump}.c`) + `pure-iwlwifi-model` (CSR/periphery/SRAM, ROM self-load, minimal firmware, rx/tx echo, faults) |
| wireless | `pure-rtw89` | Realtek rtw89 PCIe WiFi transport (RTL8852BE, RTL8852AE, RTL8851BE; RTL8852CE, RTL8922AE as rows): chip rows, power-on/off as `Op` tables (Linux's `pwr_on_seq` and `pwr_on_func` forms), download-mode DLE/HFC, PCIe pre-init, TX/RX buffer-descriptor rings with WD pages, release reports and the FWCMD multi-tag window (Kani `wp`/`rp` math), firmware file (container, header v0/v1, sections, security trailers) and download, H2C/C2H channel (sync submit + done-ack matching), register mailbox, interrupts, SER as a state machine with `Escalation` (`drivers/net/wireless/realtek/rtw89/{pci,mac,fw,ser,core}.c`, `rtw8852a/b/c.c`, `rtw8851b.c`, `rtw8922a.c`) + `pure-rtw89-model` (power/XTAL/MDIO, DLE, WCPU download, DMA engine with rx/tx echo and RPQ reports, minimal firmware: acks, echo, mailbox, SER handshake; faults) |

### Harness (`harness/`): bare-metal embedders and QEMU scenarios

| Crate | Role |
|-------|------|
| `hal-baremetal` | Caller-side reference: volatile MMIO, coherent DMA, a busy-wait and a polling (`Deadline`) Hal, with their `Send`/`Sync` arguments. Where the `unsafe` lives |
| `qemu-scenarios` | The QEMU scenarios (one file per driver, behind features), their runner, PCI bring-up through `pure-pci`, the consoles, the executor-free `concurrent_bring_up`; shared by both boot crates |
| `boot-qemu` | Bare-metal aarch64 (`virt`) image running the drivers against QEMU's devices |
| `boot-qemu-x86` | Bare-metal x86_64 (`q35`) image running the drivers against QEMU's devices |

## Getting started

```sh
direnv allow                 # or: nix-shell -A shell
scripts/check.sh --fast -p nvme   # one crate and its model: fmt, deps, clippy, tests, targets
scripts/check.sh             # full gate: + docs and Kani for every no_std crate
scripts/qemu-run.sh          # aarch64 scenarios; scripts/qemu-run-x86.sh for x86_64
scripts/asm-check.sh         # proves a doorbell write is one store
```

Kani proofs: `scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>`.

## What "verified" means here

Every pure function has a property test against an executable model and,
where its inputs are bounded, a Kani proof that is actually run. Every driver
is exercised end to end against a device model derived from the spec with
fault injection, its traces are audited for missing fences and cache
maintenance, and its bring-up is swept for surprise removal at every
register access; it also runs against QEMU's device models on bare metal
where QEMU has one. The tiers are defined in `ARCHITECTURE.md`; each
driver's README says which tier each component reaches.

## What "fast" means here

The abstractions are generic parameters, so after monomorphisation a driver's
MMIO write *is* the caller's volatile store, and observation compiles to
nothing unless the caller asks for it. `scripts/asm-check.sh` asserts it:

```text
probes::doorbell_write:          ; Window<VolatileMmio> + Reg::at(queue, 8)
    mov  rax, [rdi]
    add  rax, [rdi + 16]
    mov  dword ptr [rax + 8*rsi + 4096], edx
    ret
```
