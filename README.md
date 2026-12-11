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

### Subsystems (`subsys/`): cores other drivers plug into

| Crate | Role |
|-------|------|
| `pure-pci` | PCI/PCIe core: ECAM, enumeration and bus numbering, BAR and bridge-window sizing, resource assignment, capabilities, MSI/MSI-X, PM, FLR, AER, native hotplug, ASPM/L1SS, DPC, PTM/ACS/ARI, SR-IOV (`drivers/pci/{probe,setup-bus,setup-res,pci,access,iov,quirks}.c`, `msi/msi.c`, `pcie/{aer,aspm,dpc,ptm}.c`, `hotplug/pciehp_*.c`) + `pure-pci-model` (routed PCIe hierarchy behind ECAM with slots, AER, DPC) |
| `pure-usb` | USB core over a `HostController` trait: Linux's tolerant descriptor parser, hub driver and `PortMachine`, enumeration, quirks, LPM, streams and isochronous transfers, lossless `Backpressure` polling; features `hid` (boot keyboard/mouse over `pure-hid`) and `storage` (Bulk-Only over `pure-scsi`) (`drivers/usb/core/{hub,message,config,quirks,generic}.c`, `hid/usbhid/usb{kbd,mouse}.c`, `usb/storage/transport.c`) + `pure-usb-model` (HCD-level bus with hubs, keyboards, disks, UAS, NCM and audio devices) |
| `pure-i2c` | I2C/SMBus core: messages, `I2C_FUNC_*`, SMBus protocols and data, the `I2c`/`Smbus` adapter traits, `i2c_smbus_*` client helpers, PEC, SMBus-over-I2C emulation (`include/linux/i2c.h`, `i2c-core-smbus.c`) + `pure-i2c-model` (event-level targets, SMBus EEPROM, ideal adapter) |
| `pure-bt-hci` | Bluetooth HCI host core: command/event/ACL/SCO/ISO codecs, command and buffer credits, `Control`/`Data` split fed by a sync `Demux`, the `hci_init1..4_sync` bring-up with `HCI_QUIRK_*`, inquiry, LE scan, (LE) connections over a `Transport` trait (`net/bluetooth/hci_{core,sync,event}.c`) + `pure-bt-hci-model` (software controller with peers and fault injection) |

### Drivers (`drivers/<class>/<dev>/`)

| Class | Crate | Role |
|-------|-------|------|
| storage | `pure-nvme` | NVMe PCIe host driver with sync admin submit/poll under the async wrapper (`drivers/nvme/host/{pci,core}.c`) + `pure-nvme-model` |
| storage | `pure-ahci` | SATA AHCI host driver (`drivers/ata/{ahci,libahci,libata-core,libata-eh}.c`) + `pure-ahci-model` (HBA with a disk, NCQ, fault injection) |
| storage | `pure-ufs` | UFS host controller (UFSHCI 3.1/4.x): HCE, UIC/DME, legacy doorbell list and MCQ, UPIU codecs, query/descriptors/`fDeviceInit`, SCSI via `pure-scsi`, task management, `ufshcd_err_handler` as an `Escalation` (`drivers/ufs/core/{ufshcd,ufs-mcq}.c`, `ufshcd-pci.c`) + `pure-ufs-model` (UFSHCI + device with a LU0 RAM disk, MCQ) |
| storage | `pure-sdhci` | SD Host Controller (SDMA/ADMA2, Auto CMD12/23, Linux's recovery) with SD and eMMC card bring-up and block I/O (`drivers/mmc/host/sdhci{,-pci-core}.c`, `drivers/mmc/core/{core,sd,sd_ops,mmc,mmc_ops}.c`) + `pure-sdhci-model` (SD/SDHC/eMMC cards) |
| storage | `pure-usb-uas` | USB Attached SCSI over `pure-usb`: IU codecs, detection and quirks with the Bulk-Only fallback, streams at SuperSpeed, Read/Write Ready at high speed, task management (`drivers/usb/storage/{uas.c,uas-detect.h,unusual_uas.h}`); model in `pure-usb-model` |
| storage | `pure-megaraid-sas` | LSI/Broadcom MegaRAID SAS, MFI interface (xscale, ppc, gen2, skinny as chip-table rows): firmware state machine and doorbells, INIT and the reply queue, polled DCMDs (controller info, PD/LD lists with Linux's fallbacks), LD I/O and SCSI pass-through frames with 32/64-bit and IEEE SGLs via `pure-scsi`, diagnostic adapter reset, `megasas_wait_for_outstanding()` as an `Escalation` ladder (`drivers/scsi/megaraid/megaraid_sas_base.c`) + `pure-megaraid-sas-model` (gen2 MFI firmware with boot states, diagnostic reset, QEMU-compatible mode, `pure-scsi-model` logical drives and system PDs) |
| net | `pure-intel-eth` | Family crate for e1000e/igb/igc: MDIC, EERD/EEWR, SW/FW semaphores, advanced descriptors, ITR, RSS, receive filters, statistics |
| net | `pure-e1000e` | Intel 82571/82574/ICH8–PCH gigabit Ethernet, chip behaviour as per-generation info rows (`drivers/net/ethernet/intel/e1000e/`) + `pure-e1000e-model` (82574L with PHY, EEPROM, frame injection) |
| net | `pure-igb` | Intel 82575/82576/82580/I350/I354/I210/I211 gigabit Ethernet (`drivers/net/ethernet/intel/igb/`) + `pure-igb-model` (82576 with IGP3 PHY, NVM, MSI-X) |
| net | `pure-igc` | Intel I225/I226 2.5GbE: GPY PHY with MMD access, flash NVM, link-debounce/L1.2/PTM errata, EEE, LTR, RSS, MSI-X (`drivers/net/ethernet/intel/igc/`) + `pure-igc-model`; model-only (QEMU has no igc) |
| net | `pure-ixgbe` | Intel 82599/X540/X550/X550EM 10GbE: per-generation reset and semaphores, EERD and firmware host-interface NVM with the three checksums, SFP+ identification over bit-banged I2C and the 82599 init sequence, `AUTOC` and clause-45 PHY link, RSS (128/512-entry), MSI-X `IVAR` (`drivers/net/ethernet/intel/ixgbe/`) + `pure-ixgbe-model`; model-only (QEMU has no ixgbe) |
| net | `pure-r8169` | Realtek RTL8169/8168/8101/8125/8126/8127 Ethernet, chip behaviour as per-version info rows (`drivers/net/ethernet/realtek/r8169*`) + `pure-r8169-model` (RTL8168h/RTL8125B/RTL8169SC); model-only |
| net | `pure-usb-ncm` | CDC-NCM over `pure-usb`: NTB16/NTB32 framing, parameter negotiation, allocation-free tx aggregation, zero-copy rx parsing (`drivers/net/usb/cdc_ncm.c`, parts of `cdc_ether.c`/`usbnet.c`); model in `pure-usb-model`, model-only |
| usb | `pure-xhci` | xHCI host controller; feature `usb` implements `usb::HostController` (`XhciHost`) (`drivers/usb/host/xhci*.c`) + `pure-xhci-model` (xHC with root hub and virtual devices) |
| bluetooth | `pure-btusb` | Bluetooth USB transport over `pure-usb` and `pure-bt-hci`: `btusb_table`/`quirks_table` (408 rows), endpoint and SCO altsetting policy, event/ACL reassembly, CSR-clone and BCM92035 setup (`drivers/bluetooth/btusb_main.c`) + `pure-btusb-model`; model-only |
| sound | `pure-hda` | Intel HD Audio controller and codecs with the scoped generic parser; sync verb submit/poll, `Escalation` command-mode ladder (`sound/hda/{core,common,controllers/intel.c,codecs/generic.c}`) + `pure-hda-model` (controller, virtual codec, stream DMA) |
| sound | `pure-usb-audio` | USB Audio Class 1/2 over `pure-usb`: class descriptors, format/rate selection, the UAC2 clock walk, isochronous sizing with feedback (`sound/usb/{card,stream,format,clock,endpoint,pcm,quirks}.c`); model in `pure-usb-model` |
| display | `pure-bochs` | Bochs/QEMU DISPI display over the MMIO BAR or I/O ports: mode set, byte order, panning, blanking, EDID (`drivers/gpu/drm/tiny/bochs.c`) + `pure-bochs-model` |
| display | `pure-simplefb` | Firmware framebuffer: `screen_info`/EFI GOP/`simple-framebuffer` validation, formats, BAR relocation (`simplefb.c`, `sysfb/{simpledrm,efidrm}.c`, `firmware/sysfb*.c`) + `pure-simplefb-model` |
| virtio | `pure-virtio` | virtio PCI (modern/legacy) and MMIO transports, split/packed virtqueues; device classes as features: net, blk, scsi, console, rng, input, gpu (2D), balloon (`drivers/virtio/`, `virtio_{net,blk,scsi,console}.c`, `virtio-rng.c`, `drm/virtio/`) + `pure-virtio-model` |
| input | `pure-i8042` | i8042 controller, PS/2 protocol, AT keyboard, PS/2 mice (`drivers/input/serio/{i8042,libps2}.c`, `keyboard/atkbd.c`, `mouse/psmouse-base.c`) + `pure-i8042-model` |
| input | `pure-i2c-hid` | HID over I2C over any `i2c::I2c` adapter: descriptors, reset handshake, reports, power, quirks (`drivers/hid/i2c-hid/i2c-hid-core.c`) + `pure-i2c-hid-model`; model-only |
| i2c | `pure-i2c-designware` | Synopsys DesignWare I2C master: timing math, FIFO transfers, abort decoding, SDA recovery, dw PCI and Intel LPSS tables (`drivers/i2c/busses/i2c-designware-*.c`, `drivers/mfd/intel-lpss-pci.c`) + `pure-i2c-designware-model`; model-only |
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
| iommu | `pure-intel-iommu` | Intel VT-d DMA remapping, legacy mode: root/context tables, second-level page tables in caller pages with all-or-nothing map/unmap, register and queued invalidation (sync submit/poll) under Linux's caching-mode rules as returned `Flush` values, fault records, the ACPI DMAR table (`drivers/iommu/intel/{iommu,dmar,cache}.c`) + `pure-intel-iommu-model` (unit with context cache and IOTLB, CM, QI, faults) |
| iommu | `pure-smmu-v3` | Arm SMMUv3: ID decode with Linux's errata and options, bring-up and disable, command queue (sync submit/poll, `CMD_SYNC`, error skip) and event queue as values, linear and two-level stream tables, hitless STE/CD updates, stage-1 LPAE page tables in caller pages with all-or-nothing map/unmap returning `Flush` values, range TLBI, GERROR (`drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c`, `io-pgtable-arm.c`) + `pure-smmu-v3-model` (SMMU with STE/CD/TLB/walk caches, stage-1 walker, event queue, faults) |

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
