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

Directories group crates by layer (`docs/cohesion-pass-4.md` D1–D3), drivers
by device class, and each model sits in `model/` inside its crate. Every
crate declares its layer in `[package.metadata.drivers] role`; packages keep
the `pure-` prefix, code names the bare lib (`use hw::..`, `use nvme::..`).

### Base (`base/`): effect traits, verified primitives, the simulator

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `pure-hw`          | The boundary: `Mmio`, `DmaBuffer`, `Clock`/`Sleep`/`Barrier`/`Diag` (`Hal`), `PciConfig` + capability walks + `PciKey`, typed registers and `regs!` maps, verified ring math, `DescRing` and `TagSet`, labelled `wait::{until, field, bit}` with `Bound`, `errors!`, `Event`s and lifecycle stages, `exec::Task`, `Segment`, `ByteSource`, `flags!`, `NopHal`. `no_std`, no deps, no unsafe |
| `pure-probe`       | Observation without driver code: `Traced`/`TracedDma`/`TracedHal` adapters into a `Sink` (`CellRing`, `LogSink`), fence and sync auditors, `regs!`-map decoding, metrics, `query` scans, `Faulty`/`FaultyHal` fault injection. `no_std`, no alloc, no unsafe |
| `pure-sim`         | Deterministic simulator: virtual clock, bus memory, device-model trait (interrupt line and MSI-X vectors), dword register shim, PCI configuration bytes, every access, fence, DMA access and sync recorded as `probe` records |

### Spec (`spec/`): pure codecs of one external specification

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `pure-scsi`        | SCSI CDB, sense, INQUIRY, READ CAPACITY, MODE SENSE codecs (`scsi_common.c`, `sd.c`), shared by virtio-scsi, USB BOT and UAS + `pure-scsi-model` (a SCSI disk target: unit attention, sense, fault injection, for the transport models) |
| `pure-fb`          | Framebuffer primitives shared by display drivers: DRM fourccs and format info, Linux's pixel conversions, clip rects and damage, fill/copy/1-bit glyph/damage blit with conversion, EDID decoding (`drm_fourcc.c`, `drm_format_helper.c`, `drm_rect.c`, `drm_edid.c`, fbdev `cfb*.c`) |
| `pure-hid`         | HID class codecs shared by every HID transport: report-descriptor items and report sizes, report types, class requests, the HID descriptor, usage pages, boot keyboard/mouse reports (HID 1.11, `hid-core.c` sizing, `usbkbd.c`/`usbmouse.c`) |
| `pure-rtc`         | Real-time-clock vocabulary shared by RTC drivers: `RtcTime`, seconds ↔ date and time of day over the proleptic Gregorian calendar (years 0..9999 and beyond), leap years, month/year days, weekday, BCD (`drivers/rtc/lib.c`, `include/linux/bcd.h`) |

### Subsystems (`subsys/`): cores other drivers plug into

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `pure-pci`         | PCI/PCIe core: ECAM, enumeration and bus numbering, BAR sizing, bridge window sizing and resource assignment, capabilities, MSI/MSI-X, PM, FLR, AER, native hotplug, ASPM/L1SS, DPC, PTM/ACS/ARI, SR-IOV (`drivers/pci/{probe,setup-bus,setup-res,pci,access,iov,quirks}.c`, `msi/msi.c`, `pcie/{aer,aspm,dpc,ptm}.c`, `hotplug/pciehp_*.c`) + `pure-pci-model` (routed PCIe hierarchy behind ECAM with slots, AER, DPC) |
| `pure-usb`         | USB core (hub driver, enumeration, Linux's tolerant config parser, quirks, LPM) + HID boot keyboard/mouse and Bulk-Only mass storage (SCSI via `pure-scsi`) over a `HostController` with streams and isochronous transfers; `xhci` feature binds it to `pure-xhci` (`drivers/usb/core/{hub,message,config,quirks,generic}.c`, `hid/usbhid/usbkbd.c`, `usb/storage/transport.c`) + `pure-usb-model` (HCD-level bus with hubs, keyboards, disks) |
| `pure-i2c`         | I2C/SMBus core: messages, `I2C_FUNC_*`, SMBus protocols and data, the `I2c`/`Smbus` adapter traits, `i2c_smbus_*` client helpers, PEC, SMBus-over-I2C emulation (`include/linux/i2c.h`, `drivers/i2c/i2c-core-smbus.c`) + `pure-i2c-model` (event-level targets, SMBus EEPROM, ideal adapter) |
| `pure-bt-hci`      | Bluetooth HCI host core: command/event/ACL/SCO/ISO codecs, command credits and ACL/LE/SCO/ISO buffer credits with Number Of Completed Packets, the `hci_init1..4_sync` bring-up with `HCI_QUIRK_*` deviations, inquiry, LE scan, (LE) connection create/disconnect over a `Transport` trait (`net/bluetooth/hci_{core,sync,event}.c`) + `pure-bt-hci-model` (software controller with peers and fault injection); model-only |

### Drivers (`drivers/<class>/<dev>/`)

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `pure-nvme`        | NVMe PCIe host driver (`drivers/nvme/host/pci.c`, `core.c`)      |
| `pure-nvme-model`  | Software NVMe controller for tests, fuzzing, wasm demo           |
| `pure-ahci`        | SATA AHCI host driver (`drivers/ata/{ahci,libahci,libata-core,libata-eh}.c`) |
| `pure-ahci-model`  | Software HBA with a disk model, NCQ, fault injection             |
| `pure-ufs`         | UFS host controller (UFSHCI 3.1/4.x): HCE, UIC/DME (link startup, hibernate, power mode), legacy doorbell list and MCQ queues, UPIU codecs, NOP/query/descriptors/`fDeviceInit`, SCSI via `pure-scsi`, task management, `ufshcd_err_handler` as one async fn, `ufshcd_pci_tbl` (`drivers/ufs/core/{ufshcd,ufs-mcq}.c`, `drivers/ufs/host/ufshcd-pci.c`, `include/ufs/*.h`) + `pure-ufs-model` (UFSHCI + UFS device with a LU0 RAM disk, MCQ, fault injection); QEMU `ufs` legacy and `mcq=on` scenarios |
| `pure-sdhci`       | SD Host Controller (SDMA/ADMA2, Auto CMD12/23, Linux's recovery) with SD and eMMC card bring-up and block I/O (`drivers/mmc/host/sdhci{,-pci-core}.c`, `drivers/mmc/core/{core,sd,sd_ops,mmc,mmc_ops}.c`) + `pure-sdhci-model` (byte-lane SDHCI with SD/SDHC/eMMC cards) |
| `pure-usb-uas`     | USB Attached SCSI over `pure-usb`: IU codecs, UAS detection and quirks with the Bulk-Only fallback, stream-tagged commands at SuperSpeed and Read/Write Ready operation at high speed, task management, abort/reset/disconnect (`drivers/usb/storage/{uas.c,uas-detect.h,unusual_uas.h}`, `include/linux/usb/uas.h`); model in `pure-usb-model::uas`, QEMU `usb-uas` scenario |
| `pure-e1000e`      | Intel gigabit Ethernet driver (`drivers/net/ethernet/intel/e1000e/`) |
| `pure-e1000e-model`| Software 82574L with PHY, EEPROM and frame injection             |
| `pure-igb`         | Intel 82575/82576/82580/I350/I354/I210/I211 gigabit Ethernet driver (`drivers/net/ethernet/intel/igb/`) + `pure-igb-model` (software 82576 with IGP3 PHY, NVM, MSI-X and frame injection) |
| `pure-igc`         | Intel I225/I226 2.5GbE driver: GPY PHY with MMD access and 2.5G autoneg, flash NVM, semaphore/link-debounce/L1.2/PTM errata, EEE and LTR, RSS, MSI-X, stats (`drivers/net/ethernet/intel/igc/`); model-only (QEMU has no igc) + `pure-igc-model` (software I225 with GPY PHY, link partner, flash, RSS) |
| `pure-r8169`       | Realtek RTL8169/8168/8101/8125/8126/8127 Ethernet driver (`drivers/net/ethernet/realtek/r8169*`); model-tested only (no QEMU device) + `pure-r8169-model` (software RTL8168h / RTL8125B / RTL8169SC) |
| `pure-usb-ncm`     | CDC-NCM host driver over `pure-usb`: NTB16/NTB32 framing, Linux's parameter negotiation, an allocation-free tx aggregator and zero-copy rx parser, link notifications (`drivers/net/usb/cdc_ncm.c`, parts of `cdc_ether.c`/`usbnet.c`); model-only (QEMU has no NCM device), model in `pure-usb-model::ncm` |
| `pure-xhci`        | xHCI USB3 host controller driver (`drivers/usb/host/xhci*.c`)    |
| `pure-xhci-model`  | Software xHC with root hub and virtual USB devices               |
| `pure-hda`         | Intel HD Audio controller + codec driver with the scoped generic parser (`sound/hda/{core,common,controllers/intel.c,codecs/generic.c}`) |
| `pure-hda-model`   | Software HDA controller with a virtual codec and stream DMA       |
| `pure-usb-audio`   | USB Audio Class 1.0/2.0 host driver over `pure-usb`: class descriptors, format/rate selection, the UAC2 clock source/selector walk, UAC1 endpoint and UAC2 clock rate setting, isochronous packet sizing with explicit/implicit feedback (`sound/usb/{card,stream,format,clock,endpoint,pcm,quirks}.c`); model in `pure-usb-model::audio` (UAC1 QEMU-style speaker, UAC2 I/O box), QEMU `usb-audio` scenario |
| `pure-bochs`       | Bochs/QEMU DISPI display (`bochs-display`, `-vga std`) over the MMIO BAR or the legacy I/O ports: probe, mode set, byte order, panning/page flip, blanking, EDID (`drivers/gpu/drm/tiny/bochs.c`) + `pure-bochs-model`; QEMU aarch64 `bochs-display` (screendump-checked) and x86 `VGA` scenarios |
| `pure-simplefb`    | Firmware framebuffer: `screen_info`/EFI GOP/`simple-framebuffer` validation, formats, map range, BAR relocation (`simplefb.c`, `sysfb/{simpledrm,efidrm}.c`, `firmware/sysfb*.c`, `screen_info_*.c`, `libstub/gop.c`) + `pure-simplefb-model` (GOP/VESA/DT firmware) |
| `pure-i8042`       | i8042 keyboard/mouse controller, PS/2 protocol, AT keyboard, PS/2/IntelliMouse/Explorer mouse (`drivers/input/serio/{i8042,libps2}.c`, `keyboard/atkbd.c`, `mouse/psmouse-base.c`) + `pure-i8042-model` |
| `pure-i2c-hid`     | HID over I2C client: descriptor fetch, reset handshake, report descriptor, input/get/set/output reports, power, quirk table, over any `i2c::I2c` adapter (`drivers/hid/i2c-hid/i2c-hid-core.c`); model-only + `pure-i2c-hid-model` |
| `pure-uart8250`    | 8250/16550-family UART: autoconfig, startup, termios, FIFO data path (`drivers/tty/serial/8250/8250_port.c`, `8250_pci.c` class rows) + `pure-uart8250-model` |
| `pure-pl011`       | Arm PrimeCell PL011 UART with the ST, NVIDIA and SBSA variants (`drivers/tty/serial/amba-pl011.c`) + `pure-pl011-model` |
| `pure-pit`         | Intel 8253/8254 PIT: clockevent, clocksource latch, TSC-calibration arithmetic (`drivers/clocksource/i8253.c`, `arch/x86/kernel/{i8253,tsc}.c`) + `pure-pit-model` |
| `pure-hpet`        | IA-PC HPET: enable/validate, counter, clockevent comparators, FSB/MSI route (`arch/x86/kernel/hpet.c`) + `pure-hpet-model` |
| `pure-arm-timer`   | Arm generic timer: rate, counter width, one-shot clockevent, handler, event stream, errata table (`drivers/clocksource/arm_arch_timer.c`) + `pure-arm-timer-model` |
| `pure-apic`        | x86 local APIC (xAPIC MMIO and x2APIC MSRs behind a caller trait), its timer (one-shot, periodic, TSC-deadline) and IPIs incl. INIT/STARTUP, and the I/O APIC (redirection table, level/edge, both EOI paths) (`arch/x86/kernel/apic/{apic,io_apic,ipi,x2apic_*}.c`) + `pure-apic-model` |
| `pure-gic`         | Arm GICv3 (distributor, redistributors, system-register CPU interface behind a caller trait) and GICv2 (`drivers/irqchip/irq-gic-v3.c`, `irq-gic.c`, `irq-gic-common.c`) + `pure-gic-model` |
| `pure-rtc-cmos`    | MC146818 RTC + CMOS NVRAM: update-cycle-safe time read/set, alarms, interrupts, NVRAM, calendar from `pure-rtc` (`drivers/rtc/{rtc-cmos,rtc-mc146818-lib}.c`) + `pure-rtc-cmos-model` |
| `pure-pl031`       | Arm PrimeCell PL031 RTC with the ST variants, calendar from `pure-rtc` (`drivers/rtc/rtc-pl031.c`) + `pure-pl031-model` |
| `pure-i2c-designware` | Synopsys DesignWare I2C master: SCL/SDA timing math, FIFO-driven transfers (sync service step / ISR body), abort-source decoding, disable-with-abort, SDA-stuck recovery, the dw PCI and Intel LPSS board tables (`drivers/i2c/busses/i2c-designware-{common,master,pcidrv,platdrv}.c`, `drivers/mfd/intel-lpss-pci.c`); model-only + `pure-i2c-designware-model` |
| `pure-i2c-i801`    | Intel ICH/PCH SMBus host (82801AA..Nova Lake): every transaction type in block-buffer and byte-by-byte modes, hardware PEC, kill sequence, Host Notify, id/feature table (`drivers/i2c/busses/i2c-i801.c`) + `pure-i2c-i801-model` (ICH9 SMBus with SPD EEPROMs) |
| `pure-btusb`       | Bluetooth USB transport over `pure-usb`: `btusb_table`/`quirks_table` (408 rows) and `BTUSB_*` to `HCI_QUIRK_*`, endpoint layout and SCO altsetting policy, event/ACL reassembly from interrupt/bulk transfers, CSR-clone and BCM92035 setup (`drivers/bluetooth/btusb_main.c`) + `pure-btusb-model` (dongle on `pure-usb-model`); model-only (QEMU dropped `usb-bt-dongle`) |
| `pure-tpm`         | TPM 2.0 over TIS (FIFO) and CRB: localities, burst-count transfers, cancel/idle, startup, self test, PCR read/extend, GetRandom (`drivers/char/tpm/{tpm_tis_core,tpm_crb,tpm2-cmd,tpm-interface}.c`) + `pure-tpm-model` |
| `pure-ipmi`        | IPMI KCS and BT system interfaces: state machines, recovery, Get Device ID / BT capabilities (`drivers/char/ipmi/{ipmi_kcs_sm,ipmi_bt_sm,ipmi_si_intf}.c`) + `pure-ipmi-model` |
| `pure-virtio`      | virtio PCI (modern/legacy) and MMIO transports, split/packed virtqueues; net, blk, scsi, console, rng, input, gpu (2D), balloon (`drivers/virtio/`, `virtio_net.c`, `virtio_blk.c`, `virtio_scsi.c`, `virtio_console.c`, `virtio-rng.c`, `drm/virtio/`) |
| `pure-virtio-model`| Software virtio device (PCI modern/legacy, MMIO v1/v2) with a backend per device class |

### Harness (`harness/`): bare-metal embedders and QEMU scenarios

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `hal-baremetal`    | Caller-side reference: volatile MMIO, coherent DMA, busy-wait and polling Hals. Where the `unsafe` lives |
| `qemu-scenarios`   | The QEMU scenarios (one file per driver), their runner, PCI bring-up through `pure-pci`, the consoles; shared by both boot crates |
| `boot-qemu`        | Bare-metal aarch64 image running the drivers against QEMU's devices |
| `boot-qemu-x86`    | Bare-metal x86_64 (q35) image running the drivers against QEMU's devices |

## Getting started

```sh
direnv allow                 # or: nix-shell -A shell
cargo test --workspace
scripts/check.sh             # full gate: fmt, deps, clippy, tests, wasm + bare-metal builds, Kani
scripts/asm-check.sh         # proves a doorbell write is one store
```

Kani proofs: `scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>`.

## What "verified" means here

Every pure function has a property test against an executable model and,
where its inputs are bounded, a Kani proof that is actually run. Every driver
is exercised end to end against a device model derived from the spec with
fault injection, and against QEMU's device models on bare metal. The tiers
are defined in `ARCHITECTURE.md`; each driver's README says which tier each
component reaches.

## What "fast" means here

The abstractions are generic parameters, so after monomorphisation a driver's
MMIO write *is* the caller's volatile store. `scripts/asm-check.sh` asserts
it, and each driver benchmarks its data path against a no-op HAL.

```text
probes::doorbell_write:          ; Window<VolatileMmio> + Reg::at(queue, 8)
    mov  rax, [rdi]
    add  rax, [rdi + 16]
    mov  dword ptr [rax + 8*rsi + 4096], edx
    ret
```
