# Roadmap: every driver modern hardware uses

Goal: a pure, verified, kernel-agnostic implementation of every driver a
2015–2025 laptop, desktop, server or ARM board actually loads. This file is
the prioritised list; a crate is "done" when it passes the gate in
`CLAUDE.md` (Kani + model tests + wasm + bare-metal) and, where QEMU has a
model, a `boot-qemu` scenario.

Legend: ✓ done · ▶ in progress · Q = QEMU-testable · M = model-only ·
F = firmware-protocol driver (we implement the host side; the blob is the
caller's) · ✗ out of scope (see end).

## Tier 1: on nearly every machine

| Device | Linux source | Status | Test |
|---|---|---|---|
| NVMe | drivers/nvme/host | ✓ | Q |
| AHCI SATA | drivers/ata | ✓ | Q |
| xHCI USB3 | drivers/usb/host | ✓ | Q |
| Intel HD Audio | sound/pci/hda | ✓ | Q |
| virtio pci/net/blk | drivers/virtio, net, block | ✓ | Q |
| Intel e1000e | intel/e1000e | ✓ | Q |
| Intel igb / igc (I210, I225/I226 2.5GbE) | intel/igb, intel/igc | ✓ | Q (igb) / M (igc) |
| Realtek r8169 (RTL8111/8168/8125) | net/ethernet/realtek | ✓ | M |
| USB classes: hub, HID, mass storage BOT/UAS, CDC-NCM | drivers/usb/core, hid, storage, uas, cdc_ncm | ✓ | Q |
| x86 platform: 8250 UART, i8042, HPET, RTC-CMOS, IOAPIC/LAPIC, PIT | drivers/tty/serial, input/serio, clocksource, rtc, arch/x86/kernel/apic | ✓ | Q (q35) |
| ARM platform: GICv3, arch timer, PL011, PL031 | drivers/irqchip, clocksource, tty, rtc | ✓ | Q (virt) |
| PCIe port services: AER, hotplug, ASPM/L1SS policy, MSI/MSI-X table programming | drivers/pci | ✓ | Q |
| SDHCI (SD/eMMC host) | drivers/mmc/host/sdhci*.c | ✓ | Q |
| TPM 2.0: tpm_tis, tpm_crb | drivers/char/tpm | ✓ | Q (swtpm) |
| i2c-designware, i2c-i801 (SMBus), I2C-HID | drivers/i2c/busses, hid/i2c-hid | ✓ | Q (i801) / M |
| Intel LPSS (SPI/I2C/UART glue), intel-spi flash | drivers/mfd, spi | ✓ | M |
| UFS host controller (phones, some laptops) | drivers/ufs | ✓ | Q |
| dwc3 (USB3 DRD on ARM SoCs, Intel) | drivers/usb/dwc3 | ✓ core init, event buffer, role switch + xHCI hand-off, gadget (ep cmds, TRB rings, ep0, isochronous by frame number, bulk streams, TX FIFO resizing) | M |
| virtio gpu/input/console/scsi/rng/balloon | drivers/virtio, gpu/drm/virtio | ✓ | Q |
| EFI/simple framebuffer, bochs | drivers/video/fbdev, gpu/drm/tiny | ✓ | Q |
| Intel MEI (ME interface) | drivers/misc/mei | ✓ | M |
| Thunderbolt / USB4 connection manager | drivers/thunderbolt | ✓ NHI rings, control channel, router enumeration and USB4 router ops, PCIe/USB3/DisplayPort tunnels (bandwidth allocation mode), Thunderbolt 1-3 device routers (link controller, lane bonding, TMU, Titan Ridge xHCI), hot plug, sleep (no ICM, XDomain, resume) | M |
| Bluetooth: btusb transport + HCI core | drivers/bluetooth, net/bluetooth/hci_* | ✓ | M (QEMU 5.0+ has no usb-bt-dongle) |
| UVC webcam | drivers/media/usb/uvc | ✓ uvc (VC/VS descriptor parsing + chain scan, uvc_ids/uvc_ctrls tables, probe/commit with Linux fix-ups, altsetting selection, isoch + bulk reassembly, controls, status endpoint) | M |
| USB audio class | sound/usb | ✓ | Q |

## Tier 2: servers and workstations

| Device | Linux source | Status | Test |
|---|---|---|---|
| Intel ixgbe (10G) | intel/ixgbe | ✓ | M |
| Intel i40e / ice (25–100G, AdminQ) F | intel/i40e, intel/ice | ✓ i40e (reset, AdminQ + ARQ events, caps, NVM, HMC contexts, switch/main VSI, LAN rings, MSI-X/legacy, link via AQ, RSS (X722 AQ, XL710 PFQF registers), MAC/VLAN filter sync with overflow promiscuous, promiscuous modes; no DCB/VFs), ✓ ice (control queues + mailbox, DDP download, Tx scheduler VSI branch, VSI + MAC rules, queue contexts, LAN rings, MSI-X, link events, double VLAN mode with SVM fallback, PF VSI RSS key/LUT, PHY configuration (caps, Set PHY Config, restart AN, FEC/flow control)) | M |
| Broadcom tg3, bnxt_en F | broadcom/tg3, bnxt | tg3 ✓ (per-ASIC info table and revision exceptions, bootcode handshake, chip reset, NVRAM, APE, copper PHY + EEE, tagged status block, send/standard/return rings, TSO/csum BDs, statistics, 5700–5704 (PCI-X, statistics DMA, errata), 5714/5780, 5906 (VCPU, relocated mailboxes), TBI (hardware and software 1000BASE-X autoneg) and MII SerDes, jumbo ring, 5785/57780 external PHYs (BCM50610/50610M/57780/AC131/RTL8211(C) config_init + generic clause-22 autoneg), 5701 A0 fix and 5703–5705 firmware TSO from caller-provided images; model only; no RSS); bnxt ✓ (HWRM channel incl. short requests, bring-up queries, ring reservation/allocation for P3/P4/P5/P7 with NQs or ring groups, all doorbell formats, TX short/long BDs, RX + aggregation, VNIC/L2 filter, link events, health watchdog → recovery, P5/P7 backing store (QCAPS/CFG and V2, Linux-sized context memory with 1–2-level page tables from a caller arena); model only; no TPA, RSS) | M |
| Mellanox mlx5 core/eth (command interface, EQ/CQ/WQ) F | mellanox/mlx5/core | ✓ init segment, command queue + mailboxes, ISSI/HCA caps/INIT_HCA, firmware pages (boot/init/run-time/reclaim), EQs, CQs, one SQ/RQ pair with TIS/TIR, health → escalation + fw reset recovery, teardown, receive steering (L2 table → traffic-type classifier → TIRs, root), RSS (RQT + Toeplitz TIRs), ACCESS_REG (HOST_ENDIANNESS, DTOR, PAOS, PMTU), LSO | M |
| LSI mpt3sas, megaraid_sas F | drivers/scsi | ✓ megaraid_sas (MFI and Fusion: Thunderbolt..Aero, model only; mpt3sas: ✓ SAS2008..SAS3916, model only) | Q (megasas, MFI), M (Fusion, mpt3sas) |
| smartpqi F | drivers/scsi/smartpqi | ✓ SIS → PQI, admin + operational queues, RAID/AIO paths, BMIC discovery, events, heartbeat, LUN reset (RAID bypass, OFA, resume not done; model only) | M |
| IPMI (KCS/BT interface) | drivers/char/ipmi | ✓ | Q |
| NVMe over TCP (host) | drivers/nvme/host/tcp.c | ✓ (halos-nvme-tcp: PDUs + CRC32C digests, ICReq/ICResp, Connect, property bring-up, in-capsule/R2T writes, C2H reads, keep-alive, reconnect policy; NVMe codecs lifted to spec/nvme) | M |
| Intel IOMMU (VT-d) / AMD IOMMU / SMMUv3 | drivers/iommu | ✓ intel-iommu, ✓ smmu-v3, ✓ amd-iommu (IVRS, EFR/PCI cap + errata, DTEs, command buffer + COMPLETION_WAIT, event log, v1 tables all page sizes, enable/disable; no IRQ remapping/v2/PPR) | Q (smmuv3, intel-iommu, amd-iommu in its own x86 run) |
| AMD/Intel SATA/USB chipset quirks | spread | ✓ (audit table in subsys/pci/README.md "Chipset quirks"; halos-pci: MSI/INTx, D3/D3hot delay, ASPM, retrain, FLR, DMA-alias, ROM-overlap, MRRS rows + AMD/JMicron SATA mode, NVIDIA HDA, AMD DWC3 class fixups; xhci: Intel EHCI→xHCI port switching, ASMedia flow control; ahci: BAR index, port maps, ICH6 combined mode, MCP89 Apple, PCS, RST remap) | Q (existing scenarios) + M |

## Tier 3: wireless and firmware-heavy (host side only)

| Device | Linux source | Status | Test |
|---|---|---|---|
| Intel iwlwifi PCIe transport (TFD/RB queues, fw load, host cmds) F | net/wireless/intel/iwlwifi/pcie | ✓ 7000 to Bz: TLV parse, section load through the FH service channel (8000/9000 secure-boot handshake, 9000 paging) and context-info boot, alive, command channel, single- and multi-queue RX rings, gen1 TX on the host-driven scheduler and gen2 TX queues, MSI-X/ICT, error dump → escalation | M |
| Qualcomm ath11k/ath12k CE/HAL F | net/wireless/ath | ✓ ath11k (QCA6390, WCN6855, QCN9074) + ath12k (WCN7850, QCN9274, WCN786x (Peach), QCC2072) to WMI ready over `subsys/mhi`, with the full QMI firmware boot (host caps, firmware memory, board-2.bin, regdb/caldata, M3) | M |
| MediaTek mt76 DMA/MCU F | net/wireless/mediatek/mt76 | ✓ mt76 (MT7921/7922/7920/7902, MT7925/7927/7928 (connac3; MT7927 combo-chip reset, MT7928 CBMCU patch + PHY RAM + light scheduler) and MT7915/7916 (two WFDMAs, WM + WA, second PCIe function, DBDC band 1 rings, SER) bring-up: WFDMA rings, remap, ownership, resets, MCU channel, ROM patch + RAM download, irq, core dump + recovery) | M |
| Realtek rtw88/rtw89 PCIe F | net/wireless/realtek | ✓ rtw89 (8852AE/BE, 8851BE, 8852CE, 8922AE (BE) bring-up; fw download, H2C/C2H, SER); rtw88 (8822BE, 8822CE, 8821CE, 8723DE, 8814AE bring-up: power sequences, e-fuse, reserved-page + DDMA and 8051 download, FIFO/H2C queue, H2C/C2H, rings, crash restart, LPS deep) | M |
| Sound Open Firmware (Intel DSP IPC) F | sound/soc/sof | ✓ cAVS 1.5+/ACE 1–3: boot over the code loader (SKL/KBL: the code-loader DMA), IPC3/IPC4, IPC4 library loading, D0i3, crash decode (topology not started) | M |

## ✗ Out of scope, with reasons

* GPUs (i915/xe, amdgpu, nouveau): hundreds of thousands of lines whose
  behaviour is defined by firmware and per-generation register files that
  are not independently verifiable. We do framebuffer-level display drivers.
* ACPI interpreter and the ACPI device drivers: an interpreter, not a device
  driver; a pure AML interpreter is a separate project.
* Filesystem, network-stack and block-layer code: not drivers.

## How each wave runs

Three to four long-running agents at a time, each owning one crate (or one
small family), each ending with the gate; then a cohesion pass over the new
crates. Shared files (`boot-qemu` registration, `scripts/qemu-run.sh`) take
one-line edits only.
