//! PCI vendor ids, named as `include/linux/pci_ids.h` names them
//! (`PCI_VENDOR_ID_INTEL` is [`INTEL`]).
//!
//! ```
//! use hw::PciId;
//! use hw::pci::vendor;
//!
//! const I210: PciId = PciId::new(vendor::INTEL, 0x1533);
//! # let _ = I210;
//! ```

/// `PCI_VENDOR_ID_PCI_SIG`.
pub const PCI_SIG: u16 = 0x0001;
/// `PCI_VENDOR_ID_LOONGSON`.
pub const LOONGSON: u16 = 0x0014;
/// `PCI_VENDOR_ID_ITTIM`.
pub const ITTIM: u16 = 0x0b48;
/// `PCI_VENDOR_ID_ATI`.
pub const ATI: u16 = 0x1002;
/// `PCI_VENDOR_ID_DEC`.
pub const DEC: u16 = 0x1011;
/// `PCI_VENDOR_ID_CIRRUS`.
pub const CIRRUS: u16 = 0x1013;
/// `PCI_VENDOR_ID_IBM`.
pub const IBM: u16 = 0x1014;
/// `PCI_VENDOR_ID_AMD`.
pub const AMD: u16 = 0x1022;
/// `PCI_VENDOR_ID_AI` (Acer).
pub const AI: u16 = 0x1025;
/// `PCI_VENDOR_ID_DELL`.
pub const DELL: u16 = 0x1028;
/// `PCI_VENDOR_ID_NEC`.
pub const NEC: u16 = 0x1033;
/// `PCI_VENDOR_ID_SI` (SiS).
pub const SI: u16 = 0x1039;
/// `PCI_VENDOR_ID_HP`.
pub const HP: u16 = 0x103c;
/// `PCI_VENDOR_ID_ASUSTEK`.
pub const ASUSTEK: u16 = 0x1043;
/// `PCI_VENDOR_ID_TI`.
pub const TI: u16 = 0x104c;
/// `PCI_VENDOR_ID_SONY`.
pub const SONY: u16 = 0x104d;
/// `PCI_VENDOR_ID_APPLE`.
pub const APPLE: u16 = 0x106b;
/// `PCI_VENDOR_ID_PLX`.
pub const PLX: u16 = 0x10b5;
/// `PCI_VENDOR_ID_AL` (ALi / ULi).
pub const AL: u16 = 0x10b9;
/// `PCI_VENDOR_ID_NVIDIA`.
pub const NVIDIA: u16 = 0x10de;
/// `PCI_VENDOR_ID_REALTEK`.
pub const REALTEK: u16 = 0x10ec;
/// `PCI_VENDOR_ID_CREATIVE`.
pub const CREATIVE: u16 = 0x1102;
/// `PCI_VENDOR_ID_VIA`.
pub const VIA: u16 = 0x1106;
/// `PCI_VENDOR_ID_TOSHIBA`.
pub const TOSHIBA: u16 = 0x1179;
/// `PCI_VENDOR_ID_MARVELL`.
pub const MARVELL: u16 = 0x11ab;
/// `PCI_VENDOR_ID_CMEDIA`.
pub const CMEDIA: u16 = 0x13f6;
/// `PCI_VENDOR_ID_SAMSUNG`.
pub const SAMSUNG: u16 = 0x144d;
/// `PCI_VENDOR_ID_GIGABYTE`.
pub const GIGABYTE: u16 = 0x1458;
/// `PCI_VENDOR_ID_MEDIATEK`.
pub const MEDIATEK: u16 = 0x14c3;
/// `PCI_VENDOR_ID_BROADCOM`.
pub const BROADCOM: u16 = 0x14e4;
/// `PCI_VENDOR_ID_VMWARE`.
pub const VMWARE: u16 = 0x15ad;
/// `PCI_VENDOR_ID_MELLANOX`.
pub const MELLANOX: u16 = 0x15b3;
/// `PCI_VENDOR_ID_SYNOPSYS`.
pub const SYNOPSYS: u16 = 0x16c3;
/// `PCI_VENDOR_ID_LINKSYS`.
pub const LINKSYS: u16 = 0x1737;
/// `PCI_VENDOR_ID_CAVIUM`.
pub const CAVIUM: u16 = 0x177d;
/// `PCI_VENDOR_ID_LENOVO`.
pub const LENOVO: u16 = 0x17aa;
/// `PCI_VENDOR_ID_QCOM`.
pub const QCOM: u16 = 0x17cb;
/// `PCI_VENDOR_ID_CDNS`.
pub const CDNS: u16 = 0x17cd;
/// `PCI_VENDOR_ID_RDC`.
pub const RDC: u16 = 0x17f3;
/// `PCI_VENDOR_ID_RENESAS`.
pub const RENESAS: u16 = 0x1912;
/// `PCI_VENDOR_ID_SOLARFLARE`.
pub const SOLARFLARE: u16 = 0x1924;
/// `PCI_VENDOR_ID_JMICRON`.
pub const JMICRON: u16 = 0x197b;
/// `PCI_VENDOR_ID_HUAWEI`.
pub const HUAWEI: u16 = 0x19e5;
/// `PCI_VENDOR_ID_REDHAT_QUMRANET`: virtio devices.
pub const REDHAT_QUMRANET: u16 = 0x1af4;
/// `PCI_VENDOR_ID_ASMEDIA`.
pub const ASMEDIA: u16 = 0x1b21;
/// `PCI_VENDOR_ID_REDHAT`: QEMU's own devices (`pci-testdev`, `qemu-xhci`).
pub const REDHAT: u16 = 0x1b36;
/// `PCI_VENDOR_ID_MARVELL_EXT`.
pub const MARVELL_EXT: u16 = 0x1b4b;
/// `PCI_VENDOR_ID_AMAZON`.
pub const AMAZON: u16 = 0x1d0f;
/// `PCI_VENDOR_ID_ZHAOXIN`.
pub const ZHAOXIN: u16 = 0x1d17;
/// `PCI_VENDOR_ID_HYGON`.
pub const HYGON: u16 = 0x1d94;
/// `PCI_VENDOR_ID_ALIBABA`.
pub const ALIBABA: u16 = 0x1ded;
/// Lisuan. Not in `pci_ids.h`: `sound/hda/controllers/intel.c` matches the
/// raw id (`PCI_DEVICE(0x4c54, 0x5010)`).
pub const LISUAN: u16 = 0x4c54;
/// Teradici. Not in `pci_ids.h`: `sound/hda/controllers/intel.c` matches
/// the raw id (`PCI_DEVICE(0x6549, 0x1200)`).
pub const TERADICI: u16 = 0x6549;
/// `PCI_VENDOR_ID_GLENFLY`.
pub const GLENFLY: u16 = 0x6766;
/// `PCI_VENDOR_ID_INTEL`.
pub const INTEL: u16 = 0x8086;
