//! Linux's controller tables as data: the driver type and `AZX_DCAPS_*`
//! capability flags per PCI id (`azx_ids[]` in
//! `sound/hda/controllers/intel.c`), the denylist, the subsystem-keyed
//! position-fix and probe-mask overrides, and the probe-time policy that
//! turns them into decisions (`check_position_fix`, `assign_position_fix`,
//! `default_bdl_pos_adj`, `azx_max_codecs`).
//!
//! Linux encodes the driver type in bits 0..7 of `driver_data` and the
//! capability flags above; here they are a [`DriverType`] and a
//! [`DriverCaps`] flag set with Linux's bit numbers, paired in a [`Board`].

use pure_hw::{PciId, flags};

flags! {
    /// Controller capability/quirk flags, bit-compatible with
    /// `AZX_DCAPS_*` (`sound/hda/common/hda_controller.h`). Bits 0..7 are
    /// the driver type in Linux and are not members here.
    pub struct DriverCaps(u32) {
        /// No Intel TCSEL register to clear (`azx_init_pci`).
        NO_TCSEL = 8, "AZX_DCAPS_NO_TCSEL";
        /// MSI does not work.
        NO_MSI = 9, "AZX_DCAPS_NO_MSI";
        /// Snoop type bit 0 (see [`DriverCaps::snoop_type`]).
        SNOOP_TYPE_0 = 10, "AZX_DCAPS_SNOOP_MASK";
        /// Snoop type bit 1.
        SNOOP_TYPE_1 = 11, "AZX_DCAPS_SNOOP_MASK";
        /// Snooping off by default.
        SNOOP_OFF = 12, "AZX_DCAPS_SNOOP_OFF";
        /// Bind with the i915 graphics driver for display power.
        I915_COMPONENT = 13, "AZX_DCAPS_I915_COMPONENT";
        /// Creative X-Fi workarounds: `RINTCNT = 0xc0`, 80 us delay before
        /// reading the RIRB, playback stream tags start from 1.
        CTX_WORKAROUND = 15, "AZX_DCAPS_CTX_WORKAROUND";
        /// Read positions from `LPIB` by default.
        POSFIX_LPIB = 16, "AZX_DCAPS_POSFIX_LPIB";
        /// AMD FIFO position correction.
        AMD_WORKAROUND = 17, "AZX_DCAPS_AMD_WORKAROUND";
        /// No 64-bit DMA addressing even if `GCAP.64OK`.
        NO_64BIT = 18, "AZX_DCAPS_NO_64BIT";
        /// Old ICH `SSYNC` register at 0x34.
        OLD_SSYNC = 20, "AZX_DCAPS_OLD_SSYNC";
        /// Do not round buffer sizes to 128 bytes.
        NO_ALIGN_BUFSIZE = 21, "AZX_DCAPS_NO_ALIGN_BUFSIZE";
        /// A BDL entry must not cross a 4 KiB boundary.
        BDLE_4K_BOUNDARY = 23, "AZX_DCAPS_4K_BDLE_BOUNDARY";
        /// Report the LPIB/position-buffer difference as the stream delay.
        COUNT_LPIB_DELAY = 25, "AZX_DCAPS_COUNT_LPIB_DELAY";
        /// Runtime PM supported.
        PM_RUNTIME = 26, "AZX_DCAPS_PM_RUNTIME";
        /// Retry the probe when no codec configures (AMD).
        RETRY_PROBE = 27, "AZX_DCAPS_RETRY_PROBE";
        /// `CORBRP.RST` clears itself; skip the read-back dance.
        CORBRP_SELF_CLEAR = 28, "AZX_DCAPS_CORBRP_SELF_CLEAR";
        /// 32-bit MSI addresses only.
        NO_MSI64 = 29, "AZX_DCAPS_NO_MSI64";
        /// Capture and playback use separate stream tag spaces.
        SEPARATE_STREAM_TAG = 30, "AZX_DCAPS_SEPARATE_STREAM_TAG";
        /// Use the immediate command interface instead of the CORB.
        PIO_COMMANDS = 31, "AZX_DCAPS_PIO_COMMANDS";
    }
}

/// Snoop control types (`AZX_SNOOP_TYPE_*`), bits 10..12 of the caps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnoopType {
    /// No snoop control.
    None,
    /// Intel SCH/PCH `DEVC.NOSNOOP` in PCI config space.
    Sch,
    /// ATI SB `MISC_CNTR2` snoop enable.
    Ati,
    /// NVIDIA `TRANSREG`/`ISTRM_COH`/`OSTRM_COH`.
    Nvidia,
}

impl DriverCaps {
    const fn snoop(t: SnoopType) -> Self {
        Self((t as u32) << 10)
    }
    /// `azx_get_snoop_type`.
    #[must_use]
    pub const fn snoop_type(self) -> SnoopType {
        match (self.0 >> 10) & 3 {
            0 => SnoopType::None,
            1 => SnoopType::Sch,
            2 => SnoopType::Ati,
            _ => SnoopType::Nvidia,
        }
    }

    /// `AZX_DCAPS_INTEL_ICH`.
    pub const INTEL_ICH: Self = Self(Self::OLD_SSYNC.0 | Self::NO_ALIGN_BUFSIZE.0);
    /// `AZX_DCAPS_INTEL_PCH_BASE`.
    pub const INTEL_PCH_BASE: Self =
        Self(Self::NO_ALIGN_BUFSIZE.0 | Self::COUNT_LPIB_DELAY.0 | Self::snoop(SnoopType::Sch).0);
    /// `AZX_DCAPS_INTEL_PCH_NOPM`.
    pub const INTEL_PCH_NOPM: Self = Self(Self::INTEL_PCH_BASE.0 | Self::I915_COMPONENT.0);
    /// `AZX_DCAPS_INTEL_PCH`.
    pub const INTEL_PCH: Self = Self(Self::INTEL_PCH_BASE.0 | Self::PM_RUNTIME.0);
    /// `AZX_DCAPS_INTEL_HASWELL`.
    pub const INTEL_HASWELL: Self = Self(
        Self::COUNT_LPIB_DELAY.0
            | Self::PM_RUNTIME.0
            | Self::I915_COMPONENT.0
            | Self::snoop(SnoopType::Sch).0,
    );
    /// `AZX_DCAPS_INTEL_BROADWELL`: "can't use position buffer reliably".
    pub const INTEL_BROADWELL: Self = Self(
        Self::POSFIX_LPIB.0
            | Self::PM_RUNTIME.0
            | Self::I915_COMPONENT.0
            | Self::snoop(SnoopType::Sch).0,
    );
    /// `AZX_DCAPS_INTEL_BAYTRAIL`.
    pub const INTEL_BAYTRAIL: Self = Self(Self::INTEL_PCH_BASE.0 | Self::I915_COMPONENT.0);
    /// `AZX_DCAPS_INTEL_BRASWELL`.
    pub const INTEL_BRASWELL: Self =
        Self(Self::INTEL_PCH_BASE.0 | Self::PM_RUNTIME.0 | Self::I915_COMPONENT.0);
    /// `AZX_DCAPS_INTEL_SKYLAKE`.
    pub const INTEL_SKYLAKE: Self = Self(
        Self::INTEL_PCH_BASE.0
            | Self::PM_RUNTIME.0
            | Self::SEPARATE_STREAM_TAG.0
            | Self::I915_COMPONENT.0,
    );
    /// `AZX_DCAPS_INTEL_BROXTON`.
    pub const INTEL_BROXTON: Self = Self::INTEL_SKYLAKE;
    /// `AZX_DCAPS_INTEL_LNL`.
    pub const INTEL_LNL: Self = Self(Self::INTEL_SKYLAKE.0 | Self::PIO_COMMANDS.0);
    /// `AZX_DCAPS_INTEL_NVL`.
    pub const INTEL_NVL: Self = Self(Self::INTEL_LNL.0 & !Self::NO_ALIGN_BUFSIZE.0);
    /// `AZX_DCAPS_PRESET_ATI_SB`.
    pub const PRESET_ATI_SB: Self =
        Self(Self::NO_TCSEL.0 | Self::POSFIX_LPIB.0 | Self::snoop(SnoopType::Ati).0);
    /// `AZX_DCAPS_PRESET_ATI_HDMI`.
    pub const PRESET_ATI_HDMI: Self =
        Self(Self::NO_TCSEL.0 | Self::POSFIX_LPIB.0 | Self::NO_MSI64.0);
    /// `AZX_DCAPS_PRESET_ATI_HDMI_NS`.
    pub const PRESET_ATI_HDMI_NS: Self = Self(Self::PRESET_ATI_HDMI.0 | Self::SNOOP_OFF.0);
    /// `AZX_DCAPS_PRESET_AMD_SB`.
    pub const PRESET_AMD_SB: Self = Self(
        Self::NO_TCSEL.0
            | Self::AMD_WORKAROUND.0
            | Self::snoop(SnoopType::Ati).0
            | Self::PM_RUNTIME.0
            | Self::RETRY_PROBE.0,
    );
    /// `AZX_DCAPS_PRESET_NVIDIA`.
    pub const PRESET_NVIDIA: Self =
        Self(Self::NO_MSI.0 | Self::CORBRP_SELF_CLEAR.0 | Self::snoop(SnoopType::Nvidia).0);
    /// `AZX_DCAPS_PRESET_CTHDA`.
    pub const PRESET_CTHDA: Self = Self(
        Self::NO_MSI.0
            | Self::POSFIX_LPIB.0
            | Self::NO_64BIT.0
            | Self::BDLE_4K_BOUNDARY.0
            | Self::SNOOP_OFF.0,
    );
}

/// Controller families (`AZX_DRIVER_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DriverType {
    /// Intel ICH6..ICH10 ("HDA Intel").
    Ich = 0,
    /// Intel PCH (Cougar Point onwards, pre-Skylake).
    Pch,
    /// Intel SCH / Poulsbo / Oaktrail / 5 Series.
    Sch,
    /// Intel Skylake and later (capability list, separate stream tags).
    Skl,
    /// Intel Haswell/Broadwell display HD audio.
    Hdmi,
    /// ATI SB450..SB900.
    Ati,
    /// ATI/AMD HDMI.
    AtiHdmi,
    /// ATI/AMD HDMI with snoop off.
    AtiHdmiNs,
    /// Glenfly HDMI.
    GfHdmi,
    /// VIA VT82xx.
    Via,
    /// SiS966.
    Sis,
    /// ULI M5461.
    Uli,
    /// NVIDIA MCP.
    Nvidia,
    /// Teradici.
    Tera,
    /// Creative X-Fi (CA0110).
    Ctx,
    /// Creative CTHDA.
    CtHda,
    /// C-Media CM8888.
    CMedia,
    /// Zhaoxin.
    Zhaoxin,
    /// Zhaoxin HDMI.
    ZhaoxinHdmi,
    /// Loongson.
    Loongson,
    /// Hygon.
    Hygon,
    /// Anything else ("HD-Audio Generic").
    Generic,
}

impl DriverType {
    /// `driver_short_names[]`.
    #[must_use]
    pub const fn short_name(self) -> &'static str {
        match self {
            Self::Ich => "HDA Intel",
            Self::Pch | Self::Skl => "HDA Intel PCH",
            Self::Sch => "HDA Intel MID",
            Self::Hdmi => "HDA Intel HDMI",
            Self::Ati => "HDA ATI SB",
            Self::AtiHdmi | Self::AtiHdmiNs => "HDA ATI HDMI",
            Self::GfHdmi => "HDA GF HDMI",
            Self::Via => "HDA VIA VT82xx",
            Self::Sis => "HDA SIS966",
            Self::Uli => "HDA ULI M5461",
            Self::Nvidia => "HDA NVidia",
            Self::Tera => "HDA Teradici",
            Self::Ctx | Self::CtHda => "HDA Creative",
            Self::CMedia => "HDA C-Media",
            Self::Zhaoxin => "HDA Zhaoxin",
            Self::ZhaoxinHdmi => "HDA Zhaoxin HDMI",
            Self::Loongson => "HDA Loongson",
            Self::Hygon => "HDA Hygon",
            Self::Generic => "HD-Audio Generic",
        }
    }
}

/// One row of `azx_ids[]`: what Linux's `driver_data` encodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The controller family.
    pub driver: DriverType,
    /// The capability flags.
    pub caps: DriverCaps,
}

impl Board {
    const fn new(driver: DriverType, caps: DriverCaps) -> Self {
        Self { driver, caps }
    }
}

/// PCI vendor ids the table uses (`PCI_VENDOR_ID_*`).
pub mod vendor {
    /// Intel.
    pub const INTEL: u16 = 0x8086;
    /// ATI.
    pub const ATI: u16 = 0x1002;
    /// AMD.
    pub const AMD: u16 = 0x1022;
    /// NVIDIA.
    pub const NVIDIA: u16 = 0x10de;
    /// VIA.
    pub const VIA: u16 = 0x1106;
    /// SiS.
    pub const SI: u16 = 0x1039;
    /// ULi (ALi).
    pub const AL: u16 = 0x10b9;
    /// Creative.
    pub const CREATIVE: u16 = 0x1102;
    /// C-Media.
    pub const CMEDIA: u16 = 0x13f6;
    /// RDC.
    pub const RDC: u16 = 0x17f3;
    /// VMware.
    pub const VMWARE: u16 = 0x15ad;
    /// Zhaoxin.
    pub const ZHAOXIN: u16 = 0x1d17;
    /// Loongson.
    pub const LOONGSON: u16 = 0x0014;
    /// Hygon.
    pub const HYGON: u16 = 0x1d94;
    /// Glenfly.
    pub const GLENFLY: u16 = 0x6766;
    /// Teradici.
    pub const TERADICI: u16 = 0x6549;
    /// Lisuan.
    pub const LISUAN: u16 = 0x4c54;
}

const fn intel(device: u16, driver: DriverType, caps: DriverCaps) -> (PciId, Board) {
    (PciId::new(vendor::INTEL, device), Board::new(driver, caps))
}
const fn row(vendor: u16, device: u16, driver: DriverType, caps: DriverCaps) -> (PciId, Board) {
    (PciId::new(vendor, device), Board::new(driver, caps))
}

use DriverCaps as C;
use DriverType as D;

/// `azx_ids[]`: the exact-id rows, in Linux's order. The class-matched
/// wildcard rows (Intel, Glenfly, NVIDIA, Creative, ATI, AMD with
/// `PCI_CLASS_MULTIMEDIA_HD_AUDIO`) are in [`VENDOR_FALLBACKS`].
pub const AZX_IDS: &[(PciId, Board)] = &[
    intel(0x1c20, D::Pch, C::INTEL_PCH_NOPM), // CPT
    intel(0x1d20, D::Pch, C::INTEL_PCH_NOPM), // PBG
    intel(0x1e20, D::Pch, C::INTEL_PCH_NOPM), // Panther Point
    intel(0x8c20, D::Pch, C::INTEL_PCH),      // Lynx Point
    intel(0x8ca0, D::Pch, C::INTEL_PCH),      // 9 Series
    intel(0x8d20, D::Pch, C::INTEL_PCH),      // Wellsburg
    intel(0x8d21, D::Pch, C::INTEL_PCH),
    intel(0xa1f0, D::Pch, C::INTEL_SKYLAKE), // Lewisburg
    intel(0xa270, D::Pch, C::INTEL_SKYLAKE),
    intel(0x9c20, D::Pch, C::INTEL_PCH), // Lynx Point-LP
    intel(0x9c21, D::Pch, C::INTEL_PCH),
    intel(0x9ca0, D::Pch, C::INTEL_PCH),     // Wildcat Point-LP
    intel(0xa170, D::Skl, C::INTEL_SKYLAKE), // Skylake (Sunrise Point)
    intel(0x9d70, D::Skl, C::INTEL_SKYLAKE), // Skylake-LP
    intel(0xa171, D::Skl, C::INTEL_SKYLAKE), // Kabylake
    intel(0x9d71, D::Skl, C::INTEL_SKYLAKE), // Kabylake-LP
    intel(0xa2f0, D::Skl, C::INTEL_SKYLAKE), // Kabylake-H
    intel(0xa348, D::Skl, C::INTEL_SKYLAKE), // Coffelake
    intel(0x9dc8, D::Skl, C::INTEL_SKYLAKE), // Cannonlake
    intel(0x02c8, D::Skl, C::INTEL_SKYLAKE), // CometLake-LP
    intel(0x06c8, D::Skl, C::INTEL_SKYLAKE), // CometLake-H
    intel(0xf1c8, D::Skl, C::INTEL_SKYLAKE), // RKL-S
    intel(0xa3f0, D::Skl, C::INTEL_SKYLAKE), // CometLake-S
    intel(0xf0c8, D::Skl, C::INTEL_SKYLAKE), // CometLake-R
    intel(0x34c8, D::Skl, C::INTEL_SKYLAKE), // Icelake
    intel(0x3dc8, D::Skl, C::INTEL_SKYLAKE), // Icelake-H
    intel(0x38c8, D::Skl, C::INTEL_SKYLAKE), // Jasperlake (ICL_N)
    intel(0x4dc8, D::Skl, C::INTEL_SKYLAKE), // JSL_N
    intel(0xa0c8, D::Skl, C::INTEL_SKYLAKE), // Tigerlake
    intel(0x43c8, D::Skl, C::INTEL_SKYLAKE), // Tigerlake-H
    intel(0x490d, D::Skl, C::INTEL_SKYLAKE), // DG1
    intel(0x4f90, D::Skl, C::INTEL_SKYLAKE), // DG2
    intel(0x4f91, D::Skl, C::INTEL_SKYLAKE),
    intel(0x4f92, D::Skl, C::INTEL_SKYLAKE),
    intel(0x7ad0, D::Skl, C::INTEL_SKYLAKE), // Alderlake-S
    intel(0x51c8, D::Skl, C::INTEL_SKYLAKE), // Alderlake-P
    intel(0x51c9, D::Skl, C::INTEL_SKYLAKE), // ADL_PS
    intel(0x51cd, D::Skl, C::INTEL_SKYLAKE), // ADL_PX
    intel(0x51cc, D::Skl, C::INTEL_SKYLAKE), // Alderlake-M
    intel(0x54c8, D::Skl, C::INTEL_SKYLAKE), // Alderlake-N
    intel(0x4b55, D::Skl, C::INTEL_SKYLAKE), // Elkhart Lake
    intel(0x4b58, D::Skl, C::INTEL_SKYLAKE),
    intel(0x7a50, D::Skl, C::INTEL_SKYLAKE),  // Raptor Lake-S
    intel(0x51ca, D::Skl, C::INTEL_SKYLAKE),  // RPL_P_0
    intel(0x51cb, D::Skl, C::INTEL_SKYLAKE),  // RPL_P_1
    intel(0x51ce, D::Skl, C::INTEL_SKYLAKE),  // RPL_M
    intel(0x51cf, D::Skl, C::INTEL_SKYLAKE),  // RPL_PX
    intel(0x7e28, D::Skl, C::INTEL_SKYLAKE),  // MTL
    intel(0xe2f7, D::Skl, C::INTEL_SKYLAKE),  // Battlemage
    intel(0xa828, D::Skl, C::INTEL_LNL),      // Lunarlake-P
    intel(0x7f50, D::Skl, C::INTEL_SKYLAKE),  // Arrow Lake-S
    intel(0x7728, D::Skl, C::INTEL_SKYLAKE),  // Arrow Lake
    intel(0xe428, D::Skl, C::INTEL_LNL),      // Panther Lake
    intel(0xe328, D::Skl, C::INTEL_LNL),      // Panther Lake-H
    intel(0x4d28, D::Skl, C::INTEL_LNL),      // Wildcat Lake
    intel(0xd328, D::Skl, C::INTEL_NVL),      // Nova Lake
    intel(0x6e50, D::Skl, C::INTEL_NVL),      // Nova Lake-S
    intel(0x5a98, D::Skl, C::INTEL_BROXTON),  // Apollolake (Broxton-P)
    intel(0x3198, D::Skl, C::INTEL_BROXTON),  // Gemini-Lake
    intel(0x0a0c, D::Hdmi, C::INTEL_HASWELL), // Haswell
    intel(0x0c0c, D::Hdmi, C::INTEL_HASWELL),
    intel(0x0d0c, D::Hdmi, C::INTEL_HASWELL),
    intel(0x160c, D::Hdmi, C::INTEL_BROADWELL), // Broadwell
    intel(0x3b56, D::Sch, C::INTEL_PCH_NOPM),   // 5 Series/3400
    intel(0x3b57, D::Sch, C::INTEL_PCH_NOPM),
    intel(
        0x811b,
        D::Sch,
        DriverCaps(C::INTEL_PCH_BASE.0 | C::POSFIX_LPIB.0),
    ), // Poulsbo
    intel(0x080a, D::Sch, C::INTEL_PCH_BASE), // Oaktrail
    intel(0x0f04, D::Pch, C::INTEL_BAYTRAIL), // BayTrail
    intel(0x2284, D::Pch, C::INTEL_BRASWELL), // Braswell
    intel(0x2668, D::Ich, C::INTEL_ICH),      // ICH6 (QEMU `intel-hda`)
    intel(0x27d8, D::Ich, C::INTEL_ICH),      // ICH7
    intel(0x269a, D::Ich, C::INTEL_ICH),      // ESB2
    intel(0x284b, D::Ich, C::INTEL_ICH),      // ICH8
    intel(0x293e, D::Ich, C::INTEL_ICH),      // ICH9 (QEMU `ich9-intel-hda`)
    intel(0x293f, D::Ich, C::INTEL_ICH),
    intel(0x3a3e, D::Ich, C::INTEL_ICH), // ICH10
    intel(0x3a6e, D::Ich, C::INTEL_ICH),
    // ATI SB 450/600/700/800/900
    row(vendor::ATI, 0x437b, D::Ati, C::PRESET_ATI_SB),
    row(vendor::ATI, 0x4383, D::Ati, C::PRESET_ATI_SB),
    // AMD Hudson
    row(vendor::AMD, 0x780d, D::Generic, C::PRESET_ATI_SB),
    // AMD X370 & co
    row(vendor::AMD, 0x1457, D::Generic, C::PRESET_AMD_SB),
    // AMD X570 & co
    row(vendor::AMD, 0x1487, D::Generic, C::PRESET_AMD_SB),
    // AMD Stoney
    row(
        vendor::AMD,
        0x157a,
        D::Generic,
        DriverCaps(C::PRESET_ATI_SB.0 | C::PM_RUNTIME.0),
    ),
    // AMD Raven
    row(vendor::AMD, 0x15e3, D::Generic, C::PRESET_AMD_SB),
    // ATI HDMI
    row(
        vendor::ATI,
        0x0002,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(vendor::ATI, 0x1308, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0x157a, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0x15b3, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0x793b, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0x7919, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0x960f, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0x970f, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0x9840, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0xaa00, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa08, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa10, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa18, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa20, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa28, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa30, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa38, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa40, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa48, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa50, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa58, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa60, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa68, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa80, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa88, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa90, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0xaa98, D::AtiHdmi, C::PRESET_ATI_HDMI),
    row(vendor::ATI, 0x9902, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0xaaa0, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0xaaa8, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(vendor::ATI, 0xaab0, D::AtiHdmiNs, C::PRESET_ATI_HDMI_NS),
    row(
        vendor::ATI,
        0xaac0,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaac8,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaad8,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaae0,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaae8,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaaf0,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xaaf8,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab00,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab08,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab10,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab18,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab20,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab28,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab30,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab38,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    row(
        vendor::ATI,
        0xab40,
        D::AtiHdmiNs,
        DriverCaps(C::PRESET_ATI_HDMI_NS.0 | C::PM_RUNTIME.0),
    ),
    // VIA VT8251/VT8237A
    row(vendor::VIA, 0x3288, D::Via, C::NONE),
    // VIA GFX VT7122/VX900
    row(vendor::VIA, 0x9170, D::Generic, C::NONE),
    // VIA GFX VT6122/VX11
    row(vendor::VIA, 0x9140, D::Generic, C::NONE),
    // SIS966
    row(vendor::SI, 0x7502, D::Sis, C::NONE),
    // ULI M5461
    row(vendor::AL, 0x5461, D::Uli, C::NONE),
    // Teradici
    row(vendor::TERADICI, 0x1200, D::Tera, C::NO_64BIT),
    row(vendor::TERADICI, 0x2200, D::Tera, C::NO_64BIT),
    // Creative CTHDA chips
    row(vendor::CREATIVE, 0x0010, D::CtHda, C::PRESET_CTHDA),
    row(vendor::CREATIVE, 0x0012, D::CtHda, C::PRESET_CTHDA),
    // CM8888
    row(
        vendor::CMEDIA,
        0x5011,
        D::CMedia,
        DriverCaps(C::NO_MSI.0 | C::POSFIX_LPIB.0 | C::SNOOP_OFF.0),
    ),
    // Vortex86MX
    row(vendor::RDC, 0x3010, D::Generic, C::NONE),
    // VMware HDAudio
    row(vendor::VMWARE, 0x1977, D::Generic, C::NONE),
    // Zhaoxin
    row(vendor::ZHAOXIN, 0x3288, D::Zhaoxin, C::NONE),
    row(
        vendor::ZHAOXIN,
        0x9141,
        D::ZhaoxinHdmi,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
    ),
    row(
        vendor::ZHAOXIN,
        0x9142,
        D::ZhaoxinHdmi,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
    ),
    row(
        vendor::ZHAOXIN,
        0x9144,
        D::ZhaoxinHdmi,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
    ),
    row(
        vendor::ZHAOXIN,
        0x9145,
        D::ZhaoxinHdmi,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
    ),
    row(
        vendor::ZHAOXIN,
        0x9146,
        D::ZhaoxinHdmi,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
    ),
    // Loongson HDAudio
    row(vendor::LOONGSON, 0x7a07, D::Loongson, C::NO_TCSEL),
    row(vendor::LOONGSON, 0x7a37, D::Loongson, C::NO_TCSEL),
    // Hygon HDAudio
    row(
        vendor::HYGON,
        0x14a9,
        D::Hygon,
        DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0),
    ),
    // Lisuan HD-audio
    row(vendor::LISUAN, 0x5010, D::Generic, C::NONE),
];

/// The class-matched rows of `azx_ids[]` (`PCI_DEVICE(vendor, PCI_ANY_ID)`
/// with `.class = PCI_CLASS_MULTIMEDIA_HD_AUDIO << 8`), in Linux's order.
/// They bind any HD-audio-class function of the vendor not matched by an
/// exact row; the caller has established the class by probing an HD Audio
/// controller at all. The Creative row is the `!CONFIG_SND_CTXFI` variant.
pub const VENDOR_FALLBACKS: &[(u16, Board)] = &[
    (vendor::INTEL, Board::new(D::Ich, C::NO_ALIGN_BUFSIZE)),
    (
        vendor::GLENFLY,
        Board::new(
            D::GfHdmi,
            DriverCaps(C::POSFIX_LPIB.0 | C::NO_MSI.0 | C::NO_64BIT.0),
        ),
    ),
    (vendor::NVIDIA, Board::new(D::Nvidia, C::PRESET_NVIDIA)),
    (
        vendor::CREATIVE,
        Board::new(
            D::Ctx,
            DriverCaps(C::CTX_WORKAROUND.0 | C::NO_64BIT.0 | C::POSFIX_LPIB.0),
        ),
    ),
    (vendor::ATI, Board::new(D::Generic, C::PRESET_ATI_HDMI)),
    (vendor::AMD, Board::new(D::Generic, C::PRESET_ATI_HDMI)),
];

/// `pci_match_id(azx_ids, pci)`: the board for a PCI id. Exact rows win;
/// the vendor fallbacks apply to HD-audio-class functions (the caller is
/// binding an HDA controller, so the class is given). `None` means Linux's
/// `snd-hda-intel` would not bind.
#[must_use]
pub fn board_for(id: PciId) -> Option<Board> {
    if let Some((_, b)) = AZX_IDS.iter().find(|(i, _)| *i == id) {
        return Some(*b);
    }
    VENDOR_FALLBACKS
        .iter()
        .find(|(v, _)| *v == id.vendor)
        .map(|(_, b)| *b)
}

/// `driver_denylist[]`: `(vendor, device, subvendor, subdevice)` of
/// functions exposed without codecs ("should be ignored from the
/// beginning").
pub const DRIVER_DENYLIST: &[(PciId, PciId)] = &[
    (PciId::new(0x1022, 0x1487), PciId::new(0x1043, 0x874f)), // ASUS ROG Zenith II / Strix
    (PciId::new(0x1022, 0x1487), PciId::new(0x1462, 0xcb59)), // MSI TRX40 Creator
    (PciId::new(0x1022, 0x1487), PciId::new(0x1462, 0xcb60)), // MSI TRX40
];

/// `pci_match_id(driver_denylist, pci)`: is this function on the list?
/// (The DMI-keyed denylist needs the caller's DMI strings and is not here.)
#[must_use]
pub fn is_denylisted(id: PciId, subsystem: PciId) -> bool {
    DRIVER_DENYLIST
        .iter()
        .any(|(i, s)| *i == id && *s == subsystem)
}

/// How a stream's DMA position is read (`POS_FIX_*`, the `position_fix`
/// module parameter).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PositionFix {
    /// Decide at the first interrupt: use the position buffer unless it
    /// reads 0 or all ones, then fall back to `LPIB` (`azx_position_ok`).
    Auto,
    /// Read `SD_LPIB`.
    Lpib,
    /// Read the DMA position buffer.
    Posbuf,
    /// VIA: `LPIB` for playback, a position-buffer/`LPIB` combination
    /// corrected by the FIFO size for capture (`azx_via_get_position`).
    ViaCombo,
    /// `LPIB` for playback, automatic for capture.
    Combo,
    /// Skylake+: the position buffer, with the `LPIB` delay count.
    Skl,
    /// AMD: `LPIB` corrected by a 32-frame FIFO (`azx_get_pos_fifo`).
    Fifo,
}

/// `position_fix_list[]`: subsystem ids whose position fix Linux overrides.
pub const POSITION_FIX_LIST: &[(PciId, PositionFix)] = &[
    (PciId::new(0x1028, 0x01cc), PositionFix::Lpib), // Dell D820
    (PciId::new(0x1028, 0x01de), PositionFix::Lpib), // Dell Precision 390
    (PciId::new(0x103c, 0x306d), PositionFix::Lpib), // HP dv3
    (PciId::new(0x1043, 0x813d), PositionFix::Lpib), // ASUS P5AD2
    (PciId::new(0x1043, 0x81b3), PositionFix::Lpib), // ASUS
    (PciId::new(0x1043, 0x81e7), PositionFix::Lpib), // ASUS M2V
    (PciId::new(0x104d, 0x9069), PositionFix::Lpib), // Sony VPCS11V9E
    (PciId::new(0x10de, 0xcb89), PositionFix::Lpib), // Macbook Pro 7,1
    (PciId::new(0x1297, 0x3166), PositionFix::Lpib), // Shuttle
    (PciId::new(0x1458, 0xa022), PositionFix::Lpib), // ga-ma770-ud3
    (PciId::new(0x1462, 0x1002), PositionFix::Lpib), // MSI Wind U115
    (PciId::new(0x1565, 0x8218), PositionFix::Lpib), // Biostar Microtech
    (PciId::new(0x1849, 0x0888), PositionFix::Lpib), // 775Dual-VSTA
    (PciId::new(0x8086, 0x2503), PositionFix::Lpib), // DG965OT AAD63733-203
];

/// `check_position_fix(chip, fix)`: the position fix to use. `requested`
/// is the module parameter (`Some` wins); then the subsystem list; then
/// the chip: VIA → `ViaCombo`, `AMD_WORKAROUND` → `Fifo`, `POSFIX_LPIB` →
/// `Lpib`, Skylake → `Skl`, else `Auto`.
#[must_use]
pub fn check_position_fix(
    board: Board,
    subsystem: Option<PciId>,
    requested: Option<PositionFix>,
) -> PositionFix {
    if let Some(fix) = requested {
        return fix;
    }
    if let Some(sub) = subsystem
        && let Some((_, fix)) = POSITION_FIX_LIST.iter().find(|(s, _)| *s == sub)
    {
        return *fix;
    }
    if board.driver == DriverType::Via {
        return PositionFix::ViaCombo;
    }
    if board.caps.contains(DriverCaps::AMD_WORKAROUND) {
        return PositionFix::Fifo;
    }
    if board.caps.contains(DriverCaps::POSFIX_LPIB) {
        return PositionFix::Lpib;
    }
    if board.driver == DriverType::Skl {
        return PositionFix::Skl;
    }
    PositionFix::Auto
}

/// Where one stream direction reads its position from
/// (`chip->get_position[stream]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PositionMethod {
    /// Not decided yet; the first interrupt decides (`azx_position_ok`).
    Undecided,
    /// `SD_LPIB` (`azx_get_pos_lpib`).
    Lpib,
    /// The position buffer (`azx_get_pos_posbuf`).
    Posbuf,
    /// `azx_via_get_position`.
    ViaCombo,
    /// `azx_get_pos_fifo`.
    Fifo,
}

/// How the stream delay is computed (`chip->get_delay[stream]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DelayMethod {
    /// No delay reported.
    None,
    /// `azx_get_delay_from_lpib`: position buffer minus `LPIB`.
    FromLpib,
    /// `azx_get_delay_from_fifo`: the 32-frame AMD FIFO.
    FromFifo,
}

/// The position policy for both directions (index 0 playback, 1 capture,
/// as `SNDRV_PCM_STREAM_PLAYBACK`/`CAPTURE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PositionPolicy {
    /// Position source per direction.
    pub method: [PositionMethod; 2],
    /// Delay source per direction.
    pub delay: [DelayMethod; 2],
}

impl PositionPolicy {
    /// `assign_position_fix(chip, fix)`.
    #[must_use]
    pub const fn assign(fix: PositionFix, caps: DriverCaps) -> Self {
        let m = match fix {
            PositionFix::Auto => PositionMethod::Undecided,
            PositionFix::Lpib | PositionFix::Combo => PositionMethod::Lpib,
            PositionFix::Posbuf | PositionFix::Skl => PositionMethod::Posbuf,
            PositionFix::ViaCombo => PositionMethod::ViaCombo,
            PositionFix::Fifo => PositionMethod::Fifo,
        };
        let mut method = [m, m];
        // "combo mode uses LPIB only for playback"
        if matches!(fix, PositionFix::Combo) {
            method[1] = PositionMethod::Undecided;
        }
        let mut delay = [DelayMethod::None, DelayMethod::None];
        if matches!(fix, PositionFix::Posbuf | PositionFix::Skl)
            && caps.contains(DriverCaps::COUNT_LPIB_DELAY)
        {
            delay = [DelayMethod::FromLpib, DelayMethod::FromLpib];
        }
        if matches!(fix, PositionFix::Fifo) {
            delay = [DelayMethod::FromFifo, DelayMethod::FromFifo];
        }
        Self { method, delay }
    }

    /// `azx_bus_init`: the position buffer is programmed unless both
    /// directions read `LPIB`.
    #[must_use]
    pub const fn uses_posbuf(&self) -> bool {
        !(matches!(self.method[0], PositionMethod::Lpib)
            && matches!(self.method[1], PositionMethod::Lpib))
    }
}

/// `default_bdl_pos_adj(chip)`: frames of BDL position adjustment.
#[must_use]
pub const fn default_bdl_pos_adj(id: PciId, driver: DriverType) -> u32 {
    if id.vendor == vendor::INTEL {
        match id.device {
            // "Atoms seem problematic with value 1"
            0x0f04 | 0x2284 => return 32, // BYT, BSW
            0x5a98 => return 64,          // APL
            _ => {}
        }
    }
    match driver {
        DriverType::GfHdmi | DriverType::ZhaoxinHdmi => 128,
        DriverType::Ich | DriverType::Pch => 1,
        DriverType::Nvidia => 64,
        _ => 32,
    }
}

/// `azx_max_codecs[]`: codec slots to probe (0 = the default, 4).
#[must_use]
pub const fn max_codecs(driver: DriverType) -> u8 {
    match driver {
        DriverType::Nvidia => 8,
        DriverType::Tera => 1,
        _ => 4,
    }
}

/// `AZX_DEFAULT_CODECS`.
pub const DEFAULT_CODECS: u8 = 4;

/// Stream counts Linux falls back to when `GCAP` reports none
/// (`azx_first_init`): `(playback, capture)`.
#[must_use]
pub const fn fallback_streams(driver: DriverType) -> (u8, u8) {
    match driver {
        DriverType::Uli => (6, 5),
        DriverType::AtiHdmi | DriverType::AtiHdmiNs => (8, 0),
        _ => (4, 4),
    }
}

/// `probe_mask_list[]`: subsystem ids whose codec probe mask Linux
/// overrides; bit 8 (`AZX_FORCE_CODEC_MASK`) forces the codec mask itself.
pub const PROBE_MASK_LIST: &[(PciId, u16)] = &[
    (PciId::new(0x1014, 0x05b7), 0x01),  // Thinkpad Z60
    (PciId::new(0x17aa, 0x2010), 0x01),  // Thinkpad X/T/R60
    (PciId::new(0x17aa, 0x20ac), 0x01),  // Thinkpad X/T/R61
    (PciId::new(0x1028, 0x20ac), 0x01),  // Dell Studio Desktop
    (PciId::new(0x17c0, 0x4085), 0x01),  // Medion MD96630
    (PciId::new(0x1043, 0x1262), 0x103), // ASUS W5Fm
    (PciId::new(0x1046, 0x1262), 0x103), // ASUS W5F
    (PciId::new(0x1558, 0x0351), 0x105), // Schenker Dock 15
    (PciId::new(0x3a21, 0x040d), 0x101), // WinFast VP200 H
];

/// `AZX_FORCE_CODEC_MASK`.
pub const FORCE_CODEC_MASK: u16 = 0x100;

/// `check_probe_mask`: the probe mask for a subsystem id, if listed.
#[must_use]
pub fn probe_mask_quirk(subsystem: PciId) -> Option<u16> {
    PROBE_MASK_LIST
        .iter()
        .find(|(s, _)| *s == subsystem)
        .map(|(_, m)| *m)
}

/// Codecs are addressed by the controller through up to this many
/// `STATESTS` bits; Linux probes at most `max_codecs` of them.
pub const CODEC_SLOTS: u8 = 15;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_lookups() {
        let qemu = board_for(PciId::new(0x8086, 0x2668)).unwrap();
        assert_eq!(qemu.driver, DriverType::Ich);
        assert_eq!(qemu.caps, DriverCaps::INTEL_ICH);
        assert!(qemu.caps.contains(DriverCaps::OLD_SSYNC));
        assert_eq!(qemu.caps.snoop_type(), SnoopType::None);
        let skl = board_for(PciId::new(0x8086, 0xa170)).unwrap();
        assert_eq!(skl.driver, DriverType::Skl);
        assert!(skl.caps.contains(DriverCaps::SEPARATE_STREAM_TAG));
        assert_eq!(skl.caps.snoop_type(), SnoopType::Sch);
        let unknown_intel = board_for(PciId::new(0x8086, 0x0001)).unwrap();
        assert_eq!(unknown_intel.driver, DriverType::Ich);
        assert_eq!(unknown_intel.caps, DriverCaps::NO_ALIGN_BUFSIZE);
        let nv = board_for(PciId::new(0x10de, 0x1234)).unwrap();
        assert_eq!(nv.driver, DriverType::Nvidia);
        assert!(nv.caps.contains(DriverCaps::CORBRP_SELF_CLEAR));
        assert_eq!(nv.caps.snoop_type(), SnoopType::Nvidia);
        assert!(board_for(PciId::new(0x1b36, 0x0010)).is_none());
        assert_eq!(
            board_for(PciId::new(0x1002, 0x437b)).unwrap().driver,
            DriverType::Ati
        );
        assert_eq!(
            board_for(PciId::new(0x1002, 0x437b))
                .unwrap()
                .caps
                .snoop_type(),
            SnoopType::Ati
        );
        assert_eq!(AZX_IDS.len(), 153, "azx_ids minus the CONFIG_SND_CTXFI row");
        assert!(is_denylisted(
            PciId::new(0x1022, 0x1487),
            PciId::new(0x1462, 0xcb60)
        ));
        assert!(!is_denylisted(
            PciId::new(0x1022, 0x1487),
            PciId::new(0x1462, 0x0000)
        ));
        assert!(
            DriverCaps::INTEL_LNL.contains(DriverCaps::INTEL_SKYLAKE | DriverCaps::PIO_COMMANDS)
        );
        assert_eq!(
            DriverCaps::PRESET_NVIDIA.0,
            (1 << 9) | (1 << 28) | (3 << 10)
        );
    }

    #[test]
    fn position_policy() {
        let ich = board_for(PciId::new(0x8086, 0x2668)).unwrap();
        assert_eq!(check_position_fix(ich, None, None), PositionFix::Auto);
        assert_eq!(
            check_position_fix(ich, Some(PciId::new(0x1028, 0x01cc)), None),
            PositionFix::Lpib
        );
        assert_eq!(
            check_position_fix(ich, None, Some(PositionFix::Posbuf)),
            PositionFix::Posbuf
        );
        let via = board_for(PciId::new(0x1106, 0x3288)).unwrap();
        assert_eq!(check_position_fix(via, None, None), PositionFix::ViaCombo);
        let amd = board_for(PciId::new(0x1022, 0x1457)).unwrap();
        assert_eq!(check_position_fix(amd, None, None), PositionFix::Fifo);
        let bdw = board_for(PciId::new(0x8086, 0x160c)).unwrap();
        assert_eq!(check_position_fix(bdw, None, None), PositionFix::Lpib);
        let skl = board_for(PciId::new(0x8086, 0xa170)).unwrap();
        assert_eq!(check_position_fix(skl, None, None), PositionFix::Skl);

        let p = PositionPolicy::assign(PositionFix::Auto, DriverCaps::NONE);
        assert_eq!(p.method, [PositionMethod::Undecided; 2]);
        assert!(p.uses_posbuf());
        let p = PositionPolicy::assign(PositionFix::Lpib, DriverCaps::NONE);
        assert!(!p.uses_posbuf());
        let p = PositionPolicy::assign(PositionFix::Combo, DriverCaps::NONE);
        assert_eq!(p.method, [PositionMethod::Lpib, PositionMethod::Undecided]);
        assert!(p.uses_posbuf());
        let p = PositionPolicy::assign(PositionFix::Skl, skl.caps);
        assert_eq!(p.method, [PositionMethod::Posbuf; 2]);
        assert_eq!(p.delay, [DelayMethod::FromLpib; 2]);
        let p = PositionPolicy::assign(PositionFix::Posbuf, DriverCaps::NONE);
        assert_eq!(p.delay, [DelayMethod::None; 2]);
        let p = PositionPolicy::assign(PositionFix::Fifo, amd.caps);
        assert_eq!(p.method, [PositionMethod::Fifo; 2]);
        assert_eq!(p.delay, [DelayMethod::FromFifo; 2]);

        assert_eq!(
            default_bdl_pos_adj(PciId::new(0x8086, 0x2668), DriverType::Ich),
            1
        );
        assert_eq!(
            default_bdl_pos_adj(PciId::new(0x8086, 0x0f04), DriverType::Pch),
            32
        );
        assert_eq!(
            default_bdl_pos_adj(PciId::new(0x8086, 0x5a98), DriverType::Skl),
            64
        );
        assert_eq!(
            default_bdl_pos_adj(PciId::new(0x8086, 0xa170), DriverType::Skl),
            32
        );
        assert_eq!(
            default_bdl_pos_adj(PciId::new(0x10de, 0x1), DriverType::Nvidia),
            64
        );
        assert_eq!(max_codecs(DriverType::Nvidia), 8);
        assert_eq!(max_codecs(DriverType::Tera), 1);
        assert_eq!(max_codecs(DriverType::Ich), 4);
        assert_eq!(fallback_streams(DriverType::Uli), (6, 5));
        assert_eq!(fallback_streams(DriverType::AtiHdmi), (8, 0));
        assert_eq!(fallback_streams(DriverType::Generic), (4, 4));
        assert_eq!(probe_mask_quirk(PciId::new(0x1043, 0x1262)), Some(0x103));
        assert_eq!(probe_mask_quirk(PciId::new(0x1043, 0x0000)), None);
        assert_eq!(DriverType::Skl.short_name(), "HDA Intel PCH");
    }
}
