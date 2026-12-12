//! What Linux knows about each Intel audio DSP generation: the
//! `struct sof_intel_dsp_desc` rows (`apl.c`, `cnl.c`, `icl.c`, `tgl.c`,
//! `mtl.c`, `lnl.c`, `ptl.c`, `skl.c`) as [`ChipInfo`] values, the
//! per-platform op overrides that differ (`.run`, `.post_fw_run`,
//! `.cl_init`) as data on the row, and the `pci-*.c` device tables keyed
//! on [`PciKey`], resolved once at attach.
//!
//! A row's function pointers (`check_ipc_irq`, `cl_init`,
//! `power_down_dsp`, `disable_interrupts`) collapse into two values: the
//! [`IpcLayout`] (which doorbell registers and bits) and the [`Boot`]
//! flow (cAVS `cl_dsp_init()` or ACE `mtl_dsp_cl_init()`).

use hw::Reg;
use hw::pci::{PciKey, vendor};

use crate::regs::{self, D0i3c, Hfpwrctl, Hfpwrsts, Hipcctl};
use crate::wire::fsr::RomFamily;
use crate::wire::image::{MAN4_FW_HDR_OFFSET, MAN4_FW_HDR_OFFSET_CAVS_1_5};

hw::flags! {
    /// `sof_intel_dsp_desc.quirks` (`shim.h` "Intel quirks").
    pub struct Quirks(u32) {
        /// `SOF_INTEL_PROCEN_FMT_QUIRK`: couple the host and link DMA
        /// (clear `PPCTL.PROCEN`) around the `SD_FORMAT` write.
        PROCEN_FMT = 0, "SOF_INTEL_PROCEN_FMT_QUIRK";
    }
}

/// `enum sof_intel_hw_ip_version`, in Linux's order (comparisons mean
/// what Linux's `<`/`>` mean).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum IpVersion {
    /// `SOF_INTEL_CAVS_1_5`: Skylake, Kabylake.
    Cavs15,
    /// `SOF_INTEL_CAVS_1_5_PLUS`: Apollolake, Geminilake.
    Cavs15Plus,
    /// `SOF_INTEL_CAVS_1_8`: Cannonlake, Coffeelake, Cometlake.
    Cavs18,
    /// `SOF_INTEL_CAVS_2_0`: Icelake, Jasperlake.
    Cavs20,
    /// `SOF_INTEL_CAVS_2_5`: Tigerlake, Alderlake, Raptorlake.
    Cavs25,
    /// `SOF_INTEL_ACE_1_0`: Meteorlake, Arrowlake.
    Ace10,
    /// `SOF_INTEL_ACE_2_0`: Lunarlake.
    Ace20,
    /// `SOF_INTEL_ACE_3_0`: Pantherlake, Wildcatlake.
    Ace30,
}

impl IpVersion {
    /// Which ROM state names apply (`hda_dsp_get_state()`).
    #[must_use]
    pub const fn rom_family(self) -> RomFamily {
        if (self as u8) < (Self::Ace10 as u8) {
            RomFamily::Cavs
        } else {
            RomFamily::Ace
        }
    }

    /// Is this an ACE (MTL and later) DSP?
    #[must_use]
    pub const fn is_ace(self) -> bool {
        (self as u8) >= (Self::Ace10 as u8)
    }
}

/// How the host acknowledges a firmware-initiated message besides
/// writing the busy bit back (`*_ipc_host_done()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TargetAck {
    /// cAVS 1.5 (`hda_dsp_ipc_host_done()`): nothing more; re-enable the
    /// `BUSY` interrupt.
    UnmaskBusy,
    /// cAVS 1.8+ (`cnl_ipc_host_done()`): set `HIPCTDA.DONE` (bit 31).
    SetDone,
    /// ACE (`mtl_ipc_host_done()`): clear `HFIPCXTDA.BUSY` (bit 31).
    ClearBusy,
}

/// The doorbell register layout of a generation (`chip->ipc_req`,
/// `ipc_ack`, `ipc_ctl` and the target side the IRQ threads read).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpcLayout {
    /// `HIPCI`/`HIPCIE`/`HIPCT`/`HIPCTE` (`hda-ipc.c`).
    Cavs15,
    /// `HIPCIDR`/`HIPCIDA`/`HIPCIDD`/`HIPCTDR`/`HIPCTDA`/`HIPCTDD` (`cnl.c`).
    Cavs18,
    /// `HFIPCXIDR`/`HFIPCXIDA`/`HFIPCXIDDY`/`HFIPCXTDR`/`HFIPCXTDA`/
    /// `HFIPCXTDDY` (`mtl.c`).
    Ace,
}

/// The SRAM windows of BAR 4 (`SRAM_WINDOW_OFFSET(0..3)`).
pub const SRAM_WINDOWS: u32 = 4;

/// Bit 31: busy in every request and target register.
pub const IPC_BUSY: u32 = 1 << 31;

impl IpcLayout {
    /// `chip->ipc_req`: the host's doorbell (busy is bit 31).
    #[must_use]
    pub const fn req(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCI,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCIDR,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXIDR,
        }
    }
    /// Where the host's extension word goes (IPC4).
    #[must_use]
    pub const fn req_ext(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCIE,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCIDD,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXIDDY,
        }
    }
    /// `chip->ipc_ack`: the firmware's "done with your message".
    #[must_use]
    pub const fn ack(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCIE,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCIDA,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXIDA,
        }
    }
    /// `chip->ipc_ack_mask`: `HIPCIE_DONE` is bit 30, the others bit 31.
    #[must_use]
    pub const fn ack_done(self) -> u32 {
        match self {
            Self::Cavs15 => 1 << 30,
            Self::Cavs18 | Self::Ace => 1 << 31,
        }
    }
    /// The message bits of the ack register (`HIPCIE_MSG_MASK`,
    /// `HIPCIDA_MSG_MASK`): a cAVS IPC3 reply's extension.
    #[must_use]
    pub const fn ack_msg_mask(self) -> u32 {
        match self {
            Self::Cavs15 => 0x3fff_ffff,
            Self::Cavs18 | Self::Ace => 0x7fff_ffff,
        }
    }
    /// The firmware's doorbell (busy is bit 31).
    #[must_use]
    pub const fn target(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCT,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCTDR,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXTDR,
        }
    }
    /// The firmware's extension word.
    #[must_use]
    pub const fn target_ext(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCTE,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCTDD,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXTDDY,
        }
    }
    /// The bits of the extension word the IRQ thread keeps
    /// (`HIPCTE_MSG_MASK`, `HIPCTDD_MSG_MASK`; ACE keeps all 32).
    #[must_use]
    pub const fn target_ext_mask(self) -> u32 {
        match self {
            Self::Cavs15 => 0x3fff_ffff,
            Self::Cavs18 => 0x7fff_ffff,
            Self::Ace => u32::MAX,
        }
    }
    /// The extra host-done step.
    #[must_use]
    pub const fn target_ack(self) -> TargetAck {
        match self {
            Self::Cavs15 => TargetAck::UnmaskBusy,
            Self::Cavs18 => TargetAck::SetDone,
            Self::Ace => TargetAck::ClearBusy,
        }
    }
    /// The register `*_ipc_host_done()` writes for [`TargetAck`]
    /// (`HIPCTDA`, `HFIPCXTDA`; cAVS 1.5 has none, `HIPCCTL` stands in).
    #[must_use]
    pub const fn target_ack_reg(self) -> Reg<u32> {
        match self {
            Self::Cavs15 => Reg::new(regs::HDA_DSP_REG_HIPCCTL.offset),
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCTDA,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXTDA,
        }
    }
    /// `chip->ipc_ctl`.
    #[must_use]
    pub const fn ctl(self) -> Reg<Hipcctl> {
        match self {
            Self::Cavs15 => regs::HDA_DSP_REG_HIPCCTL,
            Self::Cavs18 => regs::CNL_DSP_REG_HIPCCTL,
            Self::Ace => regs::MTL_DSP_REG_HFIPCXCTL,
        }
    }
}

/// Which `cl_init` and power sequences a generation uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// `cl_dsp_init()`, `hda_dsp_pre_fw_run()`, `hda_dsp_post_fw_run()`,
    /// `hda_power_down_dsp()`: cores through `ADSPCS`.
    Cavs,
    /// `mtl_dsp_cl_init()`, `mtl_dsp_pre_fw_run()`, `mtl_power_down_dsp()`:
    /// the DSP subsystem through `HFDSSCS`/`HFPWRCTL`, the primary core
    /// through `DSP2CXCTL`. `pwr` is the power control/status pair
    /// (`PTL_HFPWRCTL2` after ACE 2.0).
    Ace {
        /// The power-gating control register.
        pwrctl: Reg<Hfpwrctl>,
        /// Its status register.
        pwrsts: Reg<Hfpwrsts>,
    },
    /// `hda_dsp_cl_boot_firmware_skl()` (Skylake, Kabylake): no ROM purge
    /// request; core 0 is enabled and the ROM fed through the code-loader
    /// DMA in the DSP BAR ([`crate::cldma`]), 128 KiB at a time. Pre- and
    /// post-boot and power down as [`Boot::Cavs`]; the SRAM windows at
    /// `0x8000`, `0x2000` apart; no IMR boot, no library loading.
    SklClDma,
}

/// `struct sof_intel_dsp_desc` (the data) plus the op choices that vary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// `platform`.
    pub platform: &'static str,
    /// `hw_ip_version`.
    pub ip: IpVersion,
    /// `cores_num`.
    pub cores_num: u8,
    /// `init_core_mask`: cores running after boot.
    pub init_core_mask: u8,
    /// `host_managed_cores_mask`: cores the host powers.
    pub host_managed_cores_mask: u8,
    /// The doorbell layout.
    pub ipc: IpcLayout,
    /// `rom_status_reg`: the FSR (its error code is the next dword).
    pub rom_status_reg: Reg<u32>,
    /// `rom_init_timeout` (ms).
    pub rom_init_timeout_ms: u32,
    /// `ssp_count`.
    pub ssp_count: u8,
    /// `ssp_base_offset`.
    pub ssp_base_offset: u32,
    /// `d0i3_offset` in BAR 0 (`None`: no D0i3, Skylake).
    pub d0i3: Option<Reg<D0i3c>>,
    /// `quirks`.
    pub quirks: Quirks,
    /// The boot flow.
    pub boot: Boot,
    /// `.run = hda_dsp_cl_boot_firmware_iccmax` (ICL, TGL): a capture
    /// stream runs during the download and the LTR guard band is raised.
    pub iccmax: bool,
    /// `icl_dsp_post_fw_run()`: this core is powered and stalled after
    /// boot unless the firmware runs on LPRO (`ICL_DSP_HPRO_CORE_ID`).
    pub hpro_core: Option<u8>,
    /// `manifest_fw_hdr_offset` for IPC4 images.
    pub man4_fw_hdr_offset: u32,
}

impl ChipInfo {
    /// `SOF_DSP_CORES_MASK(cores_num)`.
    #[must_use]
    pub const fn cores_mask(&self) -> u8 {
        ((1u16 << self.cores_num) - 1) as u8
    }
    /// The ROM error/status code register (`rom_status_reg + 4`).
    #[must_use]
    pub const fn rom_error_reg(&self) -> Reg<u32> {
        Reg::new(self.rom_status_reg.offset + 4)
    }
    /// `get_window_offset(id)` (`hda_dsp_ipc_get_window_offset()`,
    /// `skl_dsp_ipc_get_window_offset()`, `mtl_dsp_ipc_get_window_offset()`).
    #[must_use]
    pub const fn window(&self, id: u32) -> u32 {
        match self.boot {
            Boot::Ace { .. } => regs::mtl_sram_window(id),
            Boot::SklClDma => regs::skl_sram_window(id),
            Boot::Cavs => regs::sram_window(id),
        }
    }
    /// The window an untrusted `FW_READY` names: `None` past the SRAM
    /// windows the BAR maps (four), skipped as Linux skips "No offset for
    /// window".
    #[must_use]
    pub const fn window_of(&self, id: u32) -> Option<u32> {
        if id < SRAM_WINDOWS {
            Some(self.window(id))
        } else {
            None
        }
    }
    /// `get_mailbox_offset()`: where the firmware's first message lands
    /// (`HDA_DSP_MBOX_UPLINK_OFFSET`, `skl_dsp_ipc_get_mailbox_offset()`,
    /// `MTL_DSP_MBOX_UPLINK_OFFSET`: window 0 plus 4 KiB on every chip).
    #[must_use]
    pub const fn mailbox_uplink(&self) -> u32 {
        self.window(0).wrapping_add(regs::MBOX_UPLINK_IN_WINDOW)
    }
    /// `SSP_SSC1` of port `i`.
    #[must_use]
    pub const fn ssp_ssc1(&self, i: u8) -> Reg<u32> {
        Reg::new(
            self.ssp_base_offset as usize
                + i as usize * regs::SSP_DEV_MEM_SIZE
                + regs::SSP_SSC1_OFFSET,
        )
    }
}

const fn cavs(
    platform: &'static str,
    ip: IpVersion,
    cores: u8,
    host: u8,
    ipc: IpcLayout,
    rom_init: u32,
    ssp: (u8, u32),
) -> ChipInfo {
    ChipInfo {
        platform,
        ip,
        cores_num: cores,
        init_core_mask: 1,
        host_managed_cores_mask: host,
        ipc,
        rom_status_reg: regs::HDA_DSP_SRAM_REG_ROM_STATUS,
        rom_init_timeout_ms: rom_init,
        ssp_count: ssp.0,
        ssp_base_offset: ssp.1,
        d0i3: Some(regs::SOF_HDA_VS_D0I3C),
        quirks: Quirks::NONE,
        boot: Boot::Cavs,
        iccmax: false,
        hpro_core: None,
        man4_fw_hdr_offset: MAN4_FW_HDR_OFFSET,
    }
}

const fn ace(
    platform: &'static str,
    ip: IpVersion,
    cores: u8,
    rom: Reg<u32>,
    ssp_base: u32,
) -> ChipInfo {
    let (pwrctl, pwrsts) = if (ip as u8) > (IpVersion::Ace20 as u8) {
        (regs::PTL_HFPWRCTL2, regs::PTL_HFPWRSTS2)
    } else {
        (regs::MTL_HFPWRCTL, regs::MTL_HFPWRSTS)
    };
    ChipInfo {
        platform,
        ip,
        cores_num: cores,
        init_core_mask: 1,
        host_managed_cores_mask: 1,
        ipc: IpcLayout::Ace,
        rom_status_reg: rom,
        rom_init_timeout_ms: 300,
        ssp_count: 3,
        ssp_base_offset: ssp_base,
        d0i3: Some(regs::MTL_HDA_VS_D0I3C),
        quirks: Quirks::NONE,
        boot: Boot::Ace { pwrctl, pwrsts },
        iccmax: false,
        hpro_core: None,
        man4_fw_hdr_offset: MAN4_FW_HDR_OFFSET,
    }
}

/// `APL_SSP_BASE_OFFSET`, `CNL_SSP_BASE_OFFSET`.
const APL_SSP: u32 = 0x2000;
const CNL_SSP: u32 = 0x1_0000;

/// `skl_chip_info` (Skylake, Kabylake): IPC4 only, its own code-loader DMA.
pub const SKL: ChipInfo = ChipInfo {
    rom_status_reg: regs::HDA_DSP_SRAM_REG_ROM_STATUS_SKL,
    d0i3: None,
    boot: Boot::SklClDma,
    man4_fw_hdr_offset: MAN4_FW_HDR_OFFSET_CAVS_1_5,
    ..cavs(
        "skl",
        IpVersion::Cavs15,
        2,
        0b11,
        IpcLayout::Cavs15,
        300,
        (0, 0),
    )
};
/// `apl_chip_info` (Apollolake, Geminilake).
pub const APL: ChipInfo = ChipInfo {
    quirks: Quirks::PROCEN_FMT,
    ..cavs(
        "apl",
        IpVersion::Cavs15Plus,
        2,
        0b11,
        IpcLayout::Cavs15,
        150,
        (6, APL_SSP),
    )
};
/// `cnl_chip_info` (Cannonlake, Coffeelake, Cometlake).
pub const CNL: ChipInfo = cavs(
    "cnl",
    IpVersion::Cavs18,
    4,
    0b1111,
    IpcLayout::Cavs18,
    300,
    (3, CNL_SSP),
);
/// `jsl_chip_info` (Jasperlake, Icelake-N): two cores, CNL ops.
pub const JSL: ChipInfo = cavs(
    "jsl",
    IpVersion::Cavs20,
    2,
    0b11,
    IpcLayout::Cavs18,
    300,
    (6, CNL_SSP),
);
/// `icl_chip_info` (Icelake): ICCMAX download, core 3 held for HPRO.
pub const ICL: ChipInfo = ChipInfo {
    iccmax: true,
    hpro_core: Some(3),
    ..cavs(
        "icl",
        IpVersion::Cavs20,
        4,
        0b1111,
        IpcLayout::Cavs18,
        300,
        (6, CNL_SSP),
    )
};
/// `tgl_chip_info` (Tigerlake, Alderlake-P/M/N, Raptorlake-P/M).
pub const TGL: ChipInfo = ChipInfo {
    iccmax: true,
    ..cavs(
        "tgl",
        IpVersion::Cavs25,
        4,
        0b1,
        IpcLayout::Cavs18,
        300,
        (3, CNL_SSP),
    )
};
/// `tglh_chip_info` (Tigerlake-H).
pub const TGLH: ChipInfo = ChipInfo {
    cores_num: 2,
    ..TGL
};
/// `ehl_chip_info` (Elkhartlake).
pub const EHL: ChipInfo = ChipInfo {
    platform: "ehl",
    ..TGL
};
/// `adls_chip_info` (Alderlake-S, Raptorlake-S).
pub const ADLS: ChipInfo = ChipInfo {
    platform: "adl",
    cores_num: 2,
    ..TGL
};
/// `mtl_chip_info` (Meteorlake, Arrowlake).
pub const MTL: ChipInfo = ace(
    "mtl",
    IpVersion::Ace10,
    3,
    regs::MTL_DSP_REG_HFFLGPXQWY,
    CNL_SSP,
);
/// `arl_s_chip_info` (Arrowlake-S).
pub const ARL_S: ChipInfo = ChipInfo {
    platform: "arl",
    cores_num: 2,
    ..MTL
};
/// `lnl_chip_info` (Lunarlake).
pub const LNL: ChipInfo = ace("lnl", IpVersion::Ace20, 5, regs::LNL_DSP_REG_HFDSC, 0);
/// `ptl_chip_info` (Pantherlake).
pub const PTL: ChipInfo = ace("ptl", IpVersion::Ace30, 5, regs::LNL_DSP_REG_HFDSC, 0);
/// `wcl_chip_info` (Wildcatlake).
pub const WCL: ChipInfo = ChipInfo {
    platform: "wcl",
    cores_num: 3,
    ..PTL
};

/// The IPC versions a device speaks (`ipc_supported_mask`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpcType {
    /// `SOF_IPC_TYPE_3`.
    Ipc3,
    /// `SOF_IPC_TYPE_4`.
    Ipc4,
}

/// A `struct sof_dev_desc` as the host side needs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The descriptor's name (`bxt_desc` is `"bxt"`, `adl_desc` `"adl"`).
    pub name: &'static str,
    /// `chip_info`.
    pub chip: &'static ChipInfo,
    /// `ipc_supported_mask & BIT(SOF_IPC_TYPE_3)`.
    pub ipc3: bool,
    /// `ipc_default`.
    pub ipc_default: IpcType,
}

impl Board {
    /// Does the board speak `ipc`?
    #[must_use]
    pub const fn supports(&self, ipc: IpcType) -> bool {
        match ipc {
            IpcType::Ipc3 => self.ipc3,
            IpcType::Ipc4 => true,
        }
    }
}

const fn b3(name: &'static str, chip: &'static ChipInfo) -> Board {
    Board {
        name,
        chip,
        ipc3: true,
        ipc_default: IpcType::Ipc3,
    }
}
const fn b4(name: &'static str, chip: &'static ChipInfo) -> Board {
    Board {
        name,
        chip,
        ipc3: false,
        ipc_default: IpcType::Ipc4,
    }
}

/// The `sof_pci_ids` of `pci-skl.c` .. `pci-ptl.c`, with the
/// `PCI_DEVICE_ID_INTEL_HDA_*` values of `pci_ids.h`.
pub const PCI_TABLE: &[(u16, Board)] = &[
    (0x9d70, b4("skl", &SKL)),     // HDA_SKL_LP
    (0x9d71, b4("kbl", &SKL)),     // HDA_KBL_LP
    (0x5a98, b3("bxt", &APL)),     // HDA_APL
    (0x3198, b3("glk", &APL)),     // HDA_GLK
    (0x9dc8, b3("cnl", &CNL)),     // HDA_CNL_LP
    (0xa348, b3("cfl", &CNL)),     // HDA_CNL_H
    (0x02c8, b3("cml", &CNL)),     // HDA_CML_LP
    (0x06c8, b3("cml", &CNL)),     // HDA_CML_H
    (0xa3f0, b3("cml", &CNL)),     // HDA_CML_S
    (0x34c8, b3("icl", &ICL)),     // HDA_ICL_LP
    (0x3dc8, b3("icl", &ICL)),     // HDA_ICL_H
    (0x38c8, b3("jsl", &JSL)),     // HDA_ICL_N
    (0x4dc8, b3("jsl", &JSL)),     // HDA_JSL_N
    (0xa0c8, b3("tgl", &TGL)),     // HDA_TGL_LP
    (0x43c8, b3("tglh", &TGLH)),   // HDA_TGL_H
    (0x4b55, b3("ehl", &EHL)),     // HDA_EHL_0
    (0x4b58, b3("ehl", &EHL)),     // HDA_EHL_3
    (0x7ad0, b3("adls", &ADLS)),   // HDA_ADL_S
    (0x7a50, b3("rpls", &ADLS)),   // HDA_RPL_S
    (0x51c8, b3("adl", &TGL)),     // HDA_ADL_P
    (0x51c9, b3("adl", &TGL)),     // HDA_ADL_PS
    (0x51ca, b3("rpl", &TGL)),     // HDA_RPL_P_0
    (0x51cb, b3("rpl", &TGL)),     // HDA_RPL_P_1
    (0x51cc, b3("adl", &TGL)),     // HDA_ADL_M
    (0x51cd, b3("adl", &TGL)),     // HDA_ADL_PX
    (0x51ce, b3("rpl", &TGL)),     // HDA_RPL_M
    (0x51cf, b3("rpl", &TGL)),     // HDA_RPL_PX
    (0x54c8, b3("adln", &TGL)),    // HDA_ADL_N
    (0x7e28, b4("mtl", &MTL)),     // HDA_MTL
    (0x7f50, b4("arl_s", &ARL_S)), // HDA_ARL_S
    (0x7728, b4("arl", &MTL)),     // HDA_ARL
    (0xa828, b4("lnl", &LNL)),     // HDA_LNL_P
    (0xe428, b4("ptl", &PTL)),     // HDA_PTL
    (0xe328, b4("ptl", &PTL)),     // HDA_PTL_H
    (0x4d28, b4("wcl", &WCL)),     // HDA_WCL
];

/// The class codes `hda_dsp_probe_early()` accepts: `0x040100` (the DSP
/// is present) and `0x040380` (DSP or legacy). `0x040300` means the DSP is
/// not enabled on this platform.
#[must_use]
pub const fn dsp_class(class: u32) -> bool {
    class == 0x04_0100 || class == 0x04_0380
}

/// `quirks_for`: the device's quirk flags (its chip row's), empty when no
/// table binds it.
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    board_for(key).map_or(Quirks::NONE, |b| b.chip.quirks)
}

/// `board_for`: the device's row, when Linux's tables bind it and the
/// class says a DSP is there.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != vendor::INTEL || !dsp_class(key.class) {
        return None;
    }
    PCI_TABLE
        .iter()
        .find(|(d, _)| *d == key.id.device)
        .map(|(_, b)| *b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::PciId;

    fn key(dev: u16, class: u32) -> PciKey {
        PciKey {
            class,
            ..PciKey::new(PciId::new(vendor::INTEL, dev))
        }
    }

    #[test]
    fn table_rows() {
        let b = board_for(key(0xa0c8, 0x04_0380)).unwrap();
        assert_eq!(b.chip.platform, "tgl");
        assert_eq!(b.ipc_default, IpcType::Ipc3);
        assert!(b.chip.iccmax);
        assert_eq!(b.chip.host_managed_cores_mask, 1);
        assert_eq!(board_for(key(0xa0c8, 0x04_0300)), None);
        assert_eq!(board_for(key(0x1234, 0x04_0100)), None);
        let m = board_for(key(0x7e28, 0x04_0100)).unwrap();
        assert_eq!(m.chip.ipc, IpcLayout::Ace);
        assert!(!m.supports(IpcType::Ipc3));
        assert_eq!(m.chip.window(1), 0x0018_8000);
        assert_eq!(m.chip.rom_error_reg().offset, 0x0016_3204);
        let p = board_for(key(0xe428, 0x04_0100)).unwrap();
        assert!(matches!(p.chip.boot, Boot::Ace { pwrctl, .. } if pwrctl.offset == 0x1d20));
        let l = board_for(key(0xa828, 0x04_0100)).unwrap();
        assert!(matches!(l.chip.boot, Boot::Ace { pwrctl, .. } if pwrctl.offset == 0x1d18));
        assert_eq!(APL.rom_init_timeout_ms, 150);
        assert!(APL.quirks.contains(Quirks::PROCEN_FMT));
        assert_eq!(quirks_for(key(0x3198, 0x04_0100)), Quirks::PROCEN_FMT);
        assert_eq!(quirks_for(key(0x9dc8, 0x04_0100)), Quirks::NONE);
        assert_eq!(CNL.cores_mask(), 0xf);
        assert_eq!(CNL.ssp_ssc1(2).offset, 0x12004);
        assert_eq!(SKL.man4_fw_hdr_offset, 0x284);
        // get_mailbox_offset() / get_window_offset(): skl.c's
        // SRAM_MEMORY_WINDOW_BASE + 0x2000 * id, the cAVS and ACE windows.
        assert_eq!(
            (SKL.mailbox_uplink(), SKL.window(1), SKL.window(3)),
            (0x9000, 0xa000, 0xe000)
        );
        assert_eq!(TGL.mailbox_uplink(), regs::HDA_DSP_MBOX_UPLINK_OFFSET);
        assert_eq!(MTL.mailbox_uplink(), regs::MTL_DSP_MBOX_UPLINK_OFFSET);
        assert_eq!(APL.window(1), 0xa_0000);
        assert_eq!(TGL.window_of(3), Some(0xe0000));
        assert_eq!(TGL.window_of(4), None);
        assert_eq!(MTL.window_of(u32::MAX), None);
        assert!(IpVersion::Cavs25 < IpVersion::Ace10);
        assert_eq!(IpVersion::Ace20.rom_family(), RomFamily::Ace);
    }

    #[test]
    fn every_id_is_unique() {
        for (i, (a, _)) in PCI_TABLE.iter().enumerate() {
            assert!(PCI_TABLE[i + 1..].iter().all(|(b, _)| a != b), "{a:#x}");
        }
    }

    #[test]
    fn layouts_match_linux() {
        assert_eq!(IpcLayout::Cavs15.req().offset, 0x48);
        assert_eq!(IpcLayout::Cavs15.ack().offset, 0x4c);
        assert_eq!(IpcLayout::Cavs18.req().offset, 0xd0);
        assert_eq!(IpcLayout::Cavs18.target_ext().offset, 0xc8);
        assert_eq!(IpcLayout::Ace.ack().offset, 0x73214);
        assert_eq!(IpcLayout::Ace.ctl().offset, 0x73228);
        assert_eq!(IpcLayout::Cavs15.ack_done(), 1 << 30);
    }
}
