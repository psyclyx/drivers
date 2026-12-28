//! The per-chip table (`ath11k_hw_params[]` in `core.c`, the `*_regs`
//! tables of `hw.c`, the CE tables of `ce.c`/`hw.c`, the MSI tables of
//! `pcic.c`; ath12k's `wifi7/hw.c`, `wifi7/ce.c`, `wifi7/hal_*.c`) as
//! [`Chip`] rows, and the PCI id table (`ath11k_pci_id_table`,
//! `ath12k_wifi7_pci_id_table`) with the SoC-version ladder of
//! `ath11k_pci_probe()` as [`identify`].
//!
//! Only the columns the transport reads are here: Copy Engine and HAL
//! SRNG layout, windowing, shadow registers, credit flow, the MHI channel
//! table, the PCIe link fix-ups and the QMI service instance. Columns of
//! the MAC and data path (`rxdma1_enable`, `hal_params`, rx descriptor
//! ops, ...) are the MAC layer's and are not carried.
//!
//! ath12k chips are rows of the same table where the shape matches
//! (Copy Engine descriptors, SRNG register blocks, HTC, the window): the
//! differences are values (`window_reg`, `static_window_map`, the MHI
//! alias, more CEs), not code.

use hw::pci::{PciKey, vendor};

use crate::regs::{WINDOW_REG_ADDRESS_QCC2072, soc};
use crate::window::WindowMap;
use crate::wire::board::Search;
use crate::wire::ce::{CE_ATTR_DIS_INTR, CePipeConfig, PipeDir, ServiceToPipe};
use crate::wire::htc::svc;

/// Which driver generation the row comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// `drivers/net/wireless/ath/ath11k` (802.11ax).
    Ath11k,
    /// `drivers/net/wireless/ath/ath12k` (802.11be).
    Ath12k,
    /// Qualcomm's vendor driver for a chip mainline has no row for: the
    /// ring and register shapes of ath12k, booted as `cnss2` does it.
    Cnss,
}

impl Family {
    /// The 802.11be ring numbering, shadow-register count and
    /// `shadow_reg_v3` list (ath12k, and `hal_internal.h` / `cnss2` for
    /// the same chips).
    #[must_use]
    pub const fn is_be(self) -> bool {
        matches!(self, Self::Ath12k | Self::Cnss)
    }
}

/// `enum ath11k_hw_rev` / `enum ath12k_hw_rev`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HwRev {
    /// `ATH11K_HW_IPQ8074` (AHB).
    Ipq8074,
    /// `ATH11K_HW_QCA6390_HW20`.
    Qca6390Hw20,
    /// `ATH11K_HW_QCN9074_HW10`.
    Qcn9074Hw10,
    /// `ATH11K_HW_WCN6855_HW20`.
    Wcn6855Hw20,
    /// `ATH11K_HW_WCN6855_HW21`.
    Wcn6855Hw21,
    /// `ATH11K_HW_QCA2066_HW21`.
    Qca2066Hw21,
    /// `ATH11K_HW_QCA6698AQ_HW21`.
    Qca6698aqHw21,
    /// `ATH12K_HW_QCN9274_HW10`.
    Qcn9274Hw10,
    /// `ATH12K_HW_QCN9274_HW20`.
    Qcn9274Hw20,
    /// `ATH12K_HW_WCN7850_HW20`.
    Wcn7850Hw20,
    /// `ATH12K_HW_QCC2072_HW10`.
    Qcc2072Hw10,
    /// Peach v2 (WCN786x; `PEACH_V2`, vendor driver only).
    PeachHw20,
}

/// How the host reaches the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bus {
    /// PCIe with MHI.
    Pci,
    /// AHB (SoC-integrated); not driven by this crate.
    Ahb,
}

/// The `struct ath11k_hw_regs` columns the transport uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HalRegs {
    /// `hal_seq_wcss_umac_ce0_src_reg`.
    pub ce0_src: u32,
    /// `hal_seq_wcss_umac_ce0_dst_reg`.
    pub ce0_dst: u32,
    /// `hal_seq_wcss_umac_ce1_src_reg` (the per-CE stride is `ce1_src - ce0_src`).
    pub ce1_src: u32,
    /// `hal_seq_wcss_umac_ce1_dst_reg`.
    pub ce1_dst: u32,
    /// `hal_shadow_base_addr` (zero: none).
    pub shadow_base: u32,
    /// `pcie_qserdes_sysclk_en_sel`.
    pub pcie_qserdes_sysclk_en_sel: u32,
    /// `pcie_pcs_osc_dtct_config_base`.
    pub pcie_pcs_osc_dtct_config_base: u32,
    /// `hal_reo1_ring_hp` (R2 group of REO2SW1).
    pub reo1_ring_hp: u32,
    /// `hal_reo2_ring_hp`.
    pub reo2_ring_hp: u32,
    /// `hal_reo_tcl_ring_hp`.
    pub reo_tcl_ring_hp: u32,
    /// `hal_sw2reo_ring_hp`.
    pub sw2reo_ring_hp: u32,
    /// `hal_reo_cmd_ring_hp`.
    pub reo_cmd_ring_hp: u32,
    /// `hal_reo_status_hp`.
    pub reo_status_hp: u32,
}

impl HalRegs {
    /// The CE register stride (`reg_size` of the CE SRNG types).
    #[must_use]
    pub const fn ce_stride(&self) -> u32 {
        self.ce1_src - self.ce0_src
    }
}

/// `struct ce_attr`: one host CE pipe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CeAttr {
    /// `flags` (`CE_ATTR_*`).
    pub flags: u32,
    /// `src_nentries` (host → target; 0: none).
    pub src_nentries: u32,
    /// `src_sz_max`: largest send, and the receive buffer size.
    pub src_sz_max: u32,
    /// `dest_nentries` (target → host; 0: none).
    pub dest_nentries: u32,
}

impl CeAttr {
    const fn src(n: u32, sz: u32) -> Self {
        Self {
            flags: 0,
            src_nentries: n,
            src_sz_max: sz,
            dest_nentries: 0,
        }
    }
    const fn dst(n: u32, sz: u32) -> Self {
        Self {
            flags: 0,
            src_nentries: 0,
            src_sz_max: sz,
            dest_nentries: n,
        }
    }
    const fn none(flags: u32) -> Self {
        Self {
            flags,
            src_nentries: 0,
            src_sz_max: 0,
            dest_nentries: 0,
        }
    }
    const fn nointr(self) -> Self {
        Self {
            flags: self.flags | CE_ATTR_DIS_INTR,
            ..self
        }
    }
    /// The pipe raises no interrupt (`CE_ATTR_DIS_INTR`).
    #[must_use]
    pub const fn polled(&self) -> bool {
        self.flags & CE_ATTR_DIS_INTR != 0
    }
}

/// One `struct ath11k_msi_user`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsiUser {
    /// "MHI", "CE", "WAKE", "DP".
    pub name: &'static str,
    /// Vectors.
    pub num_vectors: u32,
    /// First vector.
    pub base_vector: u32,
}

/// `struct ath11k_msi_config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsiConfig {
    /// `total_vectors`.
    pub total_vectors: u32,
    /// `users`.
    pub users: &'static [MsiUser],
}

impl MsiConfig {
    /// `ath11k_pcic_get_user_msi_assignment()`.
    #[must_use]
    pub fn user(&self, name: &str) -> Option<MsiUser> {
        self.users.iter().copied().find(|u| u.name == name)
    }
}

/// The MHI controller table a chip uses (`ath11k_mhi_config_*`,
/// `ath12k_wifi7_mhi_config_*`); [`crate::mhi_cfg`] turns it into an
/// `mhi::ControllerConfig`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MhiTable {
    /// `ath11k_mhi_config_qca6390` (also WCN6855, QCA2066, QCA6698AQ).
    Qca6390,
    /// `ath11k_mhi_config_qcn9074`.
    Qcn9074,
    /// `ath12k_wifi7_mhi_config_wcn7850`.
    Wcn7850,
    /// `ath12k_wifi7_mhi_config_qcn9274`.
    Qcn9274,
    /// `cnss2`'s `cnss_mhi_config_no_diag` without the satellite channels.
    Peach,
}

/// What the firmware is given before it runs: Linux's calibration-data
/// rule for a chip (`ath11k_qmi_load_bdf_qmi()`, ath12k's `download_calib`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalData {
    /// ath11k: after a `BIN` board file (not ELF), the EEPROM request or
    /// the `caldata` file; a failure fails the boot.
    WhenBin,
    /// ath12k `download_calib`: tried after the board data, a failure only
    /// warned about.
    Optional,
    /// ath12k without `download_calib`.
    Never,
}

/// Whether the firmware is given the auxiliary microcode (`AUX_UC_INFO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuxUc {
    /// No such image.
    Never,
    /// ath12k `download_aux_ucode`.
    Always,
    /// `cnss_is_aux_support_enabled()`: when `CAP`'s `fw_caps` says so.
    WhenCapable,
}

/// The QMI firmware-boot columns of a row (`hw_params` and `pci.c`
/// probe choices that shape `HOST_CAP`, the memory answer and the
/// downloads).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwBoot {
    /// `fw_mem_mode` (ath11k) / `target_mem_mode` (ath12k): `HOST_CAP`'s
    /// `mem_cfg_mode`.
    pub fw_mem_mode: u8,
    /// `global_reset` (ath11k): `PLATFORM_CAP_PCIE_GLOBAL_RESET` in `nm_modem`.
    pub global_reset: bool,
    /// `supports_regdb` (ath11k; failure ignored). ath12k always sends the
    /// regulatory database and fails without it.
    pub supports_regdb: bool,
    /// `fw.board_size`: the most board or calibration data sent.
    pub board_size: u32,
    /// `fw_wmi_diag_event` (ath11k): `WLAN_INI` before `WLAN_CFG`; ath12k
    /// always sends it.
    pub wlan_ini: bool,
    /// `cbcal_restart_fw`: `FW_READY` is ignored, `FW_INIT_DONE` starts
    /// the firmware.
    pub cbcal_restart_fw: bool,
    /// The calibration-data rule.
    pub caldata: CalData,
    /// `ab->id.bdf_search`.
    pub bdf_search: Search,
    /// `qmi_cnss_feature_bitmap` (ath12k `HOST_CAP` `feature_list`).
    pub feature_list: u64,
    /// `qmi_max_chunk_size` (ath12k): a failed allocation of a bigger
    /// segment is answered "delayed".
    pub qmi_max_chunk_size: u32,
    /// `def_num_link` (ath12k): radios when `PHY_CAP` says nothing.
    pub def_num_link: u8,
    /// `max_mlo_peer` (ath12k).
    pub max_mlo_peer: u16,
    /// Whether the auxiliary microcode follows the M3 image.
    pub aux_uc: AuxUc,
}

/// An ath11k PCIe row: QCA6390 and the WCN6855 family set `global_reset`
/// and `fw_wmi_diag_event`; QCN9074 neither, and restarts after cold-boot
/// calibration.
const fn ath11k_boot(fw_mem_mode: u8, qca6390_like: bool, regdb: bool, search: Search) -> FwBoot {
    FwBoot {
        fw_mem_mode,
        global_reset: qca6390_like,
        supports_regdb: regdb,
        board_size: 256 * 1024,
        wlan_ini: qca6390_like,
        cbcal_restart_fw: !qca6390_like,
        caldata: CalData::WhenBin,
        bdf_search: search,
        feature_list: 0,
        qmi_max_chunk_size: 0,
        def_num_link: 0,
        max_mlo_peer: 0,
        aux_uc: AuxUc::Never,
    }
}

/// `CNSS_WLAN_EN_SUPPORT_V01`: the host switches WLAN_EN itself.
const CNSS_WLAN_EN_SUPPORT: u64 = 1 << 2;
/// `CNSS_AUX_UC_SUPPORT_V01`.
const CNSS_AUX_UC_SUPPORT: u64 = 1 << 6;
/// `CNSS_QDSS_CFG_MISS_V01`.
const CNSS_QDSS_CFG_MISS: u64 = 1 << 3;
/// `CNSS_PCIE_PERST_NO_PULL_V01`.
const CNSS_PCIE_PERST_NO_PULL: u64 = 1 << 4;

/// QCA6390 hw2.0.
pub const BOOT_QCA6390: FwBoot = ath11k_boot(0, true, false, Search::Default);
/// QCN9074 hw1.0 (`fw_mem_mode = 2`, `cbcal_restart_fw`).
pub const BOOT_QCN9074: FwBoot = ath11k_boot(2, false, false, Search::Default);
/// WCN6855 hw2.0/2.1, QCA2066, QCA6698AQ (`ATH11K_BDF_SEARCH_BUS_AND_BOARD`).
pub const BOOT_WCN6855: FwBoot = ath11k_boot(0, true, true, Search::BusAndBoard);
/// IPQ8074 (AHB; not driven).
pub const BOOT_IPQ8074: FwBoot = FwBoot {
    global_reset: false,
    wlan_ini: false,
    cbcal_restart_fw: true,
    ..BOOT_QCA6390
};
/// ath12k WCN7850 hw2.0.
pub const BOOT_WCN7850: FwBoot = FwBoot {
    fw_mem_mode: 0,
    global_reset: true,
    supports_regdb: true,
    board_size: 256 * 1024,
    wlan_ini: true,
    cbcal_restart_fw: false,
    caldata: CalData::Never,
    bdf_search: Search::BusAndBoard,
    feature_list: CNSS_QDSS_CFG_MISS | CNSS_PCIE_PERST_NO_PULL,
    qmi_max_chunk_size: 512 * 1024,
    def_num_link: 2,
    max_mlo_peer: 32,
    aux_uc: AuxUc::Never,
};
/// ath12k QCC2072 hw1.0.
pub const BOOT_QCC2072: FwBoot = FwBoot {
    feature_list: CNSS_QDSS_CFG_MISS | CNSS_PCIE_PERST_NO_PULL | CNSS_AUX_UC_SUPPORT,
    aux_uc: AuxUc::Always,
    ..BOOT_WCN7850
};
/// Peach v2, from `cnss2` (`qmi.c`, `main.c`, `power.c`). The host does not
/// restore the calibration database from an RDDM dump, so
/// `CNSS_CALDB_RDDM_REUSE_SUPPORT_V01` is not claimed.
pub const BOOT_PEACH: FwBoot = FwBoot {
    global_reset: false,
    feature_list: CNSS_WLAN_EN_SUPPORT | CNSS_AUX_UC_SUPPORT,
    // cnss_pci_alloc_fw_mem() has no fallback to smaller chunks.
    qmi_max_chunk_size: u32::MAX,
    aux_uc: AuxUc::WhenCapable,
    ..BOOT_WCN7850
};
/// ath12k QCN9274 hw1.0/2.0.
pub const BOOT_QCN9274: FwBoot = FwBoot {
    global_reset: false,
    caldata: CalData::Optional,
    bdf_search: Search::Default,
    feature_list: CNSS_QDSS_CFG_MISS,
    qmi_max_chunk_size: 2 * 1024 * 1024,
    def_num_link: 0,
    max_mlo_peer: 256,
    ..BOOT_WCN7850
};

/// One row of the per-chip table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// `name`.
    pub name: &'static str,
    /// `hw_rev`.
    pub rev: HwRev,
    /// Driver generation.
    pub family: Family,
    /// Bus.
    pub bus: Bus,
    /// `fw.dir`: the firmware directory under `ath11k/` or `ath12k/`.
    pub fw_dir: &'static str,
    /// `max_radios`.
    pub max_radios: u8,
    /// `internal_sleep_clock`.
    pub internal_sleep_clock: bool,
    /// `regs`.
    pub regs: &'static HalRegs,
    /// `qmi_service_ins_id`.
    pub qmi_service_ins_id: u8,
    /// `host_ce_config` (`ce_count` entries).
    pub host_ce: &'static [CeAttr],
    /// `target_ce_config` (`target_ce_count` entries).
    pub target_ce: &'static [CePipeConfig],
    /// `svc_to_ce_map` (without the zero terminator).
    pub svc_map: &'static [ServiceToPipe],
    /// `single_pdev_only`.
    pub single_pdev_only: bool,
    /// `supports_shadow_regs`.
    pub supports_shadow_regs: bool,
    /// `fix_l1ss`.
    pub fix_l1ss: bool,
    /// `credit_flow`: HTC credit flow control on the WMI endpoints.
    pub credit_flow: bool,
    /// `m3_fw_support`.
    pub m3_fw_support: bool,
    /// `static_window_map`.
    pub static_window_map: bool,
    /// `window_reg_addr`.
    pub window_reg: usize,
    /// The CE block used for static windowing (`HAL_CE_WFSS_CE_REG_BASE` or
    /// `HAL_SEQ_WCSS_UMAC_CE0_SRC_REG`).
    pub ce_window_base: u32,
    /// ath12k's MHI alias in window 1.
    pub mhi_alias: bool,
    /// The MHI controller table.
    pub mhi: MhiTable,
    /// The MSI vector plan.
    pub msi: &'static MsiConfig,
    /// `pci_ops->wakeup` exists: SoC accesses beyond
    /// [`ACCESS_ALWAYS_OFF`](crate::regs::ACCESS_ALWAYS_OFF) take an MHI
    /// wake vote once firmware is up (QCA6390 family, WCN7850).
    pub wake_for_access: bool,
    /// `MHI_TIMEOUT_DEFAULT_MS` (20 s ath11k, 90 s ath12k).
    pub mhi_timeout_ms: u32,
    /// `rddm_size`: the crash dump the BHIe RDDM table must hold.
    pub rddm_size: usize,
    /// `gcc_gcc_pcie_hot_rst`.
    pub gcc_gcc_pcie_hot_rst: u32,
    /// The caller cuts the chip's power between boots (`cnss2` drops
    /// WLAN_EN), so power-up and power-down run no software reset.
    pub power_cycled: bool,
    /// The QMI firmware-boot columns.
    pub boot: FwBoot,
}

impl Chip {
    /// The window layout.
    #[must_use]
    pub const fn window_map(&self) -> WindowMap {
        WindowMap {
            static_map: self.static_window_map,
            umac_base: soc::HAL_SEQ_WCSS_UMAC_OFFSET,
            ce_base: self.ce_window_base,
            mhi_alias: self.mhi_alias,
        }
    }

    /// `ce_count`.
    #[must_use]
    pub const fn ce_count(&self) -> usize {
        self.host_ce.len()
    }

    /// `ath11k_pcic_map_service_to_pipe()`: `(ul_pipe, dl_pipe)`.
    #[must_use]
    pub fn service_pipes(&self, service: u16) -> Option<(u8, u8)> {
        let (mut ul, mut dl) = (None, None);
        for e in self.svc_map.iter().filter(|e| e.service == service) {
            match e.dir {
                PipeDir::In => dl = Some(e.pipe),
                PipeDir::Out => ul = Some(e.pipe),
                PipeDir::InOut => {
                    dl = Some(e.pipe);
                    ul = Some(e.pipe);
                }
                PipeDir::None | PipeDir::InOutH2h => {}
            }
        }
        Some((ul?, dl?))
    }
}

// ---------------------------------------------------------------------
// The tables.
// ---------------------------------------------------------------------

/// `ath11k_msi_config[]` for the 32-vector chips (and ath12k's
/// `ath12k_wifi7_msi_config[0]`).
pub static MSI_32: MsiConfig = MsiConfig {
    total_vectors: 32,
    users: &[
        MsiUser {
            name: "MHI",
            num_vectors: 3,
            base_vector: 0,
        },
        MsiUser {
            name: "CE",
            num_vectors: 10,
            base_vector: 3,
        },
        MsiUser {
            name: "WAKE",
            num_vectors: 1,
            base_vector: 13,
        },
        MsiUser {
            name: "DP",
            num_vectors: 18,
            base_vector: 14,
        },
    ],
};

/// `ath11k_msi_config[]` for QCN9074.
pub static MSI_QCN9074: MsiConfig = MsiConfig {
    total_vectors: 16,
    users: &[
        MsiUser {
            name: "MHI",
            num_vectors: 3,
            base_vector: 0,
        },
        MsiUser {
            name: "CE",
            num_vectors: 5,
            base_vector: 3,
        },
        MsiUser {
            name: "DP",
            num_vectors: 8,
            base_vector: 8,
        },
    ],
};

/// `msi_config_one_msi`: the fallback when only one vector is granted.
pub static MSI_ONE: MsiConfig = MsiConfig {
    total_vectors: 1,
    users: &[
        MsiUser {
            name: "MHI",
            num_vectors: 3,
            base_vector: 0,
        },
        MsiUser {
            name: "CE",
            num_vectors: 1,
            base_vector: 0,
        },
        MsiUser {
            name: "WAKE",
            num_vectors: 1,
            base_vector: 0,
        },
        MsiUser {
            name: "DP",
            num_vectors: 1,
            base_vector: 0,
        },
    ],
};

/// `ipq8074_regs`.
pub static IPQ8074_REGS: HalRegs = HalRegs {
    ce0_src: 0x00a0_0000,
    ce0_dst: 0x00a0_1000,
    ce1_src: 0x00a0_2000,
    ce1_dst: 0x00a0_3000,
    shadow_base: 0,
    pcie_qserdes_sysclk_en_sel: 0,
    pcie_pcs_osc_dtct_config_base: 0,
    reo1_ring_hp: 0x3038,
    reo2_ring_hp: 0x3040,
    reo_tcl_ring_hp: 0x3058,
    sw2reo_ring_hp: 0x3028,
    reo_cmd_ring_hp: 0x3020,
    reo_status_hp: 0x3070,
};

/// `qca6390_regs`.
pub static QCA6390_REGS: HalRegs = HalRegs {
    ce0_src: 0x00a0_0000,
    ce0_dst: 0x00a0_1000,
    ce1_src: 0x00a0_2000,
    ce1_dst: 0x00a0_3000,
    shadow_base: 0x8fc,
    pcie_qserdes_sysclk_en_sel: 0x01e0_c0ac,
    pcie_pcs_osc_dtct_config_base: 0x01e0_c628,
    reo1_ring_hp: 0x3030,
    reo2_ring_hp: 0x3038,
    reo_tcl_ring_hp: 0x3050,
    sw2reo_ring_hp: 0x3028,
    reo_cmd_ring_hp: 0x3020,
    reo_status_hp: 0x3068,
};

/// `qcn9074_regs`.
pub static QCN9074_REGS: HalRegs = HalRegs {
    ce0_src: 0x01b8_0000,
    ce0_dst: 0x01b8_1000,
    ce1_src: 0x01b8_2000,
    ce1_dst: 0x01b8_3000,
    shadow_base: 0,
    pcie_qserdes_sysclk_en_sel: 0x01e0_e0a8,
    pcie_pcs_osc_dtct_config_base: 0x01e0_f45c,
    reo1_ring_hp: 0x3038,
    reo2_ring_hp: 0x3040,
    reo_tcl_ring_hp: 0x3058,
    sw2reo_ring_hp: 0x3028,
    reo_cmd_ring_hp: 0x3020,
    reo_status_hp: 0x3070,
};

/// `wcn6855_regs`.
pub static WCN6855_REGS: HalRegs = HalRegs {
    ce0_src: 0x01b8_0000,
    ce0_dst: 0x01b8_1000,
    ce1_src: 0x01b8_2000,
    ce1_dst: 0x01b8_3000,
    shadow_base: 0x8fc,
    pcie_qserdes_sysclk_en_sel: 0x01e0_c0ac,
    pcie_pcs_osc_dtct_config_base: 0x01e0_c628,
    reo1_ring_hp: 0x3030,
    reo2_ring_hp: 0x3038,
    reo_tcl_ring_hp: 0x3060,
    sw2reo_ring_hp: 0x3028,
    reo_cmd_ring_hp: 0x3020,
    reo_status_hp: 0x3078,
};

/// ath12k `wcn7850_regs` (CE and PCIe columns; `hal_wcn7850.c`).
pub static WCN7850_REGS: HalRegs = WCN7850_REGS_BASE;

const WCN7850_REGS_BASE: HalRegs = HalRegs {
    ce0_src: 0x01b8_0000,
    ce0_dst: 0x01b8_1000,
    ce1_src: 0x01b8_2000,
    ce1_dst: 0x01b8_3000,
    shadow_base: 0x8fc,
    pcie_qserdes_sysclk_en_sel: 0x01e0_e0a8,
    pcie_pcs_osc_dtct_config_base: 0x01e0_f45c,
    // ath12k lays out its non-CE rings differently; their shadow
    // entries are not tabled here (see `Chip::non_ce_shadow`).
    reo1_ring_hp: 0,
    reo2_ring_hp: 0,
    reo_tcl_ring_hp: 0,
    sw2reo_ring_hp: 0,
    reo_cmd_ring_hp: 0,
    reo_status_hp: 0,
};

/// ath12k `qcc2072_regs` (CE and PCIe columns; `hal_qcc2072.c`).
pub static QCC2072_REGS: HalRegs = HalRegs {
    pcie_qserdes_sysclk_en_sel: 0x01e0_c0ac,
    pcie_pcs_osc_dtct_config_base: 0x01e0_cc58,
    ..WCN7850_REGS_BASE
};

/// Peach v2 (`hal_peach.c`, `fw-api/hw/peach/v2`): WCN7850's Copy Engine and
/// shadow blocks. The PCIe PHY columns belong to the software reset, which
/// this chip never runs.
pub static PEACH_REGS: HalRegs = HalRegs {
    pcie_qserdes_sysclk_en_sel: 0,
    pcie_pcs_osc_dtct_config_base: 0,
    ..WCN7850_REGS_BASE
};

/// ath12k `qcn9274_v2_regs` (CE and PCIe columns; `hal_qcn9274.c`).
pub static QCN9274_REGS: HalRegs = HalRegs {
    ce0_src: 0x01b8_0000,
    ce0_dst: 0x01b8_1000,
    ce1_src: 0x01b8_2000,
    ce1_dst: 0x01b8_3000,
    shadow_base: 0,
    pcie_qserdes_sysclk_en_sel: 0x01e0_c0a8,
    pcie_pcs_osc_dtct_config_base: 0x01e0_d45c,
    // No shadow registers; the non-CE R2 addresses are not needed.
    reo1_ring_hp: 0,
    reo2_ring_hp: 0,
    reo_tcl_ring_hp: 0,
    sw2reo_ring_hp: 0,
    reo_cmd_ring_hp: 0,
    reo_status_hp: 0,
};

/// `ath11k_host_ce_config_ipq8074`.
pub static HOST_CE_IPQ8074: [CeAttr; 12] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::src(32, 2048),
    CeAttr::src(2048, 256).nointr(),
    CeAttr::dst(512, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::src(32, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::src(32, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::none(0),
];

/// `ath11k_host_ce_config_qca6390`.
pub static HOST_CE_QCA6390: [CeAttr; 9] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::src(32, 2048),
    CeAttr::src(2048, 256).nointr(),
    CeAttr::dst(512, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::src(32, 2048),
    CeAttr::none(0),
];

/// `ath11k_host_ce_config_qcn9074`.
pub static HOST_CE_QCN9074: [CeAttr; 6] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(32, 2048),
    CeAttr::src(32, 2048),
    CeAttr::src(2048, 256).nointr(),
    CeAttr::dst(512, 2048),
];

/// `ath12k_wifi7_host_ce_config_wcn7850`.
pub static HOST_CE_WCN7850: [CeAttr; 9] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(64, 2048),
    CeAttr::src(32, 2048),
    CeAttr::src(2048, 256).nointr(),
    CeAttr::none(0),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr {
        flags: CE_ATTR_DIS_INTR,
        src_nentries: 0,
        src_sz_max: 2048,
        dest_nentries: 0,
    },
    CeAttr::none(CE_ATTR_DIS_INTR),
];

/// `host_ce_config_wlan_kiwi` (`hif/src/ce/ce_assignment.h`, which Peach
/// uses) as built without packet logging and without WMI diagnostics on
/// CE7: WCN7850's pipes with 3520-byte WMI messages.
pub static HOST_CE_PEACH: [CeAttr; 9] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(256, 3520),
    CeAttr::src(32, 3520),
    CeAttr::src(256, 256).nointr(),
    CeAttr::none(0),
    CeAttr::none(0),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(0),
];

/// `ath12k_wifi7_host_ce_config_qcn9274`.
pub static HOST_CE_QCN9274: [CeAttr; 16] = [
    CeAttr::src(16, 2048),
    CeAttr::dst(512, 2048),
    CeAttr::dst(128, 2048),
    CeAttr::src(32, 2048),
    CeAttr::src(2048, 256).nointr(),
    CeAttr::dst(512, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::src(32, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::none(CE_ATTR_DIS_INTR),
    CeAttr::dst(512, 2048),
    CeAttr::none(CE_ATTR_DIS_INTR),
];

const fn tgt(pipe: u32, dir: PipeDir, nentries: u32, nbytes_max: u32, flags: u32) -> CePipeConfig {
    CePipeConfig {
        pipe,
        dir,
        nentries,
        nbytes_max,
        flags,
    }
}

/// `ath11k_target_ce_config_wlan_qca6390` (also QCN9074, WCN6855; and
/// ath12k WCN7850, which matches it row for row).
pub static TARGET_CE_QCA6390: [CePipeConfig; 9] = [
    tgt(0, PipeDir::Out, 32, 2048, 0),
    tgt(1, PipeDir::In, 32, 2048, 0),
    tgt(2, PipeDir::In, 32, 2048, 0),
    tgt(3, PipeDir::Out, 32, 2048, 0),
    tgt(4, PipeDir::Out, 256, 256, CE_ATTR_DIS_INTR),
    tgt(5, PipeDir::In, 32, 2048, 0),
    tgt(6, PipeDir::InOut, 32, 16384, 0),
    tgt(7, PipeDir::InOutH2h, 0, 0, CE_ATTR_DIS_INTR),
    tgt(8, PipeDir::InOut, 32, 16384, 0),
];

/// `target_ce_config_wlan_kiwi`, built as [`HOST_CE_PEACH`].
pub static TARGET_CE_PEACH: [CePipeConfig; 9] = [
    tgt(0, PipeDir::Out, 32, 2048, 0),
    tgt(1, PipeDir::In, 32, 2048, 0),
    tgt(2, PipeDir::In, 32, 3520, 0),
    tgt(3, PipeDir::Out, 32, 3520, 0),
    tgt(4, PipeDir::Out, 256, 256, CE_ATTR_DIS_INTR),
    tgt(5, PipeDir::In, 0, 2048, 0),
    tgt(6, PipeDir::InOut, 32, 16384, 0),
    tgt(7, PipeDir::InOutH2h, 0, 0, CE_ATTR_DIS_INTR),
    tgt(8, PipeDir::InOut, 32, 16384, 0),
];

/// `ath12k_wifi7_target_ce_config_wlan_qcn9274` (CE9..11 belong to MHI).
pub static TARGET_CE_QCN9274: [CePipeConfig; 12] = [
    tgt(0, PipeDir::Out, 32, 2048, 0),
    tgt(1, PipeDir::In, 32, 2048, 0),
    tgt(2, PipeDir::In, 32, 2048, 0),
    tgt(3, PipeDir::Out, 32, 2048, 0),
    tgt(4, PipeDir::Out, 256, 256, CE_ATTR_DIS_INTR),
    tgt(5, PipeDir::In, 32, 2048, 0),
    tgt(6, PipeDir::InOut, 32, 16384, 0),
    tgt(7, PipeDir::Out, 32, 2048, 0),
    tgt(8, PipeDir::InOut, 32, 16384, 0),
    tgt(12, PipeDir::Out, 32, 2048, 0),
    tgt(13, PipeDir::Out, 32, 2048, 0),
    tgt(14, PipeDir::In, 32, 2048, 0),
];

const fn s2p(service: u16, dir: PipeDir, pipe: u8) -> ServiceToPipe {
    ServiceToPipe { service, dir, pipe }
}

/// The WMI data/control rows common to every map.
macro_rules! wmi_rows {
    () => {
        [
            s2p(svc::WMI_DATA_VO, PipeDir::Out, 3),
            s2p(svc::WMI_DATA_VO, PipeDir::In, 2),
            s2p(svc::WMI_DATA_BK, PipeDir::Out, 3),
            s2p(svc::WMI_DATA_BK, PipeDir::In, 2),
            s2p(svc::WMI_DATA_BE, PipeDir::Out, 3),
            s2p(svc::WMI_DATA_BE, PipeDir::In, 2),
            s2p(svc::WMI_DATA_VI, PipeDir::Out, 3),
            s2p(svc::WMI_DATA_VI, PipeDir::In, 2),
            s2p(svc::WMI_CONTROL, PipeDir::Out, 3),
            s2p(svc::WMI_CONTROL, PipeDir::In, 2),
        ]
    };
}

const fn concat<const A: usize, const B: usize, const C: usize>(
    a: [ServiceToPipe; A],
    b: [ServiceToPipe; B],
) -> [ServiceToPipe; C] {
    let mut out = [s2p(0, PipeDir::None, 0); C];
    let mut i = 0;
    while i < A {
        out[i] = a[i];
        i += 1;
    }
    while i < C {
        out[i] = b[i - A];
        i += 1;
    }
    out
}

/// `ath11k_target_service_to_ce_map_wlan_qca6390` (and ath12k WCN7850's).
pub static SVC_MAP_QCA6390: [ServiceToPipe; 14] = concat::<10, 4, 14>(
    wmi_rows!(),
    [
        s2p(svc::RSVD_CTRL, PipeDir::Out, 0),
        s2p(svc::RSVD_CTRL, PipeDir::In, 2),
        s2p(svc::HTT_DATA_MSG, PipeDir::Out, 4),
        s2p(svc::HTT_DATA_MSG, PipeDir::In, 1),
    ],
);

/// `ath11k_target_service_to_ce_map_wlan_qcn9074`.
pub static SVC_MAP_QCN9074: [ServiceToPipe; 17] = concat::<10, 7, 17>(
    wmi_rows!(),
    [
        s2p(svc::RSVD_CTRL, PipeDir::Out, 0),
        s2p(svc::RSVD_CTRL, PipeDir::In, 1),
        s2p(svc::TEST_RAW_STREAMS, PipeDir::Out, 0),
        s2p(svc::TEST_RAW_STREAMS, PipeDir::In, 1),
        s2p(svc::HTT_DATA_MSG, PipeDir::Out, 4),
        s2p(svc::HTT_DATA_MSG, PipeDir::In, 1),
        s2p(svc::PKT_LOG, PipeDir::In, 5),
    ],
);

/// `ATH12K_HTC_SVC_ID_WMI_CONTROL_DIAG` (`SVC(WMI, 7)`).
pub const SVC_WMI_CONTROL_DIAG: u16 = 0x0107;

/// `ath12k_wifi7_target_service_to_ce_map_wlan_qcn9274`.
pub static SVC_MAP_QCN9274: [ServiceToPipe; 18] = concat::<10, 8, 18>(
    wmi_rows!(),
    [
        s2p(svc::RSVD_CTRL, PipeDir::Out, 0),
        s2p(svc::RSVD_CTRL, PipeDir::In, 1),
        s2p(svc::TEST_RAW_STREAMS, PipeDir::Out, 0),
        s2p(svc::TEST_RAW_STREAMS, PipeDir::In, 1),
        s2p(svc::HTT_DATA_MSG, PipeDir::Out, 4),
        s2p(svc::HTT_DATA_MSG, PipeDir::In, 1),
        s2p(svc::WMI_CONTROL_MAC1, PipeDir::Out, 7),
        s2p(svc::WMI_CONTROL_MAC1, PipeDir::In, 2),
    ],
);

/// `ath11k_hw_params[]` for the PCIe chips, and ath12k's PCIe rows.
pub static CHIPS: [Chip; 12] = [
    Chip {
        name: "qca6390 hw2.0",
        rev: HwRev::Qca6390Hw20,
        family: Family::Ath11k,
        bus: Bus::Pci,
        fw_dir: "QCA6390/hw2.0",
        max_radios: 3,
        internal_sleep_clock: true,
        regs: &QCA6390_REGS,
        qmi_service_ins_id: 0x01,
        host_ce: &HOST_CE_QCA6390,
        target_ce: &TARGET_CE_QCA6390,
        svc_map: &SVC_MAP_QCA6390,
        single_pdev_only: true,
        supports_shadow_regs: true,
        fix_l1ss: true,
        credit_flow: true,
        m3_fw_support: true,
        static_window_map: false,
        window_reg: 0x310c,
        ce_window_base: 0x00a0_0000,
        mhi_alias: false,
        mhi: MhiTable::Qca6390,
        msi: &MSI_32,
        wake_for_access: true,
        mhi_timeout_ms: 20_000,
        rddm_size: 0x42_0000,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
        power_cycled: false,
        boot: BOOT_QCA6390,
    },
    Chip {
        name: "qcn9074 hw1.0",
        rev: HwRev::Qcn9074Hw10,
        family: Family::Ath11k,
        bus: Bus::Pci,
        fw_dir: "QCN9074/hw1.0",
        max_radios: 1,
        internal_sleep_clock: false,
        regs: &QCN9074_REGS,
        qmi_service_ins_id: 0x07,
        host_ce: &HOST_CE_QCN9074,
        target_ce: &TARGET_CE_QCA6390,
        svc_map: &SVC_MAP_QCN9074,
        single_pdev_only: false,
        supports_shadow_regs: false,
        fix_l1ss: true,
        credit_flow: false,
        m3_fw_support: true,
        static_window_map: true,
        window_reg: 0x310c,
        ce_window_base: 0x01b8_0000,
        mhi_alias: false,
        mhi: MhiTable::Qcn9074,
        msi: &MSI_QCN9074,
        wake_for_access: false,
        mhi_timeout_ms: 20_000,
        rddm_size: 0x42_0000,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
        power_cycled: false,
        boot: BOOT_QCN9074,
    },
    wcn6855("wcn6855 hw2.0", HwRev::Wcn6855Hw20, "WCN6855/hw2.0"),
    wcn6855("wcn6855 hw2.1", HwRev::Wcn6855Hw21, "WCN6855/hw2.1"),
    wcn6855("qca2066 hw2.1", HwRev::Qca2066Hw21, "QCA2066/hw2.1"),
    wcn6855("qca6698aq hw2.1", HwRev::Qca6698aqHw21, "QCA6698AQ/hw2.1"),
    WCN7850_HW20,
    Chip {
        name: "qcc2072 hw1.0",
        rev: HwRev::Qcc2072Hw10,
        fw_dir: "QCC2072/hw1.0",
        regs: &QCC2072_REGS,
        window_reg: WINDOW_REG_ADDRESS_QCC2072.offset,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST_QCC2072,
        boot: BOOT_QCC2072,
        ..WCN7850_HW20
    },
    Chip {
        name: "peach hw2.0",
        rev: HwRev::PeachHw20,
        family: Family::Cnss,
        fw_dir: "peach",
        // "qcom,sleep-clk-support" is what sets `nm_modem` in cnss2; the
        // WCN786x boards do not have it.
        internal_sleep_clock: false,
        regs: &PEACH_REGS,
        host_ce: &HOST_CE_PEACH,
        target_ce: &TARGET_CE_PEACH,
        window_reg: WINDOW_REG_ADDRESS_QCC2072.offset,
        mhi: MhiTable::Peach,
        mhi_timeout_ms: 10_000,
        power_cycled: true,
        boot: BOOT_PEACH,
        ..WCN7850_HW20
    },
    qcn9274("qcn9274 hw1.0", HwRev::Qcn9274Hw10, "QCN9274/hw1.0", 1),
    qcn9274("qcn9274 hw2.0", HwRev::Qcn9274Hw20, "QCN9274/hw2.0", 2),
    Chip {
        name: "ipq8074 hw2.0",
        rev: HwRev::Ipq8074,
        family: Family::Ath11k,
        bus: Bus::Ahb,
        fw_dir: "IPQ8074/hw2.0",
        max_radios: 3,
        internal_sleep_clock: false,
        regs: &IPQ8074_REGS,
        qmi_service_ins_id: 0x02,
        host_ce: &HOST_CE_IPQ8074,
        target_ce: &TARGET_CE_QCA6390,
        svc_map: &SVC_MAP_QCN9074,
        single_pdev_only: false,
        supports_shadow_regs: false,
        fix_l1ss: true,
        credit_flow: false,
        m3_fw_support: false,
        static_window_map: false,
        window_reg: 0x310c,
        ce_window_base: 0x00a0_0000,
        mhi_alias: false,
        mhi: MhiTable::Qca6390,
        msi: &MSI_32,
        wake_for_access: false,
        mhi_timeout_ms: 20_000,
        rddm_size: 0x42_0000,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
        power_cycled: false,
        boot: BOOT_IPQ8074,
    },
];

const WCN7850_HW20: Chip = Chip {
    name: "wcn7850 hw2.0",
    rev: HwRev::Wcn7850Hw20,
    family: Family::Ath12k,
    bus: Bus::Pci,
    fw_dir: "WCN7850/hw2.0",
    max_radios: 1,
    internal_sleep_clock: true,
    regs: &WCN7850_REGS,
    qmi_service_ins_id: 0x01,
    host_ce: &HOST_CE_WCN7850,
    target_ce: &TARGET_CE_QCA6390,
    svc_map: &SVC_MAP_QCA6390,
    single_pdev_only: true,
    supports_shadow_regs: true,
    fix_l1ss: false,
    credit_flow: false,
    m3_fw_support: true,
    static_window_map: false,
    window_reg: 0x310c,
    ce_window_base: 0x01b8_0000,
    mhi_alias: true,
    mhi: MhiTable::Wcn7850,
    msi: &MSI_32,
    wake_for_access: true,
    mhi_timeout_ms: 90_000,
    rddm_size: 0x78_0000,
    gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
    power_cycled: false,
    boot: BOOT_WCN7850,
};

const fn wcn6855(name: &'static str, rev: HwRev, fw_dir: &'static str) -> Chip {
    Chip {
        name,
        rev,
        family: Family::Ath11k,
        bus: Bus::Pci,
        fw_dir,
        max_radios: 3,
        internal_sleep_clock: true,
        regs: &WCN6855_REGS,
        qmi_service_ins_id: 0x01,
        host_ce: &HOST_CE_QCA6390,
        target_ce: &TARGET_CE_QCA6390,
        svc_map: &SVC_MAP_QCA6390,
        single_pdev_only: true,
        supports_shadow_regs: true,
        fix_l1ss: false,
        credit_flow: true,
        m3_fw_support: true,
        static_window_map: false,
        window_reg: 0x310c,
        ce_window_base: 0x01b8_0000,
        mhi_alias: false,
        mhi: MhiTable::Qca6390,
        msi: &MSI_32,
        wake_for_access: true,
        mhi_timeout_ms: 20_000,
        rddm_size: 0x42_0000,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
        power_cycled: false,
        boot: BOOT_WCN6855,
    }
}

const fn qcn9274(name: &'static str, rev: HwRev, fw_dir: &'static str, max_radios: u8) -> Chip {
    Chip {
        name,
        rev,
        family: Family::Ath12k,
        bus: Bus::Pci,
        fw_dir,
        max_radios,
        internal_sleep_clock: false,
        regs: &QCN9274_REGS,
        qmi_service_ins_id: 0x07,
        host_ce: &HOST_CE_QCN9274,
        target_ce: &TARGET_CE_QCN9274,
        svc_map: &SVC_MAP_QCN9274,
        single_pdev_only: false,
        supports_shadow_regs: false,
        fix_l1ss: false,
        credit_flow: false,
        m3_fw_support: true,
        static_window_map: true,
        window_reg: 0x310c,
        ce_window_base: 0x01b8_0000,
        mhi_alias: true,
        mhi: MhiTable::Qcn9274,
        msi: &MSI_32,
        wake_for_access: false,
        mhi_timeout_ms: 90_000,
        rddm_size: 0x60_0000,
        gcc_gcc_pcie_hot_rst: soc::GCC_GCC_PCIE_HOT_RST,
        power_cycled: false,
        boot: BOOT_QCN9274,
    }
}

/// The row for `rev`.
#[must_use]
pub fn chip(rev: HwRev) -> &'static Chip {
    CHIPS
        .iter()
        .find(|c| c.rev == rev)
        .expect("every HwRev has a row")
}

/// PCI device ids (`pci.c`, `wifi7/pci.c`).
pub mod device {
    /// `QCA6390_DEVICE_ID`.
    pub const QCA6390: u16 = 0x1101;
    /// `WCN6855_DEVICE_ID`.
    pub const WCN6855: u16 = 0x1103;
    /// `QCN9074_DEVICE_ID`.
    pub const QCN9074: u16 = 0x1104;
    /// `WCN7850_DEVICE_ID`.
    pub const WCN7850: u16 = 0x1107;
    /// `QCN9274_DEVICE_ID`.
    pub const QCN9274: u16 = 0x1109;
    /// `PEACH_DEVICE_ID` (`cnss2`).
    pub const PEACH: u16 = 0x110e;
    /// `QCC2072_DEVICE_ID`.
    pub const QCC2072: u16 = 0x1112;
}

/// Which id-table entry a function matched: the device, before the SoC
/// version picks the row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    /// QCA6390: hw2.0 only.
    Qca6390,
    /// WCN6855 / QCA2066 / QCA6698AQ, by SoC version and sub-version.
    Wcn6855,
    /// QCN9074: one row.
    Qcn9074,
    /// WCN7850: hw2.0 only.
    Wcn7850,
    /// QCN9274 hw1.0 / hw2.0.
    Qcn9274,
    /// QCC2072: one row ("there is only one version till now").
    Qcc2072,
    /// Peach (WCN786x): v2 only.
    Peach,
}

/// `ath11k_pci_id_table` + `ath12k_wifi7_pci_id_table` + `cnss2`'s Peach:
/// `None` when no driver binds.
#[must_use]
pub const fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != vendor::QCOM {
        return None;
    }
    Some(match key.id.device {
        device::QCA6390 => Board::Qca6390,
        device::WCN6855 => Board::Wcn6855,
        device::QCN9074 => Board::Qcn9074,
        device::WCN7850 => Board::Wcn7850,
        device::QCN9274 => Board::Qcn9274,
        device::QCC2072 => Board::Qcc2072,
        device::PEACH => Board::Peach,
        _ => return None,
    })
}

impl Board {
    /// The window register address before the row is known (it is read
    /// to identify the SoC; `window_reg_addr` is set first in ath12k).
    #[must_use]
    pub const fn window_reg(self) -> usize {
        match self {
            Self::Qcc2072 | Self::Peach => WINDOW_REG_ADDRESS_QCC2072.offset,
            _ => 0x310c,
        }
    }

    /// Does identification need `TCSR_SOC_HW_VERSION`?
    #[must_use]
    pub const fn reads_version(self) -> bool {
        !matches!(self, Self::Qcn9074 | Self::Qcc2072)
    }
}

/// Why a function was not identified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnknownSoc {
    /// The board.
    pub board: Board,
    /// `TCSR_SOC_HW_VERSION` major.
    pub major: u8,
    /// Minor.
    pub minor: u8,
}

/// The SoC-version ladder of `ath11k_pci_probe()` /
/// `ath12k_wifi7_pci_probe()`: the row for a board, its
/// `TCSR_SOC_HW_VERSION` (major, minor) and, for WCN6855 hw2.1, the
/// `TCSR_SOC_HW_SUB_VER` word.
pub const fn identify(
    board: Board,
    major: u8,
    minor: u8,
    sub_version: u32,
) -> Result<HwRev, UnknownSoc> {
    let unknown = UnknownSoc {
        board,
        major,
        minor,
    };
    Ok(match board {
        Board::Qca6390 => match major {
            2 => HwRev::Qca6390Hw20,
            _ => return Err(unknown),
        },
        Board::Qcn9074 => HwRev::Qcn9074Hw10,
        Board::Wcn6855 => match (major, minor) {
            (2, 0x00 | 0x01) => HwRev::Wcn6855Hw20,
            (2, 0x10 | 0x11) => match sub_version {
                0x1019_a0e1 | 0x1019_b0e1 | 0x1019_c0e1 | 0x1019_d0e1 => HwRev::Qca2066Hw21,
                0x001e_60e1 => HwRev::Qca6698aqHw21,
                _ => HwRev::Wcn6855Hw21,
            },
            _ => return Err(unknown),
        },
        // ATH12K_PCI_W7_SOC_HW_VERSION_1 / _2.
        Board::Wcn7850 => match major {
            2 => HwRev::Wcn7850Hw20,
            _ => return Err(unknown),
        },
        Board::Qcc2072 => HwRev::Qcc2072Hw10,
        // hif_get_device_type(): only PEACH_V2 has a target table.
        Board::Peach => match major {
            2 => HwRev::PeachHw20,
            _ => return Err(unknown),
        },
        Board::Qcn9274 => match major {
            1 => HwRev::Qcn9274Hw10,
            2 => HwRev::Qcn9274Hw20,
            _ => return Err(unknown),
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::PciId;

    #[test]
    fn every_rev_has_one_row() {
        for (i, c) in CHIPS.iter().enumerate() {
            assert!(
                CHIPS.iter().skip(i + 1).all(|d| d.rev != c.rev),
                "{}",
                c.name
            );
            assert_eq!(chip(c.rev).name, c.name);
        }
    }

    #[test]
    fn linux_counts() {
        let c = chip(HwRev::Qca6390Hw20);
        assert_eq!(
            (c.ce_count(), c.target_ce.len(), c.svc_map.len()),
            (9, 9, 14)
        );
        let c = chip(HwRev::Qcn9274Hw20);
        assert_eq!(
            (c.ce_count(), c.target_ce.len(), c.svc_map.len()),
            (16, 12, 18)
        );
        let c = chip(HwRev::Wcn7850Hw20);
        assert_eq!(
            (c.ce_count(), c.target_ce.len(), c.svc_map.len()),
            (9, 9, 14)
        );
        assert_eq!(chip(HwRev::Qcn9074Hw10).ce_count(), 6);
        assert_eq!(QCA6390_REGS.ce_stride(), 0x2000);
    }

    #[test]
    fn service_pipes_match_linux() {
        let c = chip(HwRev::Qca6390Hw20);
        assert_eq!(c.service_pipes(svc::RSVD_CTRL), Some((0, 2)));
        assert_eq!(c.service_pipes(svc::WMI_CONTROL), Some((3, 2)));
        assert_eq!(c.service_pipes(svc::HTT_DATA_MSG), Some((4, 1)));
        assert_eq!(
            chip(HwRev::Qcn9074Hw10).service_pipes(svc::RSVD_CTRL),
            Some((0, 1))
        );
        assert_eq!(c.service_pipes(svc::PKT_LOG), None);
    }

    #[test]
    fn identification_ladder() {
        let k = |d| PciKey::new(PciId::new(vendor::QCOM, d));
        assert_eq!(board_for(k(0x1101)), Some(Board::Qca6390));
        assert_eq!(board_for(k(0x1102)), None);
        assert_eq!(board_for(PciKey::new(PciId::new(0x8086, 0x1101))), None);
        assert_eq!(identify(Board::Wcn6855, 2, 0x01, 0), Ok(HwRev::Wcn6855Hw20));
        assert_eq!(
            identify(Board::Wcn6855, 2, 0x10, 0x1019_b0e1),
            Ok(HwRev::Qca2066Hw21)
        );
        assert_eq!(
            identify(Board::Wcn6855, 2, 0x11, 0x001e_60e1),
            Ok(HwRev::Qca6698aqHw21)
        );
        assert_eq!(identify(Board::Wcn6855, 2, 0x11, 7), Ok(HwRev::Wcn6855Hw21));
        assert!(identify(Board::Qca6390, 1, 0, 0).is_err());
        assert_eq!(identify(Board::Qcn9274, 1, 0, 0), Ok(HwRev::Qcn9274Hw10));
    }

    #[test]
    fn peach_and_qcc2072_rows() {
        let k = |d| board_for(PciKey::new(PciId::new(vendor::QCOM, d)));
        assert_eq!(k(0x110e), Some(Board::Peach));
        assert_eq!(k(0x1112), Some(Board::Qcc2072));
        assert_eq!(identify(Board::Peach, 2, 0, 0), Ok(HwRev::PeachHw20));
        assert!(identify(Board::Peach, 1, 0, 0).is_err());
        assert!(!Board::Qcc2072.reads_version());
        for (b, rev) in [
            (Board::Peach, HwRev::PeachHw20),
            (Board::Qcc2072, HwRev::Qcc2072Hw10),
        ] {
            assert_eq!((b.window_reg(), chip(rev).window_reg), (0x3278, 0x3278));
            assert_eq!(chip(rev).rddm_size, 0x78_0000);
        }
        let c = chip(HwRev::PeachHw20);
        assert_eq!(c.service_pipes(svc::WMI_CONTROL), Some((3, 2)));
        assert_eq!(
            (c.host_ce[2].src_sz_max, c.target_ce[2].nbytes_max),
            (3520, 3520)
        );
        assert!(c.power_cycled && !c.boot.global_reset);
    }
}
