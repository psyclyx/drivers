//! The eMMC Extended CSD (JESD84-B51 §7.4; Linux `mmc_decode_ext_csd`,
//! `mmc_select_card_type`, `mmc_manage_gp_partitions`,
//! `include/linux/mmc/mmc.h` `EXT_CSD_*`) and the CMD6 `MMC_SWITCH`
//! argument.
//!
//! The 512 bytes are read through [`ByteSource`] so the same decoder runs
//! over the DMA buffer CMD8 filled and over a byte array in a test.

use hw::ByteSource;

/// `EXT_CSD_*` byte indices.
pub mod field {
    /// `EXT_CSD_CMDQ_MODE_EN`.
    pub const CMDQ_MODE_EN: usize = 15;
    /// `EXT_CSD_FLUSH_CACHE`.
    pub const FLUSH_CACHE: usize = 32;
    /// `EXT_CSD_CACHE_CTRL`.
    pub const CACHE_CTRL: usize = 33;
    /// `EXT_CSD_POWER_OFF_NOTIFICATION`.
    pub const POWER_OFF_NOTIFICATION: usize = 34;
    /// `EXT_CSD_DATA_SECTOR_SIZE`.
    pub const DATA_SECTOR_SIZE: usize = 61;
    /// `EXT_CSD_GP_SIZE_MULT`: 4 × 3 bytes.
    pub const GP_SIZE_MULT: usize = 143;
    /// `EXT_CSD_PARTITION_SETTING_COMPLETED`.
    pub const PARTITION_SETTING_COMPLETED: usize = 155;
    /// `EXT_CSD_PARTITION_ATTRIBUTE`.
    pub const PARTITION_ATTRIBUTE: usize = 156;
    /// `EXT_CSD_PARTITION_SUPPORT`.
    pub const PARTITION_SUPPORT: usize = 160;
    /// `EXT_CSD_HPI_MGMT`.
    pub const HPI_MGMT: usize = 161;
    /// `EXT_CSD_RST_N_FUNCTION`.
    pub const RST_N_FUNCTION: usize = 162;
    /// `EXT_CSD_BKOPS_EN`.
    pub const BKOPS_EN: usize = 163;
    /// `EXT_CSD_WR_REL_PARAM`.
    pub const WR_REL_PARAM: usize = 166;
    /// `EXT_CSD_RPMB_MULT`.
    pub const RPMB_MULT: usize = 168;
    /// `EXT_CSD_FW_CONFIG`.
    pub const FW_CONFIG: usize = 169;
    /// `EXT_CSD_BOOT_WP`.
    pub const BOOT_WP: usize = 173;
    /// `EXT_CSD_ERASE_GROUP_DEF`.
    pub const ERASE_GROUP_DEF: usize = 175;
    /// `EXT_CSD_PART_CONFIG`.
    pub const PART_CONFIG: usize = 179;
    /// `EXT_CSD_ERASED_MEM_CONT`.
    pub const ERASED_MEM_CONT: usize = 181;
    /// `EXT_CSD_BUS_WIDTH`.
    pub const BUS_WIDTH: usize = 183;
    /// `EXT_CSD_STROBE_SUPPORT`.
    pub const STROBE_SUPPORT: usize = 184;
    /// `EXT_CSD_HS_TIMING`.
    pub const HS_TIMING: usize = 185;
    /// 52/26 MHz at 1.95 V then 52/26 MHz at 3.6 V.
    pub const PWR_CL_52_195: usize = 200;
    /// 200 MHz at 1.95/3.6 V then DDR52 at 1.95/3.6 V.
    pub const PWR_CL_200_195: usize = 236;
    /// DDR200 at 3.6 V.
    pub const PWR_CL_DDR_200_360: usize = 253;
    /// `EXT_CSD_POWER_CLASS`.
    pub const POWER_CLASS: usize = 187;
    /// `EXT_CSD_REV`.
    pub const REV: usize = 192;
    /// `EXT_CSD_STRUCTURE`.
    pub const STRUCTURE: usize = 194;
    /// `EXT_CSD_CARD_TYPE`.
    pub const CARD_TYPE: usize = 196;
    /// `EXT_CSD_DRIVER_STRENGTH`.
    pub const DRIVER_STRENGTH: usize = 197;
    /// `EXT_CSD_OUT_OF_INTERRUPT_TIME`.
    pub const OUT_OF_INTERRUPT_TIME: usize = 198;
    /// `EXT_CSD_PART_SWITCH_TIME`.
    pub const PART_SWITCH_TIME: usize = 199;
    /// `EXT_CSD_SEC_CNT`: 4 bytes.
    pub const SEC_CNT: usize = 212;
    /// `EXT_CSD_S_A_TIMEOUT`.
    pub const S_A_TIMEOUT: usize = 217;
    /// `EXT_CSD_HC_WP_GRP_SIZE`.
    pub const HC_WP_GRP_SIZE: usize = 221;
    /// `EXT_CSD_REL_WR_SEC_C`.
    pub const REL_WR_SEC_C: usize = 222;
    /// `EXT_CSD_ERASE_TIMEOUT_MULT`.
    pub const ERASE_TIMEOUT_MULT: usize = 223;
    /// `EXT_CSD_HC_ERASE_GRP_SIZE`.
    pub const HC_ERASE_GRP_SIZE: usize = 224;
    /// `EXT_CSD_BOOT_MULT`.
    pub const BOOT_MULT: usize = 226;
    /// `EXT_CSD_SEC_TRIM_MULT`.
    pub const SEC_TRIM_MULT: usize = 229;
    /// `EXT_CSD_SEC_ERASE_MULT`.
    pub const SEC_ERASE_MULT: usize = 230;
    /// `EXT_CSD_SEC_FEATURE_SUPPORT`.
    pub const SEC_FEATURE_SUPPORT: usize = 231;
    /// `EXT_CSD_TRIM_MULT`.
    pub const TRIM_MULT: usize = 232;
    /// `EXT_CSD_BKOPS_STATUS`.
    pub const BKOPS_STATUS: usize = 246;
    /// `EXT_CSD_POWER_OFF_LONG_TIME`.
    pub const POWER_OFF_LONG_TIME: usize = 247;
    /// `EXT_CSD_GENERIC_CMD6_TIME`.
    pub const GENERIC_CMD6_TIME: usize = 248;
    /// `EXT_CSD_CACHE_SIZE`: 4 bytes.
    pub const CACHE_SIZE: usize = 249;
    /// `EXT_CSD_FIRMWARE_VERSION`: 8 bytes.
    pub const FIRMWARE_VERSION: usize = 254;
    /// `EXT_CSD_PRE_EOL_INFO`.
    pub const PRE_EOL_INFO: usize = 267;
    /// `EXT_CSD_DEVICE_LIFE_TIME_EST_TYP_A`.
    pub const DEVICE_LIFE_TIME_EST_TYP_A: usize = 268;
    /// `EXT_CSD_DEVICE_LIFE_TIME_EST_TYP_B`.
    pub const DEVICE_LIFE_TIME_EST_TYP_B: usize = 269;
    /// `EXT_CSD_CMDQ_DEPTH`.
    pub const CMDQ_DEPTH: usize = 307;
    /// `EXT_CSD_CMDQ_SUPPORT`.
    pub const CMDQ_SUPPORT: usize = 308;
    /// `EXT_CSD_SUPPORTED_MODE`.
    pub const SUPPORTED_MODE: usize = 493;
    /// `EXT_CSD_TAG_UNIT_SIZE`.
    pub const TAG_UNIT_SIZE: usize = 498;
    /// `EXT_CSD_DATA_TAG_SUPPORT`.
    pub const DATA_TAG_SUPPORT: usize = 499;
    /// `EXT_CSD_BKOPS_SUPPORT`.
    pub const BKOPS_SUPPORT: usize = 502;
    /// `EXT_CSD_HPI_FEATURES`.
    pub const HPI_FEATURES: usize = 503;
}

/// `EXT_CSD_BUS_WIDTH_*` values.
pub mod bus_width {
    /// `EXT_CSD_BUS_WIDTH_1`.
    pub const W1: u8 = 0;
    /// `EXT_CSD_BUS_WIDTH_4`.
    pub const W4: u8 = 1;
    /// `EXT_CSD_BUS_WIDTH_8`.
    pub const W8: u8 = 2;
    /// `EXT_CSD_DDR_BUS_WIDTH_4`.
    pub const DDR_W4: u8 = 5;
    /// `EXT_CSD_DDR_BUS_WIDTH_8`.
    pub const DDR_W8: u8 = 6;
    /// `EXT_CSD_BUS_WIDTH_STROBE`.
    pub const STROBE: u8 = 1 << 7;
}

/// `EXT_CSD_TIMING_*` values of `HS_TIMING` (low nibble; driver strength
/// in bits 7:4, `EXT_CSD_DRV_STR_SHIFT`).
pub mod timing {
    /// `EXT_CSD_TIMING_BC`.
    pub const BC: u8 = 0;
    /// `EXT_CSD_TIMING_HS`.
    pub const HS: u8 = 1;
    /// `EXT_CSD_TIMING_HS200`.
    pub const HS200: u8 = 2;
    /// `EXT_CSD_TIMING_HS400`.
    pub const HS400: u8 = 3;
    /// `EXT_CSD_DRV_STR_SHIFT`.
    pub const DRV_STR_SHIFT: u8 = 4;
}

/// `MMC_SWITCH_MODE_*`.
pub mod switch_mode {
    /// `MMC_SWITCH_MODE_CMD_SET`.
    pub const CMD_SET: u8 = 0;
    /// `MMC_SWITCH_MODE_SET_BITS`.
    pub const SET_BITS: u8 = 1;
    /// `MMC_SWITCH_MODE_CLEAR_BITS`.
    pub const CLEAR_BITS: u8 = 2;
    /// `MMC_SWITCH_MODE_WRITE_BYTE`.
    pub const WRITE_BYTE: u8 = 3;
}

/// `EXT_CSD_CMD_SET_NORMAL`.
pub const CMD_SET_NORMAL: u8 = 1 << 0;

/// `__mmc_switch`'s CMD6 argument: `(MMC_SWITCH_MODE_WRITE_BYTE << 24) |
/// (index << 16) | (value << 8) | set`.
#[inline]
#[must_use]
pub const fn switch_arg(set: u8, index: u8, value: u8) -> u32 {
    ((switch_mode::WRITE_BYTE as u32) << 24)
        | ((index as u32) << 16)
        | ((value as u32) << 8)
        | set as u32
}

/// `EXT_CSD_PART_CONFIG_ACC_*`.
pub mod part_config {
    /// `EXT_CSD_PART_CONFIG_ACC_MASK`.
    pub const ACC_MASK: u8 = 0x7;
    /// `EXT_CSD_PART_CONFIG_ACC_BOOT0`.
    pub const ACC_BOOT0: u8 = 0x1;
    /// `EXT_CSD_PART_CONFIG_ACC_RPMB`.
    pub const ACC_RPMB: u8 = 0x3;
    /// `EXT_CSD_PART_CONFIG_ACC_GP0`.
    pub const ACC_GP0: u8 = 0x4;
}

/// `EXT_CSD_SEC_*` feature bits.
pub mod sec_feature {
    /// `EXT_CSD_SEC_ER_EN`.
    pub const ER_EN: u8 = 1 << 0;
    /// `EXT_CSD_SEC_BD_BLK_EN`.
    pub const BD_BLK_EN: u8 = 1 << 2;
    /// `EXT_CSD_SEC_GB_CL_EN`: trim.
    pub const GB_CL_EN: u8 = 1 << 4;
    /// `EXT_CSD_SEC_SANITIZE`.
    pub const SANITIZE: u8 = 1 << 6;
}

hw::flags! {
    /// `EXT_CSD_CARD_TYPE_*` (byte 196) and the derived HS400ES bit.
    pub struct MmcCardType(u32) {
        /// 26 MHz high speed.
        HS_26 = 0, "EXT_CSD_CARD_TYPE_HS_26";
        /// 52 MHz high speed.
        HS_52 = 1, "EXT_CSD_CARD_TYPE_HS_52";
        /// DDR at 52 MHz, 1.8 V or 3 V I/O.
        DDR_1_8V = 2, "EXT_CSD_CARD_TYPE_DDR_1_8V";
        /// DDR at 52 MHz, 1.2 V I/O.
        DDR_1_2V = 3, "EXT_CSD_CARD_TYPE_DDR_1_2V";
        /// HS200 at 1.8 V.
        HS200_1_8V = 4, "EXT_CSD_CARD_TYPE_HS200_1_8V";
        /// HS200 at 1.2 V.
        HS200_1_2V = 5, "EXT_CSD_CARD_TYPE_HS200_1_2V";
        /// HS400 at 1.8 V.
        HS400_1_8V = 6, "EXT_CSD_CARD_TYPE_HS400_1_8V";
        /// HS400 at 1.2 V.
        HS400_1_2V = 7, "EXT_CSD_CARD_TYPE_HS400_1_2V";
        /// HS400 with enhanced strobe (derived, `mmc_select_card_type`).
        HS400ES = 8, "EXT_CSD_CARD_TYPE_HS400ES";
    }
}

impl MmcCardType {
    /// `EXT_CSD_CARD_TYPE_HS`.
    pub const HS: Self = Self(Self::HS_26.0 | Self::HS_52.0);
    /// `EXT_CSD_CARD_TYPE_DDR_52`.
    pub const DDR_52: Self = Self(Self::DDR_1_8V.0 | Self::DDR_1_2V.0);
    /// `EXT_CSD_CARD_TYPE_HS200`.
    pub const HS200: Self = Self(Self::HS200_1_8V.0 | Self::HS200_1_2V.0);
    /// `EXT_CSD_CARD_TYPE_HS400`.
    pub const HS400: Self = Self(Self::HS400_1_8V.0 | Self::HS400_1_2V.0);
}

/// `MMC_HIGH_26_MAX_DTR`.
pub const HIGH_26_MAX_DTR: u32 = 26_000_000;
/// `MMC_HIGH_52_MAX_DTR`.
pub const HIGH_52_MAX_DTR: u32 = 52_000_000;
/// `MMC_HIGH_DDR_MAX_DTR`.
pub const HIGH_DDR_MAX_DTR: u32 = 52_000_000;
/// `MMC_HS200_MAX_DTR`.
pub const HS200_MAX_DTR: u32 = 200_000_000;
/// `DEFAULT_CMD6_TIMEOUT_MS`.
pub const DEFAULT_CMD6_TIMEOUT_MS: u32 = 500;
/// `MMC_MIN_PART_SWITCH_TIME`.
pub const MIN_PART_SWITCH_TIME_MS: u32 = 300;
/// `MIN_CACHE_EN_TIMEOUT_MS`.
pub const MIN_CACHE_EN_TIMEOUT_MS: u32 = 1600;
/// `CACHE_FLUSH_TIMEOUT_MS`.
pub const CACHE_FLUSH_TIMEOUT_MS: u32 = 30_000;
/// `MMC_NUM_GP_PARTITION`.
pub const NUM_GP_PARTITION: usize = 4;
/// `MMC_NUM_BOOT_PARTITION`.
pub const NUM_BOOT_PARTITION: usize = 2;
/// `MMC_NUM_PHY_PARTITION`.
pub const NUM_PHY_PARTITION: usize = 7;

/// `MMC_BLK_DATA_AREA_*`: which area a partition is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PartitionArea {
    /// `MMC_BLK_DATA_AREA_BOOT`.
    Boot,
    /// `MMC_BLK_DATA_AREA_GP`.
    GeneralPurpose,
    /// `MMC_BLK_DATA_AREA_RPMB`.
    Rpmb,
}

/// One physical partition (`struct mmc_part`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Partition {
    /// Size in bytes.
    pub size: u64,
    /// `PART_CONFIG` access value selecting it.
    pub part_cfg: u8,
    /// Which area.
    pub area: PartitionArea,
    /// Index within its area (boot0/boot1, gp0..gp3).
    pub index: u8,
    /// Read-only by default (boot partitions).
    pub force_ro: bool,
}

/// The decoded EXT_CSD (`struct mmc_ext_csd`, the fields the driver and
/// its callers use).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ExtCsd {
    /// `EXT_CSD_REV`.
    pub rev: u8,
    /// `EXT_CSD_STRUCTURE`.
    pub structure: u8,
    /// `SEC_COUNT`: user area sectors (rev >= 2).
    pub sectors: u32,
    /// `CARD_TYPE` as flags.
    pub card_type: MmcCardType,
    /// `STROBE_SUPPORT`.
    pub strobe_support: u8,
    /// `DRIVER_STRENGTH`.
    pub driver_strength: u8,
    /// Power classes at 52 and 26 MHz, low supply first (bytes 200-203).
    pub power_sdr: [u8; 4],
    /// Power classes at HS200 and DDR52, low supply first (236-239).
    pub power_fast: [u8; 4],
    /// Power class for HS400 with the high supply (253).
    pub power_ddr200: u8,
    /// `GENERIC_CMD6_TIME` in ms (default 500 before rev 6).
    pub generic_cmd6_time_ms: u32,
    /// `POWER_OFF_LONG_TIME` in ms.
    pub power_off_longtime_ms: u32,
    /// `PART_CONFIG`.
    pub part_config: u8,
    /// `PARTITION_SWITCH_TIME` in ms (at least `MIN_PART_SWITCH_TIME_MS`).
    pub part_time_ms: u32,
    /// `S_A_TIMEOUT` in 100 ns units.
    pub sa_timeout: u32,
    /// `ERASE_GROUP_DEF`.
    pub erase_group_def: u8,
    /// `HC_ERASE_GRP_SIZE` in sectors (`hc_erase_size`).
    pub hc_erase_size: u32,
    /// `ERASE_TIMEOUT_MULT × 300` ms (`hc_erase_timeout`).
    pub hc_erase_timeout_ms: u32,
    /// `TRIM_MULT × 300` ms (`trim_timeout`).
    pub trim_timeout_ms: u32,
    /// `SEC_TRIM_MULT`.
    pub sec_trim_mult: u8,
    /// `SEC_ERASE_MULT`.
    pub sec_erase_mult: u8,
    /// `SEC_FEATURE_SUPPORT`.
    pub sec_feature_support: u8,
    /// `HC_WP_GRP_SIZE`.
    pub hc_wp_grp_size: u8,
    /// `REL_WR_SEC_C`.
    pub rel_sectors: u8,
    /// `WR_REL_PARAM`.
    pub rel_param: u8,
    /// `RST_N_FUNCTION`.
    pub rst_n_function: u8,
    /// `CACHE_SIZE` in KiB.
    pub cache_size_kib: u32,
    /// `DATA_SECTOR_SIZE`: 512 or 4096.
    pub data_sector_size: u32,
    /// BKOPS supported.
    pub bkops: bool,
    /// Manual BKOPS enabled.
    pub man_bkops_en: bool,
    /// HPI supported.
    pub hpi: bool,
    /// The command HPI uses (`CMD12` or `CMD13`).
    pub hpi_cmd: u8,
    /// `OUT_OF_INTERRUPT_TIME × 10` ms.
    pub out_of_int_time_ms: u32,
    /// `ERASED_MEM_CONT`: erased bytes read as 0xFF.
    pub erased_byte: u8,
    /// `BOOT_WP`.
    pub boot_ro_lock: u8,
    /// `PARTITION_SETTING_COMPLETED`.
    pub partition_setting_completed: bool,
    /// `PARTITION_SUPPORT`.
    pub partition_support: u8,
    /// `BOOT_SIZE_MULT`.
    pub boot_mult: u8,
    /// `RPMB_SIZE_MULT`.
    pub rpmb_mult: u8,
    /// `CMDQ_SUPPORT` with a usable depth.
    pub cmdq_support: bool,
    /// `CMDQ_DEPTH + 1` (0 if unsupported or too shallow).
    pub cmdq_depth: u8,
    /// `FIRMWARE_VERSION` (rev >= 7).
    pub fwrev: [u8; 8],
    /// `PRE_EOL_INFO`.
    pub pre_eol_info: u8,
    /// `DEVICE_LIFE_TIME_EST_TYP_A/B`.
    pub life_time_est: [u8; 2],
    /// `FFU` capable.
    pub ffu_capable: bool,
    /// The physical partitions beyond the user area, in Linux's order:
    /// boot0, boot1, gp0..gp3, rpmb (`nr_parts` of them valid).
    pub parts: [Option<Partition>; NUM_PHY_PARTITION],
    /// How many entries of `parts` are set.
    pub nr_parts: u8,
}

impl ExtCsd {
    /// `mmc_decode_ext_csd` over a 512-byte source. `csd_structure` is the
    /// CSD's `CSD_STRUCTURE` (3 means "look here"); `None` when that is 3
    /// and the EXT_CSD structure version is above 2 ("unrecognised EXT_CSD
    /// structure version"). `host_can_access_boot` and `host_can_cmd23`
    /// gate the boot and RPMB partitions as Linux does
    /// (`mmc_host_can_access_boot`, `mmc_host_can_cmd23`).
    #[allow(clippy::too_many_lines)]
    pub fn decode<B: ByteSource + ?Sized>(
        b: &B,
        csd_structure: u8,
        host_can_access_boot: bool,
        host_can_cmd23: bool,
    ) -> Option<Self> {
        let at = |i: usize| b.u8_at(i);
        let structure = at(field::STRUCTURE);
        if csd_structure == 3 && structure > 2 {
            return None;
        }
        let rev = at(field::REV);
        let mut e = Self {
            rev,
            structure,
            ..Self::default()
        };
        if rev >= 2 {
            e.sectors = u32::from_le_bytes(b.array_at::<4>(field::SEC_CNT));
        }
        if rev >= 4 {
            e.power_sdr = b.array_at::<4>(field::PWR_CL_52_195);
        }
        if rev >= 6 {
            e.power_fast = b.array_at::<4>(field::PWR_CL_200_195);
        }
        if rev >= 7 {
            e.power_ddr200 = at(field::PWR_CL_DDR_200_360);
        }
        e.strobe_support = at(field::STROBE_SUPPORT);
        e.card_type = MmcCardType(u32::from(at(field::CARD_TYPE)));
        e.boot_mult = at(field::BOOT_MULT);
        let mut parts = [None; NUM_PHY_PARTITION];
        let mut nr = 0usize;
        if rev >= 3 {
            let sa_shift = at(field::S_A_TIMEOUT);
            e.part_config = at(field::PART_CONFIG);
            e.part_time_ms = 10 * u32::from(at(field::PART_SWITCH_TIME));
            if sa_shift > 0 && sa_shift <= 0x17 {
                e.sa_timeout = 1 << sa_shift;
            }
            e.erase_group_def = at(field::ERASE_GROUP_DEF);
            e.hc_erase_timeout_ms = 300 * u32::from(at(field::ERASE_TIMEOUT_MULT));
            e.hc_erase_size = u32::from(at(field::HC_ERASE_GRP_SIZE)) << 10;
            e.rel_sectors = at(field::REL_WR_SEC_C);
            if e.boot_mult != 0 && host_can_access_boot {
                for idx in 0..NUM_BOOT_PARTITION {
                    parts[nr] = Some(Partition {
                        size: u64::from(e.boot_mult) << 17,
                        part_cfg: part_config::ACC_BOOT0 + idx as u8,
                        area: PartitionArea::Boot,
                        index: idx as u8,
                        force_ro: true,
                    });
                    nr += 1;
                }
            }
        }
        e.hc_wp_grp_size = at(field::HC_WP_GRP_SIZE);
        e.sec_trim_mult = at(field::SEC_TRIM_MULT);
        e.sec_erase_mult = at(field::SEC_ERASE_MULT);
        e.sec_feature_support = at(field::SEC_FEATURE_SUPPORT);
        e.partition_support = at(field::PARTITION_SUPPORT);
        e.driver_strength = at(field::DRIVER_STRENGTH);
        if rev >= 4 {
            e.partition_setting_completed = at(field::PARTITION_SETTING_COMPLETED) & 1 != 0;
            // mmc_manage_gp_partitions
            if e.partition_support & 1 != 0 {
                let hc_erase_grp_sz = u64::from(at(field::HC_ERASE_GRP_SIZE));
                let hc_wp_grp_sz = u64::from(at(field::HC_WP_GRP_SIZE));
                for idx in 0..NUM_GP_PARTITION {
                    let base = field::GP_SIZE_MULT + idx * 3;
                    let (b0, b1, b2) = (at(base), at(base + 1), at(base + 2));
                    if b0 == 0 && b1 == 0 && b2 == 0 {
                        continue;
                    }
                    if !e.partition_setting_completed {
                        break;
                    }
                    let mult = (u64::from(b2) << 16) + (u64::from(b1) << 8) + u64::from(b0);
                    let size = mult * hc_erase_grp_sz * hc_wp_grp_sz;
                    parts[nr] = Some(Partition {
                        size: size << 19,
                        part_cfg: part_config::ACC_GP0 + idx as u8,
                        area: PartitionArea::GeneralPurpose,
                        index: idx as u8,
                        force_ro: false,
                    });
                    nr += 1;
                }
            }
            e.trim_timeout_ms = 300 * u32::from(at(field::TRIM_MULT));
            e.boot_ro_lock = at(field::BOOT_WP);
        }
        if rev >= 5 {
            if at(field::BKOPS_SUPPORT) & 1 != 0 {
                e.bkops = true;
                e.man_bkops_en = at(field::BKOPS_EN) & 1 != 0;
            }
            let hpi = at(field::HPI_FEATURES);
            if hpi & 1 != 0 {
                e.hpi = true;
                e.hpi_cmd = if hpi & 2 != 0 {
                    super::cmd::opcode::STOP_TRANSMISSION
                } else {
                    super::cmd::opcode::SEND_STATUS
                };
                e.out_of_int_time_ms = u32::from(at(field::OUT_OF_INTERRUPT_TIME)) * 10;
            }
            e.rel_param = at(field::WR_REL_PARAM);
            e.rst_n_function = at(field::RST_N_FUNCTION);
            e.rpmb_mult = at(field::RPMB_MULT);
            if e.rpmb_mult != 0 && host_can_cmd23 {
                parts[nr] = Some(Partition {
                    size: u64::from(e.rpmb_mult) << 17,
                    part_cfg: part_config::ACC_RPMB,
                    area: PartitionArea::Rpmb,
                    index: 0,
                    force_ro: false,
                });
                nr += 1;
            }
        }
        e.erased_byte = if at(field::ERASED_MEM_CONT) != 0 {
            0xff
        } else {
            0
        };
        e.generic_cmd6_time_ms = DEFAULT_CMD6_TIMEOUT_MS;
        if rev >= 6 {
            e.generic_cmd6_time_ms = 10 * u32::from(at(field::GENERIC_CMD6_TIME));
            e.power_off_longtime_ms = 10 * u32::from(at(field::POWER_OFF_LONG_TIME));
            e.cache_size_kib = u32::from_le_bytes(b.array_at::<4>(field::CACHE_SIZE));
            e.data_sector_size = if at(field::DATA_SECTOR_SIZE) == 1 {
                4096
            } else {
                512
            };
        } else {
            e.data_sector_size = 512;
        }
        if e.part_time_ms == 0 {
            e.part_time_ms = e.generic_cmd6_time_ms;
        }
        if e.part_time_ms < MIN_PART_SWITCH_TIME_MS {
            e.part_time_ms = MIN_PART_SWITCH_TIME_MS;
        }
        if rev >= 7 {
            e.fwrev = b.array_at::<8>(field::FIRMWARE_VERSION);
            e.ffu_capable = at(field::SUPPORTED_MODE) & 1 != 0 && at(field::FW_CONFIG) & 1 == 0;
            e.pre_eol_info = at(field::PRE_EOL_INFO);
            e.life_time_est = [
                at(field::DEVICE_LIFE_TIME_EST_TYP_A),
                at(field::DEVICE_LIFE_TIME_EST_TYP_B),
            ];
        }
        if rev >= 8 {
            e.cmdq_support = at(field::CMDQ_SUPPORT) & 1 != 0;
            e.cmdq_depth = (at(field::CMDQ_DEPTH) & 0x1f) + 1;
            if e.cmdq_depth <= 2 {
                e.cmdq_support = false;
                e.cmdq_depth = 0;
            }
        }
        e.parts = parts;
        e.nr_parts = nr as u8;
        Some(e)
    }

    /// `mmc_card_set_blockaddr` rule: "cards with density > 2GiB are
    /// sector addressed".
    #[inline]
    #[must_use]
    pub const fn large_capacity(&self) -> bool {
        self.sectors > (2u32 * 1024 * 1024 * 1024) / 512
    }
    /// `mmc_card_can_discard`: `EXT_CSD_SEC_GB_CL_EN` set (trim) and rev >= 6
    /// (`MMC_DISCARD_FEATURE`).
    #[inline]
    #[must_use]
    pub const fn can_discard(&self) -> bool {
        self.rev >= 6 && self.sec_feature_support & sec_feature::GB_CL_EN != 0
    }
    /// `mmc_card_can_trim`: `EXT_CSD_SEC_GB_CL_EN`.
    #[inline]
    #[must_use]
    pub const fn can_trim(&self) -> bool {
        self.sec_feature_support & sec_feature::GB_CL_EN != 0
    }
    /// The partitions as a slice.
    pub fn partitions(&self) -> impl Iterator<Item = &Partition> + '_ {
        self.parts.iter().take(usize::from(self.nr_parts)).flatten()
    }

    /// `mmc_select_card_type`: which of the card's types the host also
    /// supports, with the resulting high-speed and HS200 clock limits.
    /// `host` is the host's capability set as [`HostMmcCaps`].
    #[must_use]
    pub fn select_card_type(&self, host: HostMmcCaps) -> SelectedType {
        let ct = self.card_type;
        let mut avail = MmcCardType::NONE;
        let mut hs_max_dtr = 0;
        let mut hs200_max_dtr = 0;
        if host.highspeed && ct.contains(MmcCardType::HS_26) {
            hs_max_dtr = HIGH_26_MAX_DTR;
            avail |= MmcCardType::HS_26;
        }
        if host.highspeed && ct.contains(MmcCardType::HS_52) {
            hs_max_dtr = HIGH_52_MAX_DTR;
            avail |= MmcCardType::HS_52;
        }
        if (host.ddr_1_8v || host.ddr_3_3v) && ct.contains(MmcCardType::DDR_1_8V) {
            hs_max_dtr = HIGH_DDR_MAX_DTR;
            avail |= MmcCardType::DDR_1_8V;
        }
        if host.ddr_1_2v && ct.contains(MmcCardType::DDR_1_2V) {
            hs_max_dtr = HIGH_DDR_MAX_DTR;
            avail |= MmcCardType::DDR_1_2V;
        }
        if host.hs200_1_8v && ct.contains(MmcCardType::HS200_1_8V) {
            hs200_max_dtr = HS200_MAX_DTR;
            avail |= MmcCardType::HS200_1_8V;
        }
        if host.hs200_1_2v && ct.contains(MmcCardType::HS200_1_2V) {
            hs200_max_dtr = HS200_MAX_DTR;
            avail |= MmcCardType::HS200_1_2V;
        }
        if host.hs400_1_8v && ct.contains(MmcCardType::HS400_1_8V) {
            hs200_max_dtr = HS200_MAX_DTR;
            avail |= MmcCardType::HS400_1_8V;
        }
        if host.hs400_1_2v && ct.contains(MmcCardType::HS400_1_2V) {
            hs200_max_dtr = HS200_MAX_DTR;
            avail |= MmcCardType::HS400_1_2V;
        }
        if host.hs400_es && self.strobe_support != 0 && avail.intersects(MmcCardType::HS400) {
            avail |= MmcCardType::HS400ES;
        }
        SelectedType {
            avail,
            hs_max_dtr,
            hs200_max_dtr,
        }
    }
}

/// The host-side capabilities `mmc_select_card_type` consults
/// (`MMC_CAP_MMC_HIGHSPEED`, `MMC_CAP_*_DDR`, `MMC_CAP2_HS200_*`,
/// `MMC_CAP2_HS400_*`, `MMC_CAP2_HS400_ES`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HostMmcCaps {
    /// `MMC_CAP_MMC_HIGHSPEED`.
    pub highspeed: bool,
    /// `MMC_CAP_3_3V_DDR`.
    pub ddr_3_3v: bool,
    /// `MMC_CAP_1_8V_DDR`.
    pub ddr_1_8v: bool,
    /// `MMC_CAP_1_2V_DDR`.
    pub ddr_1_2v: bool,
    /// `MMC_CAP2_HS200_1_8V_SDR`.
    pub hs200_1_8v: bool,
    /// `MMC_CAP2_HS200_1_2V_SDR`.
    pub hs200_1_2v: bool,
    /// `MMC_CAP2_HS400_1_8V`.
    pub hs400_1_8v: bool,
    /// `MMC_CAP2_HS400_1_2V`.
    pub hs400_1_2v: bool,
    /// `MMC_CAP2_HS400_ES`.
    pub hs400_es: bool,
}

/// What `mmc_select_card_type` decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct SelectedType {
    /// `card->mmc_avail_type`.
    pub avail: MmcCardType,
    /// `ext_csd.hs_max_dtr`.
    pub hs_max_dtr: u32,
    /// `ext_csd.hs200_max_dtr`.
    pub hs200_max_dtr: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An EXT_CSD like a 16 GiB eMMC 5.1 device.
    pub(crate) fn sample() -> [u8; 512] {
        let mut b = [0u8; 512];
        b[field::STRUCTURE] = 2;
        b[field::REV] = 8;
        b[field::SEC_CNT..field::SEC_CNT + 4].copy_from_slice(&(30_777_344u32).to_le_bytes());
        b[field::CARD_TYPE] = 0x57; // HS26|HS52|DDR1.8|HS200 1.8|HS400 1.8
        b[field::STROBE_SUPPORT] = 1;
        b[field::S_A_TIMEOUT] = 0x11;
        b[field::PART_CONFIG] = 0x08;
        b[field::PART_SWITCH_TIME] = 0;
        b[field::ERASE_GROUP_DEF] = 0;
        b[field::ERASE_TIMEOUT_MULT] = 1;
        b[field::HC_ERASE_GRP_SIZE] = 1;
        b[field::HC_WP_GRP_SIZE] = 16;
        b[field::BOOT_MULT] = 32; // 4 MiB boot partitions
        b[field::RPMB_MULT] = 32;
        b[field::PARTITION_SUPPORT] = 0x7;
        b[field::PARTITION_SETTING_COMPLETED] = 1;
        b[field::GP_SIZE_MULT] = 2; // gp0: 2 * 1 * 16 × 512 KiB
        b[field::TRIM_MULT] = 2;
        b[field::SEC_FEATURE_SUPPORT] = 0x55;
        b[field::GENERIC_CMD6_TIME] = 25; // 250 ms
        b[field::POWER_OFF_LONG_TIME] = 10;
        b[field::CACHE_SIZE..field::CACHE_SIZE + 4].copy_from_slice(&(65536u32).to_le_bytes());
        b[field::DATA_SECTOR_SIZE] = 0;
        b[field::BKOPS_SUPPORT] = 1;
        b[field::HPI_FEATURES] = 3;
        b[field::OUT_OF_INTERRUPT_TIME] = 10;
        b[field::ERASED_MEM_CONT] = 0;
        b[field::SUPPORTED_MODE] = 1;
        b[field::FIRMWARE_VERSION..field::FIRMWARE_VERSION + 8].copy_from_slice(b"ABCDEFGH");
        b[field::PRE_EOL_INFO] = 1;
        b[field::CMDQ_SUPPORT] = 1;
        b[field::CMDQ_DEPTH] = 15;
        b
    }

    #[test]
    fn decodes_sample() {
        let b = sample();
        let e = ExtCsd::decode(&b[..], 3, true, true).unwrap();
        assert_eq!(e.rev, 8);
        assert_eq!(e.sectors, 30_777_344);
        assert!(e.large_capacity());
        assert!(e.card_type.contains(MmcCardType::HS400_1_8V));
        assert_eq!(e.sa_timeout, 1 << 0x11);
        assert_eq!(e.generic_cmd6_time_ms, 250);
        assert_eq!(e.part_time_ms, MIN_PART_SWITCH_TIME_MS);
        assert_eq!(e.hc_erase_size, 1024);
        assert_eq!(e.hc_erase_timeout_ms, 300);
        assert_eq!(e.trim_timeout_ms, 600);
        assert!(e.can_trim() && e.can_discard());
        assert_eq!(e.cache_size_kib, 65536);
        assert_eq!(e.data_sector_size, 512);
        assert!(e.bkops && e.hpi);
        assert_eq!(e.hpi_cmd, 12);
        assert_eq!(e.out_of_int_time_ms, 100);
        assert_eq!(&e.fwrev, b"ABCDEFGH");
        assert!(e.ffu_capable);
        assert!(e.cmdq_support);
        assert_eq!(e.cmdq_depth, 16);
        // boot0, boot1, gp0, rpmb
        let parts: std::vec::Vec<_> = e.partitions().copied().collect();
        assert_eq!(parts.len(), 4);
        assert_eq!(parts[0].size, 32 << 17);
        assert!(parts[0].force_ro);
        assert_eq!(parts[1].part_cfg, 2);
        assert_eq!(parts[2].area, PartitionArea::GeneralPurpose);
        assert_eq!(parts[2].size, (2u64 * 16) << 19);
        assert_eq!(parts[3].area, PartitionArea::Rpmb);
        // Host gates
        let e2 = ExtCsd::decode(&b[..], 3, false, false).unwrap();
        assert_eq!(e2.nr_parts, 1);
        // Structure check
        let mut bad = b;
        bad[field::STRUCTURE] = 3;
        assert!(ExtCsd::decode(&bad[..], 3, true, true).is_none());
        assert!(ExtCsd::decode(&bad[..], 2, true, true).is_some());
    }

    #[test]
    fn card_type_selection_and_switch_arg() {
        let b = sample();
        let e = ExtCsd::decode(&b[..], 3, true, true).unwrap();
        let sel = e.select_card_type(HostMmcCaps {
            highspeed: true,
            ddr_1_8v: true,
            hs200_1_8v: true,
            ..HostMmcCaps::default()
        });
        assert_eq!(sel.hs_max_dtr, HIGH_DDR_MAX_DTR);
        assert_eq!(sel.hs200_max_dtr, HS200_MAX_DTR);
        assert!(sel.avail.contains(MmcCardType::HS200_1_8V));
        assert!(!sel.avail.contains(MmcCardType::HS400_1_8V));
        let sel = e.select_card_type(HostMmcCaps {
            highspeed: true,
            hs200_1_8v: true,
            hs400_1_8v: true,
            hs400_es: true,
            ..HostMmcCaps::default()
        });
        assert!(sel.avail.contains(MmcCardType::HS400ES));
        let none = e.select_card_type(HostMmcCaps::default());
        assert!(none.avail.is_empty());
        assert_eq!(none.hs_max_dtr, 0);
        assert_eq!(
            switch_arg(CMD_SET_NORMAL, field::BUS_WIDTH as u8, bus_width::W8),
            0x03b7_0201
        );
    }
}
