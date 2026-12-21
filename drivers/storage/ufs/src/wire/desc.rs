//! Query request vocabulary and the descriptors a host reads (UFS 3.1/4.0
//! §14; Linux `include/ufs/ufs.h` `enum query_opcode`, `enum desc_idn`,
//! `enum flag_idn`, `enum attr_idn`, `enum device_desc_param` ...).
//!
//! Descriptor fields are big-endian. Accessors read through
//! [`ByteSource`] and treat bytes past the descriptor's own length
//! (byte 0) as zero, as Linux does by reading into a zeroed buffer.

use hw::ByteSource;

/// `QUERY_DESC_MAX_SIZE`: the largest descriptor a single READ DESCRIPTOR
/// returns.
pub const QUERY_DESC_MAX_SIZE: usize = 255;
/// `QUERY_DESC_MIN_SIZE`.
pub const QUERY_DESC_MIN_SIZE: usize = 2;
/// `QUERY_DESC_HDR_SIZE`.
pub const QUERY_DESC_HDR_SIZE: usize = 2;
/// `QUERY_DESC_LENGTH_OFFSET`.
pub const QUERY_DESC_LENGTH_OFFSET: usize = 0;
/// `QUERY_DESC_DESC_TYPE_OFFSET`.
pub const QUERY_DESC_DESC_TYPE_OFFSET: usize = 1;

/// Query opcodes (`enum query_opcode`).
pub mod query_opcode {
    /// `UPIU_QUERY_OPCODE_NOP`.
    pub const NOP: u8 = 0x0;
    /// `UPIU_QUERY_OPCODE_READ_DESC`.
    pub const READ_DESC: u8 = 0x1;
    /// `UPIU_QUERY_OPCODE_WRITE_DESC`.
    pub const WRITE_DESC: u8 = 0x2;
    /// `UPIU_QUERY_OPCODE_READ_ATTR`.
    pub const READ_ATTR: u8 = 0x3;
    /// `UPIU_QUERY_OPCODE_WRITE_ATTR`.
    pub const WRITE_ATTR: u8 = 0x4;
    /// `UPIU_QUERY_OPCODE_READ_FLAG`.
    pub const READ_FLAG: u8 = 0x5;
    /// `UPIU_QUERY_OPCODE_SET_FLAG`.
    pub const SET_FLAG: u8 = 0x6;
    /// `UPIU_QUERY_OPCODE_CLEAR_FLAG`.
    pub const CLEAR_FLAG: u8 = 0x7;
    /// `UPIU_QUERY_OPCODE_TOGGLE_FLAG`.
    pub const TOGGLE_FLAG: u8 = 0x8;
}

/// Query functions (`UPIU_QUERY_FUNC_*`).
pub mod query_function {
    /// `UPIU_QUERY_FUNC_STANDARD_READ_REQUEST`.
    pub const STANDARD_READ: u8 = 0x01;
    /// `UPIU_QUERY_FUNC_STANDARD_WRITE_REQUEST`.
    pub const STANDARD_WRITE: u8 = 0x81;

    /// The function Linux pairs with `opcode` (`ufshcd_query_flag()`,
    /// `ufshcd_query_attr()`, `__ufshcd_query_descriptor()`): write for
    /// WRITE_DESC, WRITE_ATTR and SET/CLEAR/TOGGLE_FLAG, read otherwise.
    #[inline]
    #[must_use]
    pub const fn for_opcode(opcode: u8) -> u8 {
        use super::query_opcode as op;
        match opcode {
            op::WRITE_DESC | op::WRITE_ATTR | op::SET_FLAG | op::CLEAR_FLAG | op::TOGGLE_FLAG => {
                STANDARD_WRITE
            }
            _ => STANDARD_READ,
        }
    }
}

/// Query response codes (`QUERY_RESULT_*`).
pub mod query_result {
    /// `QUERY_RESULT_SUCCESS`.
    pub const SUCCESS: u8 = 0x00;
    /// `QUERY_RESULT_NOT_READABLE`.
    pub const NOT_READABLE: u8 = 0xF6;
    /// `QUERY_RESULT_NOT_WRITEABLE`.
    pub const NOT_WRITEABLE: u8 = 0xF7;
    /// `QUERY_RESULT_ALREADY_WRITTEN`.
    pub const ALREADY_WRITTEN: u8 = 0xF8;
    /// `QUERY_RESULT_INVALID_LENGTH`.
    pub const INVALID_LENGTH: u8 = 0xF9;
    /// `QUERY_RESULT_INVALID_VALUE`.
    pub const INVALID_VALUE: u8 = 0xFA;
    /// `QUERY_RESULT_INVALID_SELECTOR`.
    pub const INVALID_SELECTOR: u8 = 0xFB;
    /// `QUERY_RESULT_INVALID_INDEX`.
    pub const INVALID_INDEX: u8 = 0xFC;
    /// `QUERY_RESULT_INVALID_IDN`: Linux maps it to `-EOPNOTSUPP` and
    /// stops retrying.
    pub const INVALID_IDN: u8 = 0xFD;
    /// `QUERY_RESULT_INVALID_OPCODE`.
    pub const INVALID_OPCODE: u8 = 0xFE;
    /// `QUERY_RESULT_GENERAL_FAILURE`.
    pub const GENERAL_FAILURE: u8 = 0xFF;
}

/// Descriptor ids (`enum desc_idn`).
pub mod desc_idn {
    /// `QUERY_DESC_IDN_DEVICE`.
    pub const DEVICE: u8 = 0x0;
    /// `QUERY_DESC_IDN_CONFIGURATION`.
    pub const CONFIGURATION: u8 = 0x1;
    /// `QUERY_DESC_IDN_UNIT`.
    pub const UNIT: u8 = 0x2;
    /// `QUERY_DESC_IDN_INTERCONNECT`.
    pub const INTERCONNECT: u8 = 0x4;
    /// `QUERY_DESC_IDN_STRING`.
    pub const STRING: u8 = 0x5;
    /// `QUERY_DESC_IDN_GEOMETRY`.
    pub const GEOMETRY: u8 = 0x7;
    /// `QUERY_DESC_IDN_POWER`.
    pub const POWER: u8 = 0x8;
    /// `QUERY_DESC_IDN_HEALTH`.
    pub const HEALTH: u8 = 0x9;
    /// `QUERY_DESC_IDN_MAX`.
    pub const MAX: u8 = 0xA;
}

/// Flag ids (`enum flag_idn`).
pub mod flag_idn {
    /// `QUERY_FLAG_IDN_FDEVICEINIT`.
    pub const FDEVICEINIT: u8 = 0x01;
    /// `QUERY_FLAG_IDN_PERMANENT_WPE`.
    pub const PERMANENT_WPE: u8 = 0x02;
    /// `QUERY_FLAG_IDN_PWR_ON_WPE`.
    pub const PWR_ON_WPE: u8 = 0x03;
    /// `QUERY_FLAG_IDN_BKOPS_EN`.
    pub const BKOPS_EN: u8 = 0x04;
    /// `QUERY_FLAG_IDN_LIFE_SPAN_MODE_ENABLE`.
    pub const LIFE_SPAN_MODE_ENABLE: u8 = 0x05;
    /// `QUERY_FLAG_IDN_PURGE_ENABLE`.
    pub const PURGE_ENABLE: u8 = 0x06;
    /// `QUERY_FLAG_IDN_FPHYRESOURCEREMOVAL`.
    pub const FPHYRESOURCEREMOVAL: u8 = 0x08;
    /// `QUERY_FLAG_IDN_BUSY_RTC`.
    pub const BUSY_RTC: u8 = 0x09;
    /// `QUERY_FLAG_IDN_PERMANENTLY_DISABLE_FW_UPDATE`.
    pub const PERMANENTLY_DISABLE_FW_UPDATE: u8 = 0x0B;
    /// `QUERY_FLAG_IDN_WB_EN`.
    pub const WB_EN: u8 = 0x0E;
    /// `QUERY_FLAG_IDN_WB_BUFF_FLUSH_EN`.
    pub const WB_BUFF_FLUSH_EN: u8 = 0x0F;
    /// `QUERY_FLAG_IDN_WB_BUFF_FLUSH_DURING_HIBERN8`.
    pub const WB_BUFF_FLUSH_DURING_HIBERN8: u8 = 0x10;
}

/// Attribute ids (`enum attr_idn`), the ones Linux's core uses.
pub mod attr_idn {
    /// `QUERY_ATTR_IDN_BOOT_LU_EN`.
    pub const BOOT_LU_EN: u8 = 0x00;
    /// `QUERY_ATTR_IDN_POWER_MODE`.
    pub const POWER_MODE: u8 = 0x02;
    /// `QUERY_ATTR_IDN_ACTIVE_ICC_LVL`.
    pub const ACTIVE_ICC_LVL: u8 = 0x03;
    /// `QUERY_ATTR_IDN_OOO_DATA_EN`.
    pub const OOO_DATA_EN: u8 = 0x04;
    /// `QUERY_ATTR_IDN_BKOPS_STATUS`.
    pub const BKOPS_STATUS: u8 = 0x05;
    /// `QUERY_ATTR_IDN_PURGE_STATUS`.
    pub const PURGE_STATUS: u8 = 0x06;
    /// `QUERY_ATTR_IDN_MAX_DATA_IN`.
    pub const MAX_DATA_IN: u8 = 0x07;
    /// `QUERY_ATTR_IDN_MAX_DATA_OUT`.
    pub const MAX_DATA_OUT: u8 = 0x08;
    /// `QUERY_ATTR_IDN_REF_CLK_FREQ`.
    pub const REF_CLK_FREQ: u8 = 0x0A;
    /// `QUERY_ATTR_IDN_CONF_DESC_LOCK`.
    pub const CONF_DESC_LOCK: u8 = 0x0B;
    /// `QUERY_ATTR_IDN_MAX_NUM_OF_RTT`.
    pub const MAX_NUM_OF_RTT: u8 = 0x0C;
    /// `QUERY_ATTR_IDN_EE_CONTROL`.
    pub const EE_CONTROL: u8 = 0x0D;
    /// `QUERY_ATTR_IDN_EE_STATUS`.
    pub const EE_STATUS: u8 = 0x0E;
    /// `QUERY_ATTR_IDN_SECONDS_PASSED`.
    pub const SECONDS_PASSED: u8 = 0x0F;
    /// `QUERY_ATTR_IDN_FFU_STATUS`.
    pub const FFU_STATUS: u8 = 0x14;
    /// `QUERY_ATTR_IDN_REF_CLK_GATING_WAIT_TIME`.
    pub const REF_CLK_GATING_WAIT_TIME: u8 = 0x17;
    /// `QUERY_ATTR_IDN_CASE_ROUGH_TEMP`.
    pub const CASE_ROUGH_TEMP: u8 = 0x18;
    /// `QUERY_ATTR_IDN_HIGH_TEMP_BOUND`.
    pub const HIGH_TEMP_BOUND: u8 = 0x19;
    /// `QUERY_ATTR_IDN_LOW_TEMP_BOUND`.
    pub const LOW_TEMP_BOUND: u8 = 0x1a;
    /// `QUERY_ATTR_IDN_WB_FLUSH_STATUS`.
    pub const WB_FLUSH_STATUS: u8 = 0x1C;
    /// `QUERY_ATTR_IDN_AVAIL_WB_BUFF_SIZE`.
    pub const AVAIL_WB_BUFF_SIZE: u8 = 0x1D;
    /// `QUERY_ATTR_IDN_WB_BUFF_LIFE_TIME_EST`.
    pub const WB_BUFF_LIFE_TIME_EST: u8 = 0x1e;
    /// `QUERY_ATTR_IDN_CURR_WB_BUFF_SIZE`.
    pub const CURR_WB_BUFF_SIZE: u8 = 0x1f;
    /// `QUERY_ATTR_IDN_TIMESTAMP` (64-bit).
    pub const TIMESTAMP: u8 = 0x30;
    /// Device-level exception identifier.
    pub const DEV_LVL_EXCEPTION_ID: u8 = 0x34;
    /// WriteBooster resize hint.
    pub const WB_BUF_RESIZE_HINT: u8 = 0x3c;
    /// WriteBooster resize enable and direction.
    pub const WB_BUF_RESIZE_EN: u8 = 0x3d;
    /// WriteBooster resize status.
    pub const WB_BUF_RESIZE_STATUS: u8 = 0x3e;
}

/// `bRefClkFreq` values (`enum ufs_ref_clk_freq`).
pub mod ref_clk {
    /// `REF_CLK_FREQ_19_2_MHZ`.
    pub const MHZ_19_2: u32 = 0;
    /// `REF_CLK_FREQ_26_MHZ`.
    pub const MHZ_26: u32 = 1;
    /// `REF_CLK_FREQ_38_4_MHZ`.
    pub const MHZ_38_4: u32 = 2;
    /// `REF_CLK_FREQ_52_MHZ`.
    pub const MHZ_52: u32 = 3;

    /// `ufs_get_bref_clk_from_hz()`: the attribute value for a reference
    /// clock in Hz, or `None` (`REF_CLK_FREQ_INVAL`).
    #[inline]
    #[must_use]
    pub const fn from_hz(hz: u64) -> Option<u32> {
        match hz {
            19_200_000 => Some(MHZ_19_2),
            26_000_000 => Some(MHZ_26),
            38_400_000 => Some(MHZ_38_4),
            52_000_000 => Some(MHZ_52),
            _ => None,
        }
    }
}

/// `MASK_QUERY_UPIU_FLAG_LOC`: a flag's value is bit 0 of the low byte of
/// the response value.
#[inline]
#[must_use]
pub const fn flag_value(value: u32) -> bool {
    (value & 0xFF) & 0x1 != 0
}

/// Why a descriptor read back is unusable (`ufshcd_read_desc_param()`
/// checks).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DescError {
    /// Byte 1 is not the descriptor id asked for ("invalid desc_id").
    Type {
        /// The id asked for.
        want: u8,
        /// What byte 1 says.
        got: u8,
    },
    /// The descriptor is shorter than its header, or shorter than the
    /// parameter offset Linux reads ("Invalid offset").
    Length(u8),
}

/// Validate a descriptor header: byte 1 must be `idn` and byte 0 at least
/// `min_len` (Linux: `param_offset >= buff_len` is `-EINVAL`). Returns the
/// descriptor length.
#[inline]
pub fn check_header<B: ByteSource + ?Sized>(
    buf: &B,
    idn: u8,
    min_len: usize,
) -> Result<u8, DescError> {
    if buf.len() < QUERY_DESC_HDR_SIZE {
        return Err(DescError::Length(0));
    }
    let len = buf.u8_at(QUERY_DESC_LENGTH_OFFSET);
    let ty = buf.u8_at(QUERY_DESC_DESC_TYPE_OFFSET);
    if ty != idn {
        return Err(DescError::Type { want: idn, got: ty });
    }
    if (len as usize) < min_len.max(QUERY_DESC_HDR_SIZE) {
        return Err(DescError::Length(len));
    }
    Ok(len)
}

/// Restrict parsing to one complete response. Use with an allocation
/// large enough for the maximum descriptor, after checking the actual
/// transfer length. A short prefix is valid only for raw partial reads.
pub fn complete(data: &[u8], idn: u8) -> Result<&[u8], DescError> {
    let len = check_header(data, idn, QUERY_DESC_HDR_SIZE)?;
    data.get(..usize::from(len)).ok_or(DescError::Length(len))
}

/// Byte `i` of a descriptor, zero past its declared length or the buffer.
#[inline]
fn at<B: ByteSource + ?Sized>(b: &B, i: usize) -> u8 {
    let len = if b.is_empty() {
        0
    } else {
        usize::from(b.u8_at(0)).min(b.len())
    };
    if i < len { b.u8_at(i) } else { 0 }
}

#[inline]
fn be16<B: ByteSource + ?Sized>(b: &B, i: usize) -> u16 {
    u16::from_be_bytes([at(b, i), at(b, i + 1)])
}

#[inline]
fn be32<B: ByteSource + ?Sized>(b: &B, i: usize) -> u32 {
    u32::from_be_bytes([at(b, i), at(b, i + 1), at(b, i + 2), at(b, i + 3)])
}

#[inline]
fn be64<B: ByteSource + ?Sized>(b: &B, i: usize) -> u64 {
    (u64::from(be32(b, i)) << 32) | u64::from(be32(b, i + 4))
}

/// Device descriptor offsets (`enum device_desc_param`).
pub mod device_param {
    /// `DEVICE_DESC_PARAM_DEVICE_TYPE`.
    pub const DEVICE_TYPE: usize = 0x2;
    /// `DEVICE_DESC_PARAM_DEVICE_CLASS`.
    pub const DEVICE_CLASS: usize = 0x3;
    /// `DEVICE_DESC_PARAM_DEVICE_SUB_CLASS`.
    pub const DEVICE_SUB_CLASS: usize = 0x4;
    /// `DEVICE_DESC_PARAM_PRTCL`.
    pub const PRTCL: usize = 0x5;
    /// `DEVICE_DESC_PARAM_NUM_LU`.
    pub const NUM_LU: usize = 0x6;
    /// `DEVICE_DESC_PARAM_NUM_WLU`.
    pub const NUM_WLU: usize = 0x7;
    /// `DEVICE_DESC_PARAM_BOOT_ENBL`.
    pub const BOOT_ENBL: usize = 0x8;
    /// `DEVICE_DESC_PARAM_INIT_PWR_MODE`.
    pub const INIT_PWR_MODE: usize = 0xA;
    /// `DEVICE_DESC_PARAM_HIGH_PR_LUN`.
    pub const HIGH_PR_LUN: usize = 0xB;
    /// `DEVICE_DESC_PARAM_SPEC_VER`.
    pub const SPEC_VER: usize = 0x10;
    /// `DEVICE_DESC_PARAM_MANF_DATE`.
    pub const MANF_DATE: usize = 0x12;
    /// `DEVICE_DESC_PARAM_MANF_NAME`.
    pub const MANF_NAME: usize = 0x14;
    /// `DEVICE_DESC_PARAM_PRDCT_NAME`.
    pub const PRDCT_NAME: usize = 0x15;
    /// `DEVICE_DESC_PARAM_SN`.
    pub const SN: usize = 0x16;
    /// `DEVICE_DESC_PARAM_OEM_ID`.
    pub const OEM_ID: usize = 0x17;
    /// `DEVICE_DESC_PARAM_MANF_ID`.
    pub const MANF_ID: usize = 0x18;
    /// `DEVICE_DESC_PARAM_UD_OFFSET`.
    pub const UD_OFFSET: usize = 0x1A;
    /// `DEVICE_DESC_PARAM_UD_LEN`.
    pub const UD_LEN: usize = 0x1B;
    /// `DEVICE_DESC_PARAM_RTT_CAP`.
    pub const RTT_CAP: usize = 0x1C;
    /// `DEVICE_DESC_PARAM_FRQ_RTC`.
    pub const FRQ_RTC: usize = 0x1d;
    /// `DEVICE_DESC_PARAM_UFS_FEAT`.
    pub const UFS_FEAT: usize = 0x1F;
    /// `DEVICE_DESC_PARAM_Q_DPTH`.
    pub const Q_DPTH: usize = 0x21;
    /// `DEVICE_DESC_PARAM_DEV_VER`.
    pub const DEV_VER: usize = 0x22;
    /// `DEVICE_DESC_PARAM_PRDCT_REV`.
    pub const PRDCT_REV: usize = 0x2A;
    /// `DEVICE_DESC_PARAM_EXT_UFS_FEATURE_SUP`.
    pub const EXT_UFS_FEATURE_SUP: usize = 0x4F;
    /// Extended WriteBooster support.
    pub const EXT_WB_SUP: usize = 0x4d;
    /// Preserve user space.
    pub const WB_PRESRV_USRSPC_EN: usize = 0x53;
    /// Shared or dedicated buffer mode.
    pub const WB_TYPE: usize = 0x54;
    /// Shared WriteBooster allocation units.
    pub const WB_SHARED_ALLOC_UNITS: usize = 0x55;
}

/// The device descriptor fields Linux uses (`ufs_get_device_desc()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct DeviceDesc {
    /// `bLength`.
    pub length: u8,
    /// `bDeviceSubClass`.
    pub sub_class: u8,
    /// `bNumberLU`.
    pub num_lu: u8,
    /// `bNumberWLU`.
    pub num_wlu: u8,
    /// `bBootEnable`.
    pub boot_enable: u8,
    /// `bInitPowerMode`.
    pub init_power_mode: u8,
    /// `bHighPriorityLUN`.
    pub high_priority_lun: u8,
    /// `wSpecVersion` (BCD, e.g. 0x0310 for UFS 3.1).
    pub spec_version: u16,
    /// `wManufactureDate`.
    pub manufacture_date: u16,
    /// `iManufacturerName`: string descriptor index.
    pub manufacturer_name: u8,
    /// `iProductName`.
    pub product_name: u8,
    /// `iSerialNumber`.
    pub serial_number: u8,
    /// `iOemID`.
    pub oem_id: u8,
    /// `wManufacturerID` (JEDEC id; the device quirk table key).
    pub manufacturer_id: u16,
    /// `bDeviceRTTCap`.
    pub rtt_cap: u8,
    /// `bUFSFeaturesSupport`.
    pub ufs_features: u8,
    /// `bQueueDepth` (0: no shared queueing).
    pub queue_depth: u8,
    /// `wDeviceVersion`.
    pub device_version: u16,
    /// `iProductRevisionLevel`.
    pub product_revision: u8,
    /// `dExtendedUFSFeaturesSupport`.
    pub ext_ufs_features: u32,
    /// `wPeriodicRTCUpdate`. Bit 9 selects the absolute time base.
    pub periodic_rtc_update: u16,
    /// Extended WriteBooster feature bitmap.
    pub ext_wb_support: u16,
    /// WriteBooster preserve user space flag.
    pub wb_preserve_user_space: u8,
    /// WriteBooster buffer type. Zero is dedicated, one shared.
    pub wb_type: u8,
    /// Shared WriteBooster allocation in allocation units.
    pub wb_shared_units: u32,
}

impl DeviceDesc {
    /// Smallest device descriptor that holds every field Linux needs
    /// before the extended features (`bQueueDepth`, `wDeviceVersion`).
    pub const MIN_LEN: usize = 0x24;

    /// Parse a READ DESCRIPTOR(DEVICE) result.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, DescError> {
        use device_param as p;
        let length = check_header(b, desc_idn::DEVICE, Self::MIN_LEN)?;
        Ok(Self {
            length,
            sub_class: at(b, p::DEVICE_SUB_CLASS),
            num_lu: at(b, p::NUM_LU),
            num_wlu: at(b, p::NUM_WLU),
            boot_enable: at(b, p::BOOT_ENBL),
            init_power_mode: at(b, p::INIT_PWR_MODE),
            high_priority_lun: at(b, p::HIGH_PR_LUN),
            spec_version: be16(b, p::SPEC_VER),
            manufacture_date: be16(b, p::MANF_DATE),
            manufacturer_name: at(b, p::MANF_NAME),
            product_name: at(b, p::PRDCT_NAME),
            serial_number: at(b, p::SN),
            oem_id: at(b, p::OEM_ID),
            manufacturer_id: be16(b, p::MANF_ID),
            rtt_cap: at(b, p::RTT_CAP),
            ufs_features: at(b, p::UFS_FEAT),
            queue_depth: at(b, p::Q_DPTH),
            device_version: be16(b, p::DEV_VER),
            product_revision: at(b, p::PRDCT_REV),
            ext_ufs_features: be32(b, p::EXT_UFS_FEATURE_SUP),
            periodic_rtc_update: be16(b, p::FRQ_RTC),
            ext_wb_support: be16(b, p::EXT_WB_SUP),
            wb_preserve_user_space: at(b, p::WB_PRESRV_USRSPC_EN),
            wb_type: at(b, p::WB_TYPE),
            wb_shared_units: be32(b, p::WB_SHARED_ALLOC_UNITS),
        })
    }

    /// `hba->luns_avail` (`bNumberLU + bNumberWLU`).
    #[inline]
    #[must_use]
    pub const fn luns_avail(&self) -> u32 {
        self.num_lu as u32 + self.num_wlu as u32
    }

    /// Commands per LUN Linux allows (`ufs_get_device_desc()`): with
    /// shared queueing (`bQueueDepth` > 0) `min(nutrs, bQueueDepth) - 1`
    /// for the reserved device-management tag, else the host's queue.
    #[inline]
    #[must_use]
    pub const fn cmd_per_lun(&self, nutrs: u32, can_queue: u32) -> u32 {
        if self.queue_depth == 0 {
            can_queue
        } else {
            let d = if nutrs < self.queue_depth as u32 {
                nutrs
            } else {
                self.queue_depth as u32
            };
            d.saturating_sub(1)
        }
    }

    /// Does the device support the UFS 4.0 timestamp attribute
    /// (`dev_info->timestamp_sup` without the quirk)?
    #[inline]
    #[must_use]
    pub const fn timestamp_supported(&self) -> bool {
        self.spec_version >= 0x400
    }
}

/// Encode a device descriptor (models and tests). `len` bytes are
/// meaningful (Linux devices report 0x59 or more; UFS 2.x 0x40).
#[must_use]
pub fn encode_device(d: &DeviceDesc, len: u8) -> [u8; QUERY_DESC_MAX_SIZE] {
    use device_param as p;
    let mut b = [0u8; QUERY_DESC_MAX_SIZE];
    b[0] = len;
    b[1] = desc_idn::DEVICE;
    b[p::DEVICE_SUB_CLASS] = d.sub_class;
    b[p::NUM_LU] = d.num_lu;
    b[p::NUM_WLU] = d.num_wlu;
    b[p::BOOT_ENBL] = d.boot_enable;
    b[p::INIT_PWR_MODE] = d.init_power_mode;
    b[p::HIGH_PR_LUN] = d.high_priority_lun;
    b[p::SPEC_VER..p::SPEC_VER + 2].copy_from_slice(&d.spec_version.to_be_bytes());
    b[p::MANF_DATE..p::MANF_DATE + 2].copy_from_slice(&d.manufacture_date.to_be_bytes());
    b[p::MANF_NAME] = d.manufacturer_name;
    b[p::PRDCT_NAME] = d.product_name;
    b[p::SN] = d.serial_number;
    b[p::OEM_ID] = d.oem_id;
    b[p::MANF_ID..p::MANF_ID + 2].copy_from_slice(&d.manufacturer_id.to_be_bytes());
    b[p::RTT_CAP] = d.rtt_cap;
    b[p::UFS_FEAT] = d.ufs_features;
    b[p::Q_DPTH] = d.queue_depth;
    b[p::DEV_VER..p::DEV_VER + 2].copy_from_slice(&d.device_version.to_be_bytes());
    b[p::PRDCT_REV] = d.product_revision;
    b[p::EXT_UFS_FEATURE_SUP..p::EXT_UFS_FEATURE_SUP + 4]
        .copy_from_slice(&d.ext_ufs_features.to_be_bytes());
    b[p::FRQ_RTC..p::FRQ_RTC + 2].copy_from_slice(&d.periodic_rtc_update.to_be_bytes());
    b[p::EXT_WB_SUP..p::EXT_WB_SUP + 2].copy_from_slice(&d.ext_wb_support.to_be_bytes());
    b[p::WB_PRESRV_USRSPC_EN] = d.wb_preserve_user_space;
    b[p::WB_TYPE] = d.wb_type;
    b[p::WB_SHARED_ALLOC_UNITS..p::WB_SHARED_ALLOC_UNITS + 4]
        .copy_from_slice(&d.wb_shared_units.to_be_bytes());
    b
}

/// Geometry descriptor offsets (`enum geometry_desc_param`).
pub mod geometry_param {
    /// `GEOMETRY_DESC_PARAM_DEV_CAP` (`qTotalRawDeviceCapacity`, 512-byte units).
    pub const DEV_CAP: usize = 0x4;
    /// `GEOMETRY_DESC_PARAM_MAX_NUM_LUN`.
    pub const MAX_NUM_LUN: usize = 0xC;
    /// `GEOMETRY_DESC_PARAM_SEG_SIZE`.
    pub const SEG_SIZE: usize = 0xD;
    /// `GEOMETRY_DESC_PARAM_ALLOC_UNIT_SIZE`.
    pub const ALLOC_UNIT_SIZE: usize = 0x11;
    /// `GEOMETRY_DESC_PARAM_MIN_BLK_SIZE`.
    pub const MIN_BLK_SIZE: usize = 0x12;
    /// `GEOMETRY_DESC_PARAM_OPT_RD_BLK_SIZE`.
    pub const OPT_RD_BLK_SIZE: usize = 0x13;
    /// `GEOMETRY_DESC_PARAM_OPT_WR_BLK_SIZE`.
    pub const OPT_WR_BLK_SIZE: usize = 0x14;
    /// `GEOMETRY_DESC_PARAM_RPMB_RW_SIZE`.
    pub const RPMB_RW_SIZE: usize = 0x17;
}

/// The geometry descriptor fields Linux uses
/// (`ufshcd_device_geo_params_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct GeometryDesc {
    /// `qTotalRawDeviceCapacity`, in 512-byte units.
    pub raw_capacity: u64,
    /// `bMaxNumberLU` (0: 8 LUs, 1: 32 LUs).
    pub max_num_lun: u8,
    /// `dSegmentSize`, 512-byte units.
    pub segment_size: u32,
    /// `bAllocationUnitSize`, segments.
    pub alloc_unit_size: u8,
    /// `bMinAddrBlockSize`, 512-byte units.
    pub min_block_size: u8,
    /// `bRPMB_ReadWriteSize`.
    pub rpmb_rw_size: u8,
}

impl GeometryDesc {
    /// Smallest geometry descriptor carrying the fields above.
    pub const MIN_LEN: usize = 0x18;

    /// Parse.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, DescError> {
        use geometry_param as p;
        check_header(b, desc_idn::GEOMETRY, Self::MIN_LEN)?;
        Ok(Self {
            raw_capacity: be64(b, p::DEV_CAP),
            max_num_lun: at(b, p::MAX_NUM_LUN),
            segment_size: be32(b, p::SEG_SIZE),
            alloc_unit_size: at(b, p::ALLOC_UNIT_SIZE),
            min_block_size: at(b, p::MIN_BLK_SIZE),
            rpmb_rw_size: at(b, p::RPMB_RW_SIZE),
        })
    }

    /// `dev_info.max_lu_supported`: 32 for `bMaxNumberLU` 1, 8 for 0,
    /// `None` for a value Linux leaves unset.
    #[inline]
    #[must_use]
    pub const fn max_lu_supported(&self) -> Option<u8> {
        match self.max_num_lun {
            0 => Some(8),
            1 => Some(32),
            _ => None,
        }
    }
}

/// Encode a geometry descriptor (models and tests).
#[must_use]
pub fn encode_geometry(g: &GeometryDesc) -> [u8; 0x59] {
    use geometry_param as p;
    let mut b = [0u8; 0x59];
    b[0] = 0x59;
    b[1] = desc_idn::GEOMETRY;
    b[p::DEV_CAP..p::DEV_CAP + 8].copy_from_slice(&g.raw_capacity.to_be_bytes());
    b[p::MAX_NUM_LUN] = g.max_num_lun;
    b[p::SEG_SIZE..p::SEG_SIZE + 4].copy_from_slice(&g.segment_size.to_be_bytes());
    b[p::ALLOC_UNIT_SIZE] = g.alloc_unit_size;
    b[p::MIN_BLK_SIZE] = g.min_block_size;
    b[p::RPMB_RW_SIZE] = g.rpmb_rw_size;
    b
}

/// Unit descriptor offsets (`enum unit_desc_param`).
pub mod unit_param {
    /// `UNIT_DESC_PARAM_UNIT_INDEX`.
    pub const UNIT_INDEX: usize = 0x2;
    /// `UNIT_DESC_PARAM_LU_ENABLE`.
    pub const LU_ENABLE: usize = 0x3;
    /// `UNIT_DESC_PARAM_BOOT_LUN_ID`.
    pub const BOOT_LUN_ID: usize = 0x4;
    /// `UNIT_DESC_PARAM_LU_WR_PROTECT`.
    pub const LU_WR_PROTECT: usize = 0x5;
    /// `UNIT_DESC_PARAM_LU_Q_DEPTH`.
    pub const LU_Q_DEPTH: usize = 0x6;
    /// `UNIT_DESC_PARAM_MEM_TYPE`.
    pub const MEM_TYPE: usize = 0x8;
    /// `UNIT_DESC_PARAM_LOGICAL_BLK_SIZE` (log2 bytes).
    pub const LOGICAL_BLK_SIZE: usize = 0xA;
    /// `UNIT_DESC_PARAM_LOGICAL_BLK_COUNT`.
    pub const LOGICAL_BLK_COUNT: usize = 0xB;
    /// `UNIT_DESC_PARAM_ERASE_BLK_SIZE`.
    pub const ERASE_BLK_SIZE: usize = 0x13;
    /// `UNIT_DESC_PARAM_PROVISIONING_TYPE`.
    pub const PROVISIONING_TYPE: usize = 0x17;
    /// `UNIT_DESC_PARAM_PHY_MEM_RSRC_CNT`.
    pub const PHY_MEM_RSRC_CNT: usize = 0x18;
    /// Dedicated WriteBooster buffer allocation.
    pub const WB_BUF_ALLOC_UNITS: usize = 0x29;
}

/// Whether `bLUWriteProtect` blocks writes under the current
/// `fPowerOnWPEn`. Reserved codes are treated as read-only.
/// Linux `enum ufs_lu_wp_type` in drivers/scsi/ufs/ufs.h.
#[must_use]
pub const fn write_protected(code: u8, power_on: bool) -> bool {
    match code {
        0 => false,
        1 => power_on,
        _ => true,
    }
}

/// A unit descriptor (one per logical unit, index = LUN).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UnitDesc {
    /// `bUnitIndex`.
    pub unit_index: u8,
    /// `bLUEnable`.
    pub lu_enable: u8,
    /// `bBootLunID`.
    pub boot_lun_id: u8,
    /// `bLUWriteProtect` (`enum ufs_lu_wp_type`).
    pub lu_write_protect: u8,
    /// `bLUQueueDepth`.
    pub lu_queue_depth: u8,
    /// `bMemoryType`.
    pub memory_type: u8,
    /// `bLogicalBlockSize`: log2 of the block size in bytes.
    pub logical_block_size: u8,
    /// `qLogicalBlockCount`.
    pub logical_block_count: u64,
    /// `dEraseBlockSize`.
    pub erase_block_size: u32,
    /// `bProvisioningType`.
    pub provisioning_type: u8,
    /// Dedicated WriteBooster buffer allocation units, when present.
    pub wb_alloc_units: u32,
}

impl UnitDesc {
    /// Smallest unit descriptor carrying the fields above.
    pub const MIN_LEN: usize = 0x18;

    /// Parse.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, DescError> {
        use unit_param as p;
        check_header(b, desc_idn::UNIT, Self::MIN_LEN)?;
        Ok(Self {
            unit_index: at(b, p::UNIT_INDEX),
            lu_enable: at(b, p::LU_ENABLE),
            boot_lun_id: at(b, p::BOOT_LUN_ID),
            lu_write_protect: at(b, p::LU_WR_PROTECT),
            lu_queue_depth: at(b, p::LU_Q_DEPTH),
            memory_type: at(b, p::MEM_TYPE),
            logical_block_size: at(b, p::LOGICAL_BLK_SIZE),
            logical_block_count: be64(b, p::LOGICAL_BLK_COUNT),
            erase_block_size: be32(b, p::ERASE_BLK_SIZE),
            provisioning_type: at(b, p::PROVISIONING_TYPE),
            wb_alloc_units: if b.len() >= 0x2d && b.u8_at(0) >= 0x2d {
                be32(b, p::WB_BUF_ALLOC_UNITS)
            } else {
                0
            },
        })
    }

    /// Block size in bytes (`1 << bLogicalBlockSize`), `None` if the shift
    /// is out of range.
    #[inline]
    #[must_use]
    pub const fn block_bytes(&self) -> Option<u32> {
        if self.logical_block_size < 32 {
            Some(1 << self.logical_block_size)
        } else {
            None
        }
    }

    /// Capacity in bytes, saturating.
    #[inline]
    #[must_use]
    pub const fn capacity_bytes(&self) -> u64 {
        match self.block_bytes() {
            Some(b) => self.logical_block_count.saturating_mul(b as u64),
            None => 0,
        }
    }
}

/// Encode a unit descriptor (models and tests).
#[must_use]
pub fn encode_unit(u: &UnitDesc) -> [u8; 0x2D] {
    use unit_param as p;
    let mut b = [0u8; 0x2D];
    b[0] = 0x2D;
    b[1] = desc_idn::UNIT;
    b[p::UNIT_INDEX] = u.unit_index;
    b[p::LU_ENABLE] = u.lu_enable;
    b[p::BOOT_LUN_ID] = u.boot_lun_id;
    b[p::LU_WR_PROTECT] = u.lu_write_protect;
    b[p::LU_Q_DEPTH] = u.lu_queue_depth;
    b[p::MEM_TYPE] = u.memory_type;
    b[p::LOGICAL_BLK_SIZE] = u.logical_block_size;
    b[p::LOGICAL_BLK_COUNT..p::LOGICAL_BLK_COUNT + 8]
        .copy_from_slice(&u.logical_block_count.to_be_bytes());
    b[p::ERASE_BLK_SIZE..p::ERASE_BLK_SIZE + 4].copy_from_slice(&u.erase_block_size.to_be_bytes());
    b[p::PROVISIONING_TYPE] = u.provisioning_type;
    b[p::WB_BUF_ALLOC_UNITS..p::WB_BUF_ALLOC_UNITS + 4]
        .copy_from_slice(&u.wb_alloc_units.to_be_bytes());
    b
}

/// The interconnect descriptor (`enum interconnect_desc_param`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct InterconnectDesc {
    /// `bcdUniproVersion`.
    pub unipro_version: u16,
    /// `bcdMphyVersion`.
    pub mphy_version: u16,
}

impl InterconnectDesc {
    /// Parse.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, DescError> {
        check_header(b, desc_idn::INTERCONNECT, 6)?;
        Ok(Self {
            unipro_version: be16(b, 2),
            mphy_version: be16(b, 4),
        })
    }
}

/// Decode a string descriptor (UTF-16BE after the 2-byte header) into
/// `dst` as ASCII, replacing characters outside `0x20..=0x7e` with a space
/// (`ufshcd_read_string_desc(.., SD_ASCII_STD)` +
/// `ufshcd_remove_non_printable()`). Returns the bytes written.
pub fn string_ascii<B: ByteSource + ?Sized>(b: &B, dst: &mut [u8]) -> Result<usize, DescError> {
    let len = usize::from(check_header(b, desc_idn::STRING, QUERY_DESC_HDR_SIZE)?).min(b.len());
    let chars = (len - QUERY_DESC_HDR_SIZE) / 2;
    let n = chars.min(dst.len());
    for (i, d) in dst.iter_mut().enumerate().take(n) {
        let c = u16::from_be_bytes(b.array_at(QUERY_DESC_HDR_SIZE + 2 * i));
        *d = if (0x20..=0x7e).contains(&c) {
            c as u8
        } else {
            b' '
        };
    }
    Ok(n)
}

/// Encode an ASCII string as a string descriptor (models and tests).
#[must_use]
pub fn encode_string(s: &[u8]) -> [u8; QUERY_DESC_MAX_SIZE] {
    let mut b = [0u8; QUERY_DESC_MAX_SIZE];
    let n = s.len().min((QUERY_DESC_MAX_SIZE - 2) / 2);
    b[0] = (2 + 2 * n) as u8;
    b[1] = desc_idn::STRING;
    for (i, c) in s.iter().take(n).enumerate() {
        b[2 + 2 * i..4 + 2 * i].copy_from_slice(&u16::from(*c).to_be_bytes());
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn function_for_opcode() {
        use query_opcode as op;
        assert_eq!(query_function::for_opcode(op::READ_DESC), 0x01);
        assert_eq!(query_function::for_opcode(op::READ_FLAG), 0x01);
        assert_eq!(query_function::for_opcode(op::READ_ATTR), 0x01);
        for o in [
            op::WRITE_DESC,
            op::WRITE_ATTR,
            op::SET_FLAG,
            op::CLEAR_FLAG,
            op::TOGGLE_FLAG,
        ] {
            assert_eq!(query_function::for_opcode(o), 0x81);
        }
        assert!(flag_value(0x0000_0001));
        assert!(!flag_value(0x0000_0100));
        assert_eq!(ref_clk::from_hz(19_200_000), Some(0));
        assert_eq!(ref_clk::from_hz(1), None);
    }

    #[test]
    fn header_checks() {
        let d = encode_device(&DeviceDesc::default(), 0x59);
        assert_eq!(check_header(&d[..], desc_idn::DEVICE, 0x24), Ok(0x59));
        assert_eq!(
            check_header(&d[..], desc_idn::UNIT, 2),
            Err(DescError::Type { want: 2, got: 0 })
        );
        let short = encode_device(&DeviceDesc::default(), 0x10);
        assert_eq!(DeviceDesc::parse(&short[..]), Err(DescError::Length(0x10)));
        assert_eq!(check_header(&[0u8][..], 0, 2), Err(DescError::Length(0)));
    }

    #[test]
    fn device_fields_past_length_read_zero() {
        let d = DeviceDesc {
            ext_ufs_features: 0xdead_beef,
            queue_depth: 32,
            ..DeviceDesc::default()
        };
        let full = encode_device(&d, 0x59);
        assert_eq!(
            DeviceDesc::parse(&full[..]).unwrap().ext_ufs_features,
            0xdead_beef
        );
        let short = encode_device(&d, 0x40);
        let p = DeviceDesc::parse(&short[..]).unwrap();
        assert_eq!(p.ext_ufs_features, 0);
        assert_eq!(p.queue_depth, 32);
        assert_eq!(p.cmd_per_lun(32, 31), 31);
        assert_eq!(
            DeviceDesc {
                queue_depth: 8,
                ..p
            }
            .cmd_per_lun(32, 31),
            7
        );
        assert_eq!(
            DeviceDesc {
                queue_depth: 0,
                ..p
            }
            .cmd_per_lun(32, 31),
            31
        );
    }

    #[test]
    fn strings() {
        let s = encode_string(b"QEMU UFS\x01");
        let mut out = [0u8; 32];
        let n = string_ascii(&s[..], &mut out).unwrap();
        assert_eq!(&out[..n], b"QEMU UFS ");
        let mut small = [0u8; 4];
        assert_eq!(string_ascii(&s[..], &mut small), Ok(4));
        assert_eq!(&small, b"QEMU");
    }

    proptest! {
        #[test]
        fn device_roundtrip(nl: u8, nw: u8, sv: u16, mid: u16, qd: u8, pn: u8, sn: u8, ext: u32) {
            let d = DeviceDesc { length: 0x59, num_lu: nl, num_wlu: nw, spec_version: sv, manufacturer_id: mid, queue_depth: qd, product_name: pn, serial_number: sn, ext_ufs_features: ext, ..DeviceDesc::default() };
            prop_assert_eq!(DeviceDesc::parse(&encode_device(&d, 0x59)[..]), Ok(d));
        }

        #[test]
        fn unit_roundtrip(idx: u8, en: u8, wp: u8, qd: u8, bs in 0u8..40, cnt: u64, ers: u32) {
            let u = UnitDesc { unit_index: idx, lu_enable: en, lu_write_protect: wp, lu_queue_depth: qd, logical_block_size: bs, logical_block_count: cnt, erase_block_size: ers, ..UnitDesc::default() };
            let p = UnitDesc::parse(&encode_unit(&u)[..]).unwrap();
            prop_assert_eq!(p, u);
            prop_assert_eq!(p.block_bytes().is_some(), bs < 32);
        }

        #[test]
        fn geometry_roundtrip(cap: u64, ml in 0u8..3, seg: u32) {
            let g = GeometryDesc { raw_capacity: cap, max_num_lun: ml, segment_size: seg, ..GeometryDesc::default() };
            let p = GeometryDesc::parse(&encode_geometry(&g)[..]).unwrap();
            prop_assert_eq!(p, g);
            prop_assert_eq!(p.max_lu_supported().is_some(), ml < 2);
        }

        #[test]
        fn string_roundtrip(s in "[ -~]{0,126}") {
            let d = encode_string(s.as_bytes());
            let mut out = [0u8; 200];
            let n = string_ascii(&d[..], &mut out).unwrap();
            prop_assert_eq!(&out[..n], s.as_bytes());
        }

        #[test]
        fn parsers_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..300)) {
            let _ = DeviceDesc::parse(&bytes[..]);
            let _ = GeometryDesc::parse(&bytes[..]);
            let _ = UnitDesc::parse(&bytes[..]);
            let _ = InterconnectDesc::parse(&bytes[..]);
            let mut out = [0u8; 8];
            let _ = string_ascii(&bytes[..], &mut out);
        }
    }
}
