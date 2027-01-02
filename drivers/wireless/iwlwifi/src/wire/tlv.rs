//! The firmware file (`iwlwifi-*.ucode`): the TLV container of `fw/file.h`
//! and the validation `iwl_parse_tlv_firmware()` (`iwl-drv.c`) applies,
//! without allocation: [`FwFile::parse`] checks the header and every TLV
//! once and keeps a `Copy` summary ([`FwInfo`]); sections, the image
//! loader and the command-version table are slices of the caller's bytes,
//! found again by walking the TLVs when asked for.
//!
//! ```text
//! struct iwl_tlv_ucode_header {           // 88 bytes
//!     __le32 zero;                        // 0: a TLV file (v1/v2 files start with a version)
//!     __le32 magic;                       // IWL_TLV_UCODE_MAGIC
//!     u8 human_readable[64];
//!     __le32 ver;                         // major/minor/API/serial
//!     __le32 build;
//!     __le64 ignore;
//!     u8 data[];                          // TLVs, each { __le32 type; __le32 length; u8 data[length]; } padded to 4
//! };
//! ```

use core::fmt;
use core::ops::Range;

/// `IWL_TLV_UCODE_MAGIC` ("IWL\n").
pub const IWL_TLV_UCODE_MAGIC: u32 = 0x0a4c_5749;
/// Size of `struct iwl_tlv_ucode_header` up to `data`.
pub const HEADER_LEN: usize = 88;
/// Size of `struct iwl_ucode_tlv` up to `data`.
pub const TLV_HEADER_LEN: usize = 8;
/// `FW_VER_HUMAN_READABLE_SZ`.
pub const HUMAN_READABLE_LEN: usize = 64;
/// `CPU1_CPU2_SEPARATOR_SECTION`: the offset of the section dividing the
/// LMAC (CPU1) sections from the UMAC (CPU2) sections.
pub const CPU1_CPU2_SEPARATOR_SECTION: u32 = 0xFFFF_CCCC;
/// `PAGING_SEPARATOR_SECTION`: the offset of the section dividing the UMAC
/// sections from the paging (virtual) sections.
pub const PAGING_SEPARATOR_SECTION: u32 = 0xAAAA_BBBB;
/// `FW_ADDR_CACHE_CONTROL`: masked off device addresses from the file.
pub const FW_ADDR_CACHE_CONTROL: u32 = 0xC000_0000;
/// `FW_PAGING_SIZE`: 4 KiB.
pub const FW_PAGING_SIZE: u32 = 1 << 12;
/// `MAX_PAGING_IMAGE_SIZE`: 32 blocks of 32 KiB.
pub const MAX_PAGING_IMAGE_SIZE: u32 = 32 * 8 * FW_PAGING_SIZE;
/// `IWL_STATION_COUNT_MAX`.
pub const IWL_STATION_COUNT_MAX: u32 = 16;
/// `IWL_FW_MAX_LINKS`.
pub const IWL_FW_MAX_LINKS: u32 = 4;
/// `NUM_IWL_UCODE_TLV_API` rounded up to 32-bit words.
pub const API_WORDS: usize = 3;
/// `NUM_IWL_UCODE_TLV_CAPA` rounded up to 32-bit words.
pub const CAPA_WORDS: usize = 5;
/// `IWL_TRANS_CURRENT_PC_NAME_MAX_BYTES + 4`: `struct iwl_pc_data`.
pub const PC_DATA_LEN: usize = 36;

/// `enum iwl_ucode_tlv_type`: the TLV types the transport or the summary
/// reads (every other type is walked over, as Linux's `default:` does).
#[allow(missing_docs)]
pub mod ty {
    pub const INST: u32 = 1;
    pub const DATA: u32 = 2;
    pub const INIT: u32 = 3;
    pub const INIT_DATA: u32 = 4;
    pub const BOOT: u32 = 5;
    pub const PROBE_MAX_LEN: u32 = 6;
    /// `IWL_UCODE_TLV_PAN` (DVM) / `IWL_UCODE_TLV_MEM_DESC`.
    pub const PAN: u32 = 7;
    pub const RUNT_EVTLOG_PTR: u32 = 8;
    pub const RUNT_EVTLOG_SIZE: u32 = 9;
    pub const RUNT_ERRLOG_PTR: u32 = 10;
    pub const INIT_EVTLOG_PTR: u32 = 11;
    pub const INIT_EVTLOG_SIZE: u32 = 12;
    pub const INIT_ERRLOG_PTR: u32 = 13;
    pub const ENHANCE_SENS_TBL: u32 = 14;
    pub const PHY_CALIBRATION_SIZE: u32 = 15;
    pub const WOWLAN_INST: u32 = 16;
    pub const WOWLAN_DATA: u32 = 17;
    pub const FLAGS: u32 = 18;
    pub const SEC_RT: u32 = 19;
    pub const SEC_INIT: u32 = 20;
    pub const SEC_WOWLAN: u32 = 21;
    pub const DEF_CALIB: u32 = 22;
    pub const PHY_SKU: u32 = 23;
    pub const SECURE_SEC_RT: u32 = 24;
    pub const SECURE_SEC_INIT: u32 = 25;
    pub const SECURE_SEC_WOWLAN: u32 = 26;
    pub const NUM_OF_CPU: u32 = 27;
    pub const CSCHEME: u32 = 28;
    pub const API_CHANGES_SET: u32 = 29;
    pub const ENABLED_CAPABILITIES: u32 = 30;
    pub const N_SCAN_CHANNELS: u32 = 31;
    pub const PAGING: u32 = 32;
    pub const SEC_RT_USNIFFER: u32 = 34;
    pub const FW_VERSION: u32 = 36;
    pub const FW_DBG_DEST: u32 = 38;
    pub const FW_DBG_CONF: u32 = 39;
    pub const FW_DBG_TRIGGER: u32 = 40;
    pub const CMD_VERSIONS: u32 = 48;
    pub const FW_GSCAN_CAPA: u32 = 50;
    pub const FW_MEM_SEG: u32 = 51;
    pub const IML: u32 = 52;
    pub const UMAC_DEBUG_ADDRS: u32 = 54;
    pub const LMAC_DEBUG_ADDRS: u32 = 55;
    pub const FW_RECOVERY_INFO: u32 = 57;
    pub const HW_TYPE: u32 = 58;
    pub const FW_FSEQ_VERSION: u32 = 60;
    pub const PHY_INTEGRATION_VERSION: u32 = 61;
    pub const PNVM_VERSION: u32 = 62;
    pub const PNVM_SKU: u32 = 64;
    pub const SEC_TABLE_ADDR: u32 = 66;
    pub const D3_KEK_KCK_ADDR: u32 = 67;
    pub const CURRENT_PC: u32 = 68;
    pub const FSEQ_BIN_VERSION: u32 = 72;
    pub const CMD_BIOS_TABLE: u32 = 73;
    pub const PNVM_DATA: u32 = 74;
    /// `IWL_UCODE_TLV_CONST_BASE`.
    pub const CONST_BASE: u32 = 0x100;
    pub const FW_NUM_STATIONS: u32 = CONST_BASE;
    pub const FW_NUM_LINKS: u32 = CONST_BASE + 1;
    pub const FW_NUM_BEACONS: u32 = CONST_BASE + 2;
    pub const FW_NUM_MCAST_KEY_ENTRIES: u32 = CONST_BASE + 3;
    pub const FW_NAN_MAX_CHAN_SWITCH_TIME: u32 = CONST_BASE + 4;
    /// `IWL_UCODE_TLV_FW_DBG_DUMP_LST`.
    pub const FW_DBG_DUMP_LST: u32 = 0x1000;
}

/// `enum iwl_ucode_type`: which image of the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UcodeType {
    /// `IWL_UCODE_REGULAR`: the runtime image (`SEC_RT`).
    Regular,
    /// `IWL_UCODE_INIT`: the calibration image (`SEC_INIT`).
    Init,
    /// `IWL_UCODE_WOWLAN` (`SEC_WOWLAN`).
    Wowlan,
    /// `IWL_UCODE_REGULAR_USNIFFER` (`SEC_RT_USNIFFER`).
    RegularUsniffer,
}

impl UcodeType {
    /// Does a section TLV of type `t` belong to this image?
    #[must_use]
    pub const fn owns(self, t: u32) -> bool {
        match self {
            UcodeType::Regular => t == ty::SEC_RT || t == ty::SECURE_SEC_RT,
            UcodeType::Init => t == ty::SEC_INIT || t == ty::SECURE_SEC_INIT,
            UcodeType::Wowlan => t == ty::SEC_WOWLAN || t == ty::SECURE_SEC_WOWLAN,
            UcodeType::RegularUsniffer => t == ty::SEC_RT_USNIFFER,
        }
    }
    /// The image index (`enum iwl_ucode_type` value).
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// Why a firmware file was refused: each variant is one of
/// `iwl_parse_tlv_firmware()`'s `-EINVAL` paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TlvError {
    /// Shorter than the TLV header ("uCode has invalid length").
    TooShort {
        /// Bytes given.
        len: usize,
    },
    /// The first word is not zero: a v1/v2 (DVM) file.
    NotTlv,
    /// "invalid uCode magic".
    BadMagic(u32),
    /// A TLV runs past the end of the file ("invalid TLV len" / "invalid
    /// aligned TLV len").
    Truncated {
        /// The TLV type.
        ty: u32,
        /// Its declared length.
        len: u32,
        /// Bytes left after its header.
        left: usize,
    },
    /// Bytes after the last TLV too few for a header ("invalid TLV after
    /// parsing").
    Trailing {
        /// How many.
        len: usize,
    },
    /// A TLV whose length its type does not allow ("TLV %d has invalid
    /// size").
    BadLength {
        /// The TLV type.
        ty: u32,
        /// Its length.
        len: u32,
    },
    /// A TLV whose value Linux refuses (`tlv_error`, CPU count, station or
    /// link count, default calibration image, paging size).
    BadValue {
        /// The TLV type.
        ty: u32,
        /// The offending value.
        value: u32,
    },
    /// A second `CMD_BIOS_TABLE` ("Duplicate TLV type").
    Duplicate {
        /// The TLV type.
        ty: u32,
    },
}

impl fmt::Display for TlvError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            TlvError::TooShort { len } => write!(f, "uCode has invalid length: {len}"),
            TlvError::NotTlv => f.write_str("not a TLV firmware file (v1/v2 layout)"),
            TlvError::BadMagic(m) => write!(f, "invalid uCode magic: {m:#x}"),
            TlvError::Truncated { ty, len, left } => {
                write!(
                    f,
                    "invalid TLV len: type {ty} length {len}, {left} bytes left"
                )
            }
            TlvError::Trailing { len } => write!(f, "invalid TLV after parsing: {len} bytes"),
            TlvError::BadLength { ty, len } => write!(f, "TLV {ty} has invalid size: {len}"),
            TlvError::BadValue { ty, value } => write!(f, "TLV {ty} has invalid value {value:#x}"),
            TlvError::Duplicate { ty } => write!(f, "duplicate TLV type {ty:#x}"),
        }
    }
}

/// One TLV: its type, the offset of its data in the TLV area, and the data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// `type`.
    pub ty: u32,
    /// Offset of `data` from the start of the TLV area.
    pub offset: usize,
    /// `data[length]` (without padding).
    pub data: &'a [u8],
}

impl Tlv<'_> {
    /// The value of a 4-byte TLV.
    #[must_use]
    pub fn u32(&self) -> u32 {
        le32(self.data, 0)
    }
    /// `length`.
    #[must_use]
    pub fn len(&self) -> u32 {
        self.data.len() as u32
    }
    /// Is the TLV empty?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }
}

#[inline]
fn le32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

/// The length of a TLV with `len` data bytes once padded, or `None` on
/// overflow: `ALIGN(len, 4)`.
#[must_use]
pub const fn padded(len: u32) -> Option<usize> {
    match (len as usize).checked_add(3) {
        Some(v) => Some(v & !3),
        None => None,
    }
}

/// The TLVs of a TLV area, in order, as `iwl_parse_tlv_firmware()`'s loop
/// walks them. Yields `Err` once (and then nothing) on a malformed area.
#[derive(Debug, Clone)]
pub struct Tlvs<'a> {
    area: &'a [u8],
    pos: usize,
    done: bool,
}

impl<'a> Tlvs<'a> {
    /// Walk `area` (the bytes after the file header).
    #[must_use]
    pub const fn new(area: &'a [u8]) -> Self {
        Self {
            area,
            pos: 0,
            done: false,
        }
    }
}

impl<'a> Iterator for Tlvs<'a> {
    type Item = Result<Tlv<'a>, TlvError>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let left = self.area.len() - self.pos;
        if left == 0 {
            self.done = true;
            return None;
        }
        if left < TLV_HEADER_LEN {
            self.done = true;
            return Some(Err(TlvError::Trailing { len: left }));
        }
        let ty = le32(self.area, self.pos);
        let len = le32(self.area, self.pos + 4);
        let after = left - TLV_HEADER_LEN;
        // linux: "invalid TLV len" (len < tlv_len), then "invalid aligned
        // TLV len" (len < ALIGN(tlv_len, 4)); one check covers both.
        match padded(len) {
            Some(p) if p <= after => {
                let start = self.pos + TLV_HEADER_LEN;
                let data = &self.area[start..start + len as usize];
                self.pos = start + p;
                Some(Ok(Tlv {
                    ty,
                    offset: start,
                    data,
                }))
            }
            _ => {
                self.done = true;
                Some(Err(TlvError::Truncated {
                    ty,
                    len,
                    left: after,
                }))
            }
        }
    }
}

/// `IWL_UCODE_MAJOR` .. `IWL_UCODE_SERIAL` of a `ver` word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UcodeVersion {
    /// Bits 31:24.
    pub major: u8,
    /// Bits 23:16.
    pub minor: u8,
    /// Bits 15:8.
    pub api: u8,
    /// Bits 7:0.
    pub serial: u8,
}

impl UcodeVersion {
    /// Split a `ver` word.
    #[must_use]
    pub const fn from_word(v: u32) -> Self {
        Self {
            major: (v >> 24) as u8,
            minor: (v >> 16) as u8,
            api: (v >> 8) as u8,
            serial: v as u8,
        }
    }
}

impl fmt::Display for UcodeVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}.{}.{}.{}",
            self.major, self.minor, self.api, self.serial
        )
    }
}

/// `struct iwl_tlv_calib_ctrl`: which calibrations an image runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Calib {
    /// `flow_trigger`: run by the firmware's own flow.
    pub flow_trigger: u32,
    /// `event_trigger`: run on an event.
    pub event_trigger: u32,
}

/// What the TLVs say, as Linux stores it in `struct iwl_fw`,
/// `struct iwl_ucode_capabilities` and `trans->dbg` (only the members a
/// transport or a firmware-error decoder reads). Slices of the file are
/// ranges into the TLV area.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FwInfo {
    /// `IWL_UCODE_TLV_FLAGS` (the first word; `PAN` sets bit 0).
    pub flags: u32,
    /// `_api`: one bit per `enum iwl_ucode_tlv_api`.
    pub api: [u32; API_WORDS],
    /// `_capa`: one bit per `enum iwl_ucode_tlv_capa`.
    pub capa: [u32; CAPA_WORDS],
    /// `max_probe_length`.
    pub max_probe_length: Option<u32>,
    /// `standard_phy_calibration_size`.
    pub phy_calibration_size: Option<u32>,
    /// `n_scan_channels`.
    pub n_scan_channels: Option<u32>,
    /// `phy_config` (`IWL_UCODE_TLV_PHY_SKU`).
    pub phy_config: Option<u32>,
    /// `default_calib` per [`UcodeType`] (`IWL_UCODE_TLV_DEF_CALIB`): the
    /// calibrations each image runs by itself and on an event.
    pub default_calib: [Calib; 4],
    /// `is_dual_cpus`: `NUM_OF_CPU` was 2.
    pub dual_cpus: bool,
    /// `paging_mem_size` of the regular (and usniffer) image.
    pub paging_mem_size: u32,
    /// `IWL_UCODE_TLV_FW_VERSION`: `major`, `minor`, `local_comp`.
    pub fw_version: Option<(u32, u32, u32)>,
    /// `init_evtlog_ptr`, `init_evtlog_size`, `init_errlog_ptr`.
    pub init_log: (u32, u32, u32),
    /// `inst_evtlog_ptr`, `inst_evtlog_size`, `inst_errlog_ptr`.
    pub inst_log: (u32, u32, u32),
    /// `umac_error_event_table` from `UMAC_DEBUG_ADDRS` (cache-control bits
    /// masked; honoured from 22000 on).
    pub umac_error_table: Option<u32>,
    /// `lmac_error_event_table[0]` from `LMAC_DEBUG_ADDRS`.
    pub lmac_error_table: Option<u32>,
    /// `error_log_addr`, `error_log_size` (`FW_RECOVERY_INFO`).
    pub recovery_info: Option<(u32, u32)>,
    /// `num_stations`.
    pub num_stations: Option<u32>,
    /// `num_links`.
    pub num_links: Option<u32>,
    /// `num_beacons`.
    pub num_beacons: Option<u32>,
    /// `dbg.dump_mask` (`FW_DBG_DUMP_LST`).
    pub dump_mask: Option<u32>,
    /// `enhance_sensitivity_table`.
    pub enhance_sensitivity_table: bool,
    /// A `SEC_RT_USNIFFER` image is present.
    pub usniffer_images: bool,
    /// Section TLVs per [`UcodeType`].
    pub sections: [u16; 4],
    /// `fw->iml` (the image loader the AX210+ ROM runs first).
    pub iml: Option<Range<usize>>,
    /// `cmd_versions` (whole `struct iwl_fw_cmd_version`s only).
    pub cmd_versions: Option<Range<usize>>,
    /// `pnvm_data` (the first `PNVM_DATA` TLV).
    pub pnvm_data: Option<Range<usize>>,
    /// The number of `FW_MEM_SEG` TLVs.
    pub mem_segs: u16,
    /// The number of `CURRENT_PC` entries.
    pub num_pc: u16,
}

impl FwInfo {
    const EMPTY: Self = Self {
        flags: 0,
        api: [0; API_WORDS],
        capa: [0; CAPA_WORDS],
        max_probe_length: None,
        phy_calibration_size: None,
        n_scan_channels: None,
        phy_config: None,
        default_calib: [Calib {
            flow_trigger: 0,
            event_trigger: 0,
        }; 4],
        dual_cpus: false,
        paging_mem_size: 0,
        fw_version: None,
        init_log: (0, 0, 0),
        inst_log: (0, 0, 0),
        umac_error_table: None,
        lmac_error_table: None,
        recovery_info: None,
        num_stations: None,
        num_links: None,
        num_beacons: None,
        dump_mask: None,
        enhance_sensitivity_table: false,
        usniffer_images: false,
        sections: [0; 4],
        iml: None,
        cmd_versions: None,
        pnvm_data: None,
        mem_segs: 0,
        num_pc: 0,
    };

    /// `fw_has_api()`.
    #[must_use]
    pub const fn has_api(&self, bit: u32) -> bool {
        let w = (bit / 32) as usize;
        w < API_WORDS && self.api[w] & (1 << (bit % 32)) != 0
    }
    /// `fw_has_capa()`.
    #[must_use]
    pub const fn has_capa(&self, bit: u32) -> bool {
        let w = (bit / 32) as usize;
        w < CAPA_WORDS && self.capa[w] & (1 << (bit % 32)) != 0
    }
}

/// A parsed firmware file: the header fields and the validated TLV area.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FwFile<'a> {
    /// The TLV area (everything after the 88-byte header).
    pub area: &'a [u8],
    /// `ucode_ver`.
    pub ver: u32,
    /// `build`.
    pub build: u32,
    /// `human_readable` (NUL padded).
    pub human_readable: [u8; HUMAN_READABLE_LEN],
    /// The TLV summary.
    pub info: FwInfo,
}

impl<'a> FwFile<'a> {
    /// `iwl_parse_tlv_firmware()`: check the header, walk every TLV and
    /// apply Linux's per-type checks. `tlv_debug_addrs` is the family's
    /// [`FamilyInfo::tlv_debug_addrs`](crate::family::FamilyInfo::tlv_debug_addrs)
    /// (Linux ignores the debug-address TLVs before 22000).
    pub fn parse(file: &'a [u8], tlv_debug_addrs: bool) -> Result<Self, TlvError> {
        if file.len() < HEADER_LEN {
            return Err(TlvError::TooShort { len: file.len() });
        }
        if le32(file, 0) != 0 {
            return Err(TlvError::NotTlv);
        }
        let magic = le32(file, 4);
        if magic != IWL_TLV_UCODE_MAGIC {
            return Err(TlvError::BadMagic(magic));
        }
        let mut human_readable = [0u8; HUMAN_READABLE_LEN];
        human_readable.copy_from_slice(&file[8..8 + HUMAN_READABLE_LEN]);
        let area = &file[HEADER_LEN..];
        let mut info = FwInfo::EMPTY;
        let mut bios_tables = false;
        for t in Tlvs::new(area) {
            let t = t?;
            apply(&mut info, &mut bios_tables, &t, tlv_debug_addrs)?;
        }
        Ok(Self {
            area,
            ver: le32(file, 72),
            build: le32(file, 76),
            human_readable,
            info,
        })
    }

    /// The `ver` word split.
    #[must_use]
    pub const fn version(&self) -> UcodeVersion {
        UcodeVersion::from_word(self.ver)
    }

    /// The TLVs again (they were validated by [`parse`](Self::parse), so
    /// every item is `Ok`).
    pub fn tlvs(&self) -> impl Iterator<Item = Tlv<'a>> + 'a {
        Tlvs::new(self.area).filter_map(Result::ok)
    }

    /// The image loader, if the file has one.
    #[must_use]
    pub fn iml(&self) -> Option<&'a [u8]> {
        self.info.iml.clone().map(|r| &self.area[r])
    }

    /// The `CMD_VERSIONS` table.
    #[must_use]
    pub fn cmd_versions(&self) -> &'a [u8] {
        self.info
            .cmd_versions
            .clone()
            .map_or(&[], |r| &self.area[r])
    }

    /// `iwl_fw_lookup_notif_ver()`: the notification version the firmware
    /// declares for `group`/`cmd`, or `default`.
    #[must_use]
    pub fn notif_ver(&self, group: u8, cmd: u8, default: u8) -> u8 {
        lookup_version(self.cmd_versions(), group, cmd, true).unwrap_or(default)
    }

    /// `iwl_fw_lookup_cmd_ver()`: the command version, or `default`.
    #[must_use]
    pub fn cmd_ver(&self, group: u8, cmd: u8, default: u8) -> u8 {
        lookup_version(self.cmd_versions(), group, cmd, false).unwrap_or(default)
    }

    /// The sections of image `ty`, in file order.
    pub fn sections(&self, ty: UcodeType) -> impl Iterator<Item = Section<'a>> + 'a {
        self.tlvs()
            .filter(move |t| ty.owns(t.ty) && t.data.len() >= 4)
            .map(|t| Section {
                offset: le32(t.data, 0),
                data: &t.data[4..],
            })
    }

    /// Image `ty` split at its separators.
    pub fn image(&self, ty: UcodeType) -> Image<'a> {
        let mut n = 0usize;
        let mut lmac = None;
        let mut umac_end = None;
        for s in self.sections(ty) {
            if s.offset == CPU1_CPU2_SEPARATOR_SECTION || s.offset == PAGING_SEPARATOR_SECTION {
                if lmac.is_none() {
                    lmac = Some(n);
                } else if umac_end.is_none() {
                    umac_end = Some(n);
                }
            }
            n += 1;
        }
        Image {
            file: self.clone(),
            ty,
            split: split_counts(n, lmac, umac_end),
        }
    }
}

/// `iwl_pcie_get_num_sections()` three times, as `iwl_pcie_init_fw_sec()`
/// calls it: the sections up to the first separator are the LMAC's, then
/// (skipping the separator) the UMAC's up to the next, then (skipping that
/// one) the paging sections up to the next separator or the end.
///
/// `n` sections; `first`/`second` the indices of the first two separators.
/// Returns `(lmac, umac, paging)` counts.
#[must_use]
pub const fn split_counts(
    n: usize,
    first: Option<usize>,
    second: Option<usize>,
) -> (usize, usize, usize) {
    let lmac = match first {
        Some(i) => i,
        None => n,
    };
    let umac_start = lmac + 1;
    let umac = match second {
        Some(j) => j - umac_start,
        None => n.saturating_sub(umac_start),
    };
    let paging_start = umac_start + umac + 1;
    // The paging run ends at a third separator, which Linux would count no
    // further; a well-formed file has none.
    let paging = n.saturating_sub(paging_start);
    (lmac, umac, paging)
}

fn lookup_version(table: &[u8], group: u8, cmd: u8, notif: bool) -> Option<u8> {
    let (entries, _) = table.as_chunks::<4>();
    entries
        .iter()
        .find_map(|e| (e[0] == cmd && e[1] == group).then_some(if notif { e[3] } else { e[2] }))
}

/// One firmware section (`struct fw_sec`): where it goes in device memory
/// and its bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Section<'a> {
    /// The device address (or a separator value).
    pub offset: u32,
    /// The section's bytes.
    pub data: &'a [u8],
}

impl Section<'_> {
    /// Is this a separator, not code?
    #[must_use]
    pub const fn is_separator(&self) -> bool {
        self.offset == CPU1_CPU2_SEPARATOR_SECTION || self.offset == PAGING_SEPARATOR_SECTION
    }
}

/// One image of the file with its separators found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Image<'a> {
    file: FwFile<'a>,
    ty: UcodeType,
    split: (usize, usize, usize),
}

/// Which part of an image a DRAM chunk belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// `lmac_img[]` (CPU1).
    Lmac,
    /// `umac_img[]` (CPU2).
    Umac,
    /// `virtual_img[]` (paging).
    Paging,
}

impl<'a> Image<'a> {
    /// The image type.
    #[must_use]
    pub const fn ty(&self) -> UcodeType {
        self.ty
    }
    /// Number of LMAC, UMAC and paging sections.
    #[must_use]
    pub const fn counts(&self) -> (usize, usize, usize) {
        self.split
    }
    /// Is the image empty (no sections at all)?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.split.0 + self.split.1 + self.split.2 == 0
    }
    /// The code sections in context-info order (LMAC, UMAC, paging), each
    /// with its part and its index within the part. Separators are
    /// skipped.
    pub fn chunks(&self) -> impl Iterator<Item = (Part, usize, Section<'a>)> + 'a {
        let (l, u, p) = self.split;
        self.file
            .sections(self.ty)
            .enumerate()
            .filter_map(move |(i, s)| {
                if i < l {
                    Some((Part::Lmac, i, s))
                } else if i > l && i < l + 1 + u {
                    Some((Part::Umac, i - l - 1, s))
                } else if i > l + u + 1 && i < l + u + 2 + p {
                    Some((Part::Paging, i - l - u - 2, s))
                } else {
                    None
                }
            })
    }
    /// Bytes of DMA memory the image needs when each chunk starts on a
    /// `align`-byte boundary (`dma_alloc_coherent()` gives Linux page-aligned
    /// chunks), or `None` on overflow.
    #[must_use]
    pub fn dram_bytes(&self, align: usize) -> Option<usize> {
        self.chunks().try_fold(0usize, |acc, (_, _, s)| {
            acc.checked_add(align_up(s.data.len(), align)?)
        })
    }
}

/// Round `v` up to a power-of-two `align`, or `None` on overflow.
#[must_use]
pub const fn align_up(v: usize, align: usize) -> Option<usize> {
    match v.checked_add(align - 1) {
        Some(x) => Some(x & !(align - 1)),
        None => None,
    }
}

fn need(t: &Tlv<'_>, len: usize) -> Result<(), TlvError> {
    if t.data.len() == len {
        Ok(())
    } else {
        Err(TlvError::BadLength {
            ty: t.ty,
            len: t.len(),
        })
    }
}

fn need_u32(t: &Tlv<'_>) -> Result<u32, TlvError> {
    need(t, 4)?;
    Ok(t.u32())
}

/// One arm of `iwl_parse_tlv_firmware()`'s `switch (tlv_type)`.
fn apply(
    info: &mut FwInfo,
    bios_tables: &mut bool,
    t: &Tlv<'_>,
    tlv_debug_addrs: bool,
) -> Result<(), TlvError> {
    let range = t.offset..t.offset + t.data.len();
    match t.ty {
        ty::PROBE_MAX_LEN => info.max_probe_length = Some(need_u32(t)?),
        ty::PAN => {
            need(t, 0)?;
            info.flags |= 1;
        }
        ty::FLAGS => {
            if t.data.len() < 4 || !t.data.len().is_multiple_of(4) {
                return Err(TlvError::BadLength {
                    ty: t.ty,
                    len: t.len(),
                });
            }
            info.flags = t.u32();
        }
        ty::API_CHANGES_SET | ty::ENABLED_CAPABILITIES => {
            need(t, 8)?;
            let (index, bits) = (le32(t.data, 0) as usize, le32(t.data, 4));
            // linux: "api/capa flags index %d larger than supported by
            // driver" is a warning; the bits are dropped.
            if t.ty == ty::API_CHANGES_SET {
                if index < API_WORDS {
                    info.api[index] |= bits;
                }
            } else if index < CAPA_WORDS {
                info.capa[index] |= bits;
            }
        }
        ty::INIT_EVTLOG_PTR => info.init_log.0 = need_u32(t)?,
        ty::INIT_EVTLOG_SIZE => info.init_log.1 = need_u32(t)?,
        ty::INIT_ERRLOG_PTR => info.init_log.2 = need_u32(t)?,
        ty::RUNT_EVTLOG_PTR => info.inst_log.0 = need_u32(t)?,
        ty::RUNT_EVTLOG_SIZE => info.inst_log.1 = need_u32(t)?,
        ty::RUNT_ERRLOG_PTR => info.inst_log.2 = need_u32(t)?,
        ty::ENHANCE_SENS_TBL => {
            need(t, 0)?;
            info.enhance_sensitivity_table = true;
        }
        ty::PHY_CALIBRATION_SIZE => info.phy_calibration_size = Some(need_u32(t)?),
        ty::SEC_RT | ty::SECURE_SEC_RT => info.sections[0] += 1,
        ty::SEC_INIT | ty::SECURE_SEC_INIT => info.sections[1] += 1,
        ty::SEC_WOWLAN | ty::SECURE_SEC_WOWLAN => info.sections[2] += 1,
        ty::SEC_RT_USNIFFER => {
            info.usniffer_images = true;
            info.sections[3] += 1;
        }
        ty::DEF_CALIB => {
            need(t, 12)?;
            let image = le32(t.data, 0);
            if image >= 4 {
                return Err(TlvError::BadValue {
                    ty: t.ty,
                    value: image,
                });
            }
            info.default_calib[image as usize] = Calib {
                flow_trigger: le32(t.data, 4),
                event_trigger: le32(t.data, 8),
            };
        }
        ty::PHY_SKU => info.phy_config = Some(need_u32(t)?),
        ty::NUM_OF_CPU => {
            let n = need_u32(t)?;
            match n {
                1 => {}
                2 => info.dual_cpus = true,
                _ => return Err(TlvError::BadValue { ty: t.ty, value: n }),
            }
        }
        ty::N_SCAN_CHANNELS => info.n_scan_channels = Some(need_u32(t)?),
        ty::FW_VERSION => {
            need(t, 12)?;
            info.fw_version = Some((le32(t.data, 0), le32(t.data, 4), le32(t.data, 8)));
        }
        ty::FW_DBG_DUMP_LST => {
            // linux: "dbg lst mask size incorrect, skip".
            if t.data.len() == 4 {
                info.dump_mask = Some(t.u32());
            }
        }
        ty::PAGING => {
            let size = need_u32(t)?;
            if size > MAX_PAGING_IMAGE_SIZE || size & (FW_PAGING_SIZE - 1) != 0 {
                return Err(TlvError::BadValue {
                    ty: t.ty,
                    value: size,
                });
            }
            info.paging_mem_size = size;
        }
        ty::FW_MEM_SEG => {
            need(t, 12)?;
            info.mem_segs += 1;
        }
        ty::IML => info.iml = Some(range),
        ty::FW_RECOVERY_INFO => {
            need(t, 8)?;
            info.recovery_info = Some((le32(t.data, 0), le32(t.data, 4)));
        }
        ty::FW_FSEQ_VERSION => need(t, 52)?,
        ty::FW_NUM_STATIONS => {
            let n = need_u32(t)?;
            if n > IWL_STATION_COUNT_MAX {
                return Err(TlvError::BadValue { ty: t.ty, value: n });
            }
            info.num_stations = Some(n);
        }
        ty::FW_NUM_LINKS => {
            let n = need_u32(t)?;
            if n > IWL_FW_MAX_LINKS {
                return Err(TlvError::BadValue { ty: t.ty, value: n });
            }
            info.num_links = Some(n);
        }
        ty::FW_NUM_BEACONS => info.num_beacons = Some(need_u32(t)?),
        ty::FW_NUM_MCAST_KEY_ENTRIES | ty::FW_NAN_MAX_CHAN_SWITCH_TIME => {
            need_u32(t)?;
        }
        ty::UMAC_DEBUG_ADDRS => {
            need(t, 8)?;
            if tlv_debug_addrs {
                info.umac_error_table = Some(le32(t.data, 0) & !FW_ADDR_CACHE_CONTROL);
            }
        }
        ty::LMAC_DEBUG_ADDRS => {
            need(t, 32)?;
            if tlv_debug_addrs {
                info.lmac_error_table = Some(le32(t.data, 0) & !FW_ADDR_CACHE_CONTROL);
            }
        }
        ty::CMD_VERSIONS => {
            // linux: a ragged tail is logged and truncated, not refused.
            let whole = t.data.len() / 4 * 4;
            if info.cmd_versions.is_none() {
                info.cmd_versions = Some(range.start..range.start + whole);
            }
        }
        ty::CURRENT_PC => {
            if t.data.len() < PC_DATA_LEN {
                return Err(TlvError::BadLength {
                    ty: t.ty,
                    len: t.len(),
                });
            }
            info.num_pc = (t.data.len() / PC_DATA_LEN) as u16;
        }
        ty::PNVM_DATA => {
            if info.pnvm_data.is_none() {
                info.pnvm_data = Some(range);
            }
        }
        ty::CMD_BIOS_TABLE => {
            if !t.data.len().is_multiple_of(4) {
                return Err(TlvError::BadLength {
                    ty: t.ty,
                    len: t.len(),
                });
            }
            if *bios_tables {
                return Err(TlvError::Duplicate { ty: t.ty });
            }
            *bios_tables = true;
        }
        ty::FW_DBG_DEST => {
            if t.data.is_empty() {
                return Err(TlvError::BadLength { ty: t.ty, len: 0 });
            }
            // linux: version 1 needs the 20-byte header, version 0 the
            // 24-byte v1 header; any other version is logged and ignored.
            match t.data[0] {
                1 if t.data.len() < 20 => {
                    return Err(TlvError::BadLength {
                        ty: t.ty,
                        len: t.len(),
                    });
                }
                0 if t.data.len() < 24 => {
                    return Err(TlvError::BadLength {
                        ty: t.ty,
                        len: t.len(),
                    });
                }
                _ => {}
            }
        }
        // INST/DATA/INIT/INIT_DATA/BOOT/WOWLAN_* are DVM images; the rest
        // are walked over (Linux's `default:` and its ignored debug TLVs).
        _ => {}
    }
    Ok(())
}

/// Build a TLV file in memory: the header and TLVs, each padded to 4. For
/// tests, fuzzers and models (the blob itself is the caller's, never in
/// the repo). Returns the bytes written, or `None` if `out` is too small.
pub fn write_file(out: &mut [u8], ver: u32, build: u32, tlvs: &[(u32, &[u8])]) -> Option<usize> {
    let mut need = HEADER_LEN;
    for (_, d) in tlvs {
        need = need
            .checked_add(TLV_HEADER_LEN)?
            .checked_add(padded(d.len() as u32)?)?;
    }
    if out.len() < need {
        return None;
    }
    out[..need].fill(0);
    out[4..8].copy_from_slice(&IWL_TLV_UCODE_MAGIC.to_le_bytes());
    out[72..76].copy_from_slice(&ver.to_le_bytes());
    out[76..80].copy_from_slice(&build.to_le_bytes());
    let mut pos = HEADER_LEN;
    for (t, d) in tlvs {
        out[pos..pos + 4].copy_from_slice(&t.to_le_bytes());
        out[pos + 4..pos + 8].copy_from_slice(&(d.len() as u32).to_le_bytes());
        out[pos + 8..pos + 8 + d.len()].copy_from_slice(d);
        pos += TLV_HEADER_LEN + padded(d.len() as u32)?;
    }
    Some(pos)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::string::ToString;
    use std::vec;
    use std::vec::Vec;

    fn file(tlvs: &[(u32, &[u8])]) -> Vec<u8> {
        let mut out = vec![0u8; 1 << 16];
        let n = write_file(&mut out, 0x4d01_0200, 7, tlvs).unwrap();
        out.truncate(n);
        out
    }

    fn sec(offset: u32, body: &[u8]) -> Vec<u8> {
        let mut v = offset.to_le_bytes().to_vec();
        v.extend_from_slice(body);
        v
    }

    #[test]
    fn header_checks() {
        assert_eq!(
            FwFile::parse(&[0; 10], true),
            Err(TlvError::TooShort { len: 10 })
        );
        let mut f = file(&[]);
        f[0] = 1;
        assert_eq!(FwFile::parse(&f, true), Err(TlvError::NotTlv));
        let mut f = file(&[]);
        f[4] = 0;
        assert!(matches!(
            FwFile::parse(&f, true),
            Err(TlvError::BadMagic(_))
        ));
        let f = file(&[]);
        let p = FwFile::parse(&f, true).unwrap();
        assert_eq!(p.version().to_string(), "77.1.2.0");
        assert_eq!(p.build, 7);
    }

    #[test]
    fn sections_split_at_separators() {
        let s = [
            sec(0x40_0000, &[1; 5]),
            sec(0x40_8000, &[2; 8]),
            sec(CPU1_CPU2_SEPARATOR_SECTION, &[]),
            sec(0x80_0000, &[3; 4]),
            sec(PAGING_SEPARATOR_SECTION, &[]),
            sec(0xAA00_0000, &[4; 4096]),
        ];
        let tl: Vec<(u32, &[u8])> = s.iter().map(|b| (ty::SEC_RT, b.as_slice())).collect();
        let f = file(&tl);
        let p = FwFile::parse(&f, true).unwrap();
        assert_eq!(p.info.sections, [6, 0, 0, 0]);
        let img = p.image(UcodeType::Regular);
        assert_eq!(img.counts(), (2, 1, 1));
        let parts: Vec<_> = img.chunks().map(|(p, i, s)| (p, i, s.data.len())).collect();
        assert_eq!(
            parts,
            [
                (Part::Lmac, 0, 5),
                (Part::Lmac, 1, 8),
                (Part::Umac, 0, 4),
                (Part::Paging, 0, 4096)
            ]
        );
        assert_eq!(img.dram_bytes(4096), Some(4 * 4096));
        assert!(p.image(UcodeType::Init).is_empty());
    }

    #[test]
    fn per_type_lengths_are_linuxs() {
        let bad = [
            (ty::PROBE_MAX_LEN, vec![0u8; 3]),
            (ty::FLAGS, vec![0u8; 6]),
            (ty::API_CHANGES_SET, vec![0u8; 4]),
            (ty::NUM_OF_CPU, vec![0u8; 8]),
            (ty::UMAC_DEBUG_ADDRS, vec![0u8; 12]),
            (ty::LMAC_DEBUG_ADDRS, vec![0u8; 8]),
            (ty::FW_FSEQ_VERSION, vec![0u8; 51]),
            (ty::CURRENT_PC, vec![0u8; 35]),
            (ty::ENHANCE_SENS_TBL, vec![0u8; 4]),
        ];
        for (t, d) in bad {
            let f = file(&[(t, &d)]);
            assert!(
                matches!(FwFile::parse(&f, true), Err(TlvError::BadLength { .. })),
                "type {t}"
            );
        }
        let cpus = file(&[(ty::NUM_OF_CPU, &3u32.to_le_bytes())]);
        assert!(matches!(
            FwFile::parse(&cpus, true),
            Err(TlvError::BadValue { .. })
        ));
        let paging = file(&[(ty::PAGING, &4097u32.to_le_bytes())]);
        assert!(matches!(
            FwFile::parse(&paging, true),
            Err(TlvError::BadValue { .. })
        ));
        let dup = file(&[(ty::CMD_BIOS_TABLE, &[0; 4]), (ty::CMD_BIOS_TABLE, &[0; 4])]);
        assert!(matches!(
            FwFile::parse(&dup, true),
            Err(TlvError::Duplicate { .. })
        ));
    }

    #[test]
    fn summary_fields() {
        let umac = [0x34u8, 0x12, 0x80, 0xC0, 0, 0, 0, 0];
        let mut lmac = [0u8; 32];
        lmac[..4].copy_from_slice(&0x8081_0000u32.to_le_bytes());
        let versions = [1u8, 0, 3, 8, 0x17, 5, 4, 0, 9];
        let f = file(&[
            (ty::UMAC_DEBUG_ADDRS, &umac),
            (ty::LMAC_DEBUG_ADDRS, &lmac),
            (ty::NUM_OF_CPU, &2u32.to_le_bytes()),
            (ty::ENABLED_CAPABILITIES, &[1, 0, 0, 0, 0x10, 0, 0, 0]),
            (ty::API_CHANGES_SET, &[9, 0, 0, 0, 0xff, 0, 0, 0]),
            (ty::CMD_VERSIONS, &versions),
            (ty::IML, &[0xAB; 10]),
        ]);
        let p = FwFile::parse(&f, true).unwrap();
        assert_eq!(p.info.umac_error_table, Some(0x0080_1234));
        assert_eq!(p.info.lmac_error_table, Some(0x0081_0000));
        assert!(p.info.dual_cpus);
        assert!(p.info.has_capa(36));
        assert!(!p.info.has_capa(35));
        assert_eq!(p.info.api, [0; API_WORDS]);
        assert_eq!(p.notif_ver(0, 1, 0), 8);
        assert_eq!(p.cmd_ver(5, 0x17, 0), 4);
        assert_eq!(p.notif_ver(5, 0x18, 2), 2);
        assert_eq!(p.cmd_versions().len(), 8);
        assert_eq!(p.iml(), Some(&[0xAB; 10][..]));
        // Before 22000 the debug-address TLVs are ignored.
        let old = FwFile::parse(&f, false).unwrap();
        assert_eq!(old.info.umac_error_table, None);
    }

    #[test]
    fn split_counts_examples() {
        assert_eq!(split_counts(0, None, None), (0, 0, 0));
        assert_eq!(split_counts(3, None, None), (3, 0, 0));
        assert_eq!(split_counts(4, Some(2), None), (2, 1, 0));
        assert_eq!(split_counts(6, Some(2), Some(4)), (2, 1, 1));
        assert_eq!(split_counts(3, Some(0), Some(1)), (0, 0, 1));
    }

    /// A direct model of Linux's walk over the TLV area: offsets accepted,
    /// final error.
    fn model_walk(area: &[u8]) -> (Vec<(u32, usize, usize)>, Option<TlvError>) {
        let mut out = Vec::new();
        let mut len = area.len();
        let mut pos = 0usize;
        while len >= 8 {
            len -= 8;
            let ty = u32::from_le_bytes(area[pos..pos + 4].try_into().unwrap());
            let tl = u32::from_le_bytes(area[pos + 4..pos + 8].try_into().unwrap()) as usize;
            if len < tl || len < tl.div_ceil(4) * 4 {
                return (
                    out,
                    Some(TlvError::Truncated {
                        ty,
                        len: tl as u32,
                        left: len,
                    }),
                );
            }
            let aligned = tl.div_ceil(4) * 4;
            out.push((ty, pos + 8, tl));
            len -= aligned;
            pos += 8 + aligned;
        }
        (out, (len != 0).then_some(TlvError::Trailing { len }))
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 512 }, failure_persistence: None, ..ProptestConfig::default() })]

        /// The walker yields exactly the TLVs and the error Linux's loop
        /// would, for any bytes.
        #[test]
        fn walk_matches_linux(area in prop::collection::vec(any::<u8>(), 0..160)) {
            let got: Vec<_> = Tlvs::new(&area).collect();
            let (want, err) = model_walk(&area);
            let oks: Vec<_> = got.iter().filter_map(|r| r.as_ref().ok()).map(|t| (t.ty, t.offset, t.data.len())).collect();
            prop_assert_eq!(oks, want);
            let errs: Vec<_> = got.iter().filter_map(|r| r.err()).collect();
            prop_assert_eq!(errs.first().copied(), err);
            prop_assert!(errs.len() <= 1);
        }

        /// Well-formed files written by `write_file` walk back to the same
        /// TLVs.
        #[test]
        fn write_then_walk(tl in prop::collection::vec((0u32..0x2000, prop::collection::vec(any::<u8>(), 0..40)), 0..12)) {
            let refs: Vec<(u32, &[u8])> = tl.iter().map(|(t, d)| (*t, d.as_slice())).collect();
            let mut out = vec![0u8; 4096];
            let n = write_file(&mut out, 1, 2, &refs).unwrap();
            let back: Vec<_> = Tlvs::new(&out[HEADER_LEN..n]).map(|r| r.map(|t| (t.ty, t.data.to_vec()))).collect::<Result<_, _>>().unwrap();
            let want: Vec<_> = tl.iter().map(|(t, d)| (*t, d.clone())).collect();
            prop_assert_eq!(back, want);
        }

        /// Parsing arbitrary bytes after a valid header never panics.
        #[test]
        fn parse_is_total(area in prop::collection::vec(any::<u8>(), 0..200)) {
            let mut f = file(&[]);
            f.extend_from_slice(&area);
            let _ = FwFile::parse(&f, true);
        }

        /// `chunks()` yields every non-separator section once when there
        /// are at most two separators, in order, and partitions them as
        /// `split_counts` says.
        #[test]
        fn chunks_partition(n in 0usize..10, a in 0usize..10, b in 0usize..10) {
            let mut offs: Vec<u32> = (0..n as u32).map(|i| 0x1000 * (i + 1)).collect();
            let a = a.min(offs.len());
            offs.insert(a, CPU1_CPU2_SEPARATOR_SECTION);
            let b = (a + 1 + b).min(offs.len());
            offs.insert(b, PAGING_SEPARATOR_SECTION);
            let s: Vec<Vec<u8>> = offs.iter().map(|o| sec(*o, &[0; 4])).collect();
            let tl: Vec<(u32, &[u8])> = s.iter().map(|x| (ty::SEC_RT, x.as_slice())).collect();
            let f = file(&tl);
            let p = FwFile::parse(&f, true).unwrap();
            let img = p.image(UcodeType::Regular);
            let (l, u, pg) = img.counts();
            prop_assert_eq!(l + u + pg, n);
            let got: Vec<u32> = img.chunks().map(|(_, _, s)| s.offset).collect();
            let want: Vec<u32> = offs.iter().copied().filter(|o| *o < 0x1000_0000).collect();
            prop_assert_eq!(got, want);
        }
    }
}
