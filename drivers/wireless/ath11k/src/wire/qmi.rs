//! QMI message framing (`include/linux/soc/qcom/qmi.h`,
//! `drivers/soc/qcom/qmi_encdec.c`) and the WLFW messages bring-up sends
//! (`ath11k/qmi.h`, `qmi.c`).
//!
//! A QMI message is a 7-byte header (`struct qmi_header`: type, txn id,
//! message id, body length) and a body of TLVs (one type byte, a 16-bit
//! length, the value). The `*_ei` element tables Linux interprets become
//! fixed encoders here: optional values are a TLV present or absent,
//! variable arrays carry a one-byte count (`QMI_DATA_LEN` with
//! `elem_size = 1`) before their elements. Only the WLFW messages the
//! transport needs are encoded: the indication registration, the WLAN
//! configuration that tells the firmware the Copy Engine layout, the
//! mode switch, and the indications that say the firmware is up.

use super::ce::{CePipeConfig, ServiceToPipe};

/// `sizeof(struct qmi_header)`.
pub const HDR_LEN: usize = 7;
/// `QMI_REQUEST`.
pub const QMI_REQUEST: u8 = 0;
/// `QMI_RESPONSE`.
pub const QMI_RESPONSE: u8 = 2;
/// `QMI_INDICATION`.
pub const QMI_INDICATION: u8 = 4;
/// `QMI_COMMON_TLV_TYPE`'s response TLV (`qmi_response_type_v01`).
pub const RESULT_TLV: u8 = 0x02;
/// `QMI_RESULT_SUCCESS_V01`.
pub const QMI_RESULT_SUCCESS_V01: u16 = 0;
/// `QMI_SERVICE_ID_WLFW`.
pub const QMI_SERVICE_ID_WLFW: u32 = 0x45;
/// `ATH11K_QMI_WLFW_SERVICE_VERS_V01`.
pub const WLFW_SERVICE_VERS_V01: u32 = 0x01;
/// `QMI_WLANFW_CLIENT_ID` ("LENK").
pub const QMI_WLANFW_CLIENT_ID: u32 = 0x4b4e_454c;

/// The WLFW service on a chip (`qmi_add_lookup(..,
/// ATH11K_QMI_WLFW_SERVICE_VERS_V01, ab->qmi.service_ins_id)`).
#[must_use]
pub const fn wlfw_service(service_ins_id: u8) -> qrtr::Service {
    qrtr::Service {
        id: QMI_SERVICE_ID_WLFW,
        instance: WLFW_SERVICE_VERS_V01 | (service_ins_id as u32) << 8,
    }
}

/// WLFW message ids (`qmi.h`).
pub mod msg {
    /// `QMI_WLANFW_IND_REGISTER_REQ_V01` / `_RESP_V01`.
    pub const IND_REGISTER: u16 = 0x0020;
    /// `QMI_WLFW_FW_READY_IND_V01`.
    pub const FW_READY_IND: u16 = 0x0021;
    /// `QMI_WLANFW_WLAN_MODE_REQ_V01`.
    pub const WLAN_MODE: u16 = 0x0022;
    /// `QMI_WLANFW_WLAN_CFG_REQ_V01`.
    pub const WLAN_CFG: u16 = 0x0023;
    /// `QMI_WLANFW_CAP_REQ_V01`.
    pub const CAP: u16 = 0x0024;
    /// `QMI_WLANFW_BDF_DOWNLOAD_REQ_V01`.
    pub const BDF_DOWNLOAD: u16 = 0x0025;
    /// `QMI_WLANFW_HOST_CAP_REQ_V01`.
    pub const HOST_CAP: u16 = 0x0034;
    /// `QMI_WLFW_REQUEST_MEM_IND_V01`.
    pub const REQUEST_MEM_IND: u16 = 0x0035;
    /// `QMI_WLANFW_RESPOND_MEM_REQ_V01`.
    pub const RESPOND_MEM: u16 = 0x0036;
    /// `QMI_WLFW_FW_MEM_READY_IND_V01`.
    pub const FW_MEM_READY_IND: u16 = 0x0037;
    /// `QMI_WLFW_FW_INIT_DONE_IND_V01`.
    pub const FW_INIT_DONE_IND: u16 = 0x0038;
    /// `QMI_WLANFW_M3_INFO_REQ_V01`.
    pub const M3_INFO: u16 = 0x003c;
    /// `QMI_WLFW_COLD_BOOT_CAL_DONE_IND_V01`.
    pub const COLD_BOOT_CAL_DONE_IND: u16 = 0x003e;
    /// `QMI_WLANFW_WLAN_INI_REQ_V01`.
    pub const WLAN_INI: u16 = 0x002f;
    /// `QMI_WLANFW_DEVICE_INFO_REQ_V01` (hybrid-bus chips only; not sent here).
    pub const DEVICE_INFO: u16 = 0x004c;
    /// `QMI_WLANFW_PHY_CAP_REQ_V01` (ath12k).
    pub const PHY_CAP: u16 = 0x0057;
    /// `QMI_WLANFW_AUX_UC_INFO_REQ_V01` (ath12k QCC2072; not sent here).
    pub const AUX_UC_INFO: u16 = 0x005a;
}

/// `enum ath11k_qmi_wlan_mode` / `wlfw_driver_mode`: `ATH11K_FIRMWARE_MODE_NORMAL` etc.
pub mod mode {
    /// `ATH11K_FIRMWARE_MODE_NORMAL`.
    pub const NORMAL: u32 = 0;
    /// `ATH11K_FIRMWARE_MODE_FTM`.
    pub const FTM: u32 = 1;
    /// `ATH11K_FIRMWARE_MODE_COLD_BOOT`.
    pub const COLD_BOOT: u32 = 7;
    /// `QMI_WLFW_OFF_V01`: firmware off.
    pub const OFF: u32 = 4;
}

/// Why a QMI message did not parse or fit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QmiError {
    /// Shorter than the header.
    NoHeader(usize),
    /// The header's length disagrees with the bytes present.
    Length {
        /// What the header says.
        claimed: usize,
        /// What is there.
        have: usize,
    },
    /// A TLV runs past the end.
    TlvOverrun {
        /// Its type.
        ty: u8,
    },
    /// A required TLV is missing or has the wrong size.
    Missing(u8),
    /// The output buffer is too small.
    NoRoom {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
    /// More elements than the message allows.
    TooMany {
        /// TLV type.
        ty: u8,
        /// Count.
        count: usize,
    },
}

impl core::fmt::Display for QmiError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::NoHeader(n) => write!(f, "qmi message of {n} bytes has no header"),
            Self::Length { claimed, have } => write!(f, "qmi length {claimed} but {have} bytes"),
            Self::TlvOverrun { ty } => write!(f, "qmi tlv {ty:#x} overruns"),
            Self::Missing(t) => write!(f, "qmi tlv {t:#x} missing or malformed"),
            Self::NoRoom { need, have } => {
                write!(f, "qmi message needs {need} bytes, buffer has {have}")
            }
            Self::TooMany { ty, count } => {
                write!(f, "qmi tlv {ty:#x}: {count} elements is too many")
            }
        }
    }
}

/// `struct qmi_header`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// `QMI_REQUEST` / `QMI_RESPONSE` / `QMI_INDICATION`.
    pub ty: u8,
    /// Transaction id (zero for indications).
    pub txn: u16,
    /// Message id.
    pub msg: u16,
    /// Body length.
    pub len: u16,
}

impl Header {
    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; HDR_LEN] {
        let t = self.txn.to_le_bytes();
        let m = self.msg.to_le_bytes();
        let l = self.len.to_le_bytes();
        [self.ty, t[0], t[1], m[0], m[1], l[0], l[1]]
    }
}

/// A parsed message: header and body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// The header.
    pub hdr: Header,
    /// The TLVs.
    pub body: &'a [u8],
}

impl<'a> Message<'a> {
    /// Parse a whole message (`qmi_decode_message()`'s framing).
    pub fn parse(b: &'a [u8]) -> Result<Self, QmiError> {
        if b.len() < HDR_LEN {
            return Err(QmiError::NoHeader(b.len()));
        }
        let hdr = Header {
            ty: b[0],
            txn: u16::from_le_bytes([b[1], b[2]]),
            msg: u16::from_le_bytes([b[3], b[4]]),
            len: u16::from_le_bytes([b[5], b[6]]),
        };
        let have = b.len() - HDR_LEN;
        if hdr.len as usize > have {
            return Err(QmiError::Length {
                claimed: hdr.len as usize,
                have,
            });
        }
        Ok(Self {
            hdr,
            body: &b[HDR_LEN..HDR_LEN + hdr.len as usize],
        })
    }

    /// The value of TLV `ty`, if present (`Err` if the body is malformed
    /// before it).
    pub fn tlv(&self, ty: u8) -> Result<Option<&'a [u8]>, QmiError> {
        let mut rest = self.body;
        while !rest.is_empty() {
            if rest.len() < 3 {
                return Err(QmiError::TlvOverrun { ty: rest[0] });
            }
            let (t, len) = (rest[0], u16::from_le_bytes([rest[1], rest[2]]) as usize);
            if rest.len() - 3 < len {
                return Err(QmiError::TlvOverrun { ty: t });
            }
            if t == ty {
                return Ok(Some(&rest[3..3 + len]));
            }
            rest = &rest[3 + len..];
        }
        Ok(None)
    }

    /// `qmi_response_type_v01` (TLV 0x02): `Ok(())` for success, the
    /// `(result, error)` pair otherwise.
    pub fn result(&self) -> Result<Result<(), (u16, u16)>, QmiError> {
        match self.tlv(RESULT_TLV)? {
            Some(v) if v.len() == 4 => {
                let r = u16::from_le_bytes([v[0], v[1]]);
                let e = u16::from_le_bytes([v[2], v[3]]);
                Ok(if r == QMI_RESULT_SUCCESS_V01 {
                    Ok(())
                } else {
                    Err((r, e))
                })
            }
            _ => Err(QmiError::Missing(RESULT_TLV)),
        }
    }
}

/// Lays out one message: header first, TLVs appended, the length patched
/// by [`finish`](Self::finish).
#[derive(Debug)]
pub struct Writer<'a> {
    out: &'a mut [u8],
    at: usize,
    err: Option<QmiError>,
}

impl<'a> Writer<'a> {
    /// Start a message of type `ty`, transaction `txn`, id `msg` in `out`.
    pub fn new(out: &'a mut [u8], ty: u8, txn: u16, msg: u16) -> Self {
        let mut w = Self {
            out,
            at: 0,
            err: None,
        };
        w.put(
            &Header {
                ty,
                txn,
                msg,
                len: 0,
            }
            .encode(),
        );
        w
    }

    fn put(&mut self, b: &[u8]) {
        if self.err.is_some() {
            return;
        }
        let end = self.at + b.len();
        if end > self.out.len() {
            self.err = Some(QmiError::NoRoom {
                need: end,
                have: self.out.len(),
            });
            return;
        }
        self.out[self.at..end].copy_from_slice(b);
        self.at = end;
    }

    /// Append a TLV whose value is the concatenation of `parts`.
    pub fn tlv(&mut self, ty: u8, parts: &[&[u8]]) -> &mut Self {
        let len: usize = parts.iter().map(|p| p.len()).sum();
        self.put(&[ty]);
        self.put(&(len as u16).to_le_bytes());
        for p in parts {
            self.put(p);
        }
        self
    }

    /// A one-byte TLV.
    pub fn u8(&mut self, ty: u8, v: u8) -> &mut Self {
        self.tlv(ty, &[&[v]])
    }

    /// A four-byte TLV.
    pub fn u32(&mut self, ty: u8, v: u32) -> &mut Self {
        self.tlv(ty, &[&v.to_le_bytes()])
    }

    /// Patch the body length; the message's total length.
    pub fn finish(&mut self) -> Result<usize, QmiError> {
        if let Some(e) = self.err {
            return Err(e);
        }
        let body = (self.at - HDR_LEN) as u16;
        self.out[5..7].copy_from_slice(&body.to_le_bytes());
        Ok(self.at)
    }
}

/// `qmi_wlanfw_ind_register_req_msg_v01` as `ath11k_qmi_fw_ind_register_send()`
/// fills it: client id, firmware ready, cold-boot calibration done and
/// init done; plus the memory request and memory ready indications when
/// the host hands the firmware its memory.
pub fn ind_register(out: &mut [u8], txn: u16, mem_indications: bool) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::IND_REGISTER);
    w.u8(0x10, 1); // fw_ready_enable
    w.u32(0x15, QMI_WLANFW_CLIENT_ID); // client_id
    if mem_indications {
        w.u8(0x16, 1); // request_mem_enable
        w.u8(0x17, 1); // fw_mem_ready_enable
    }
    w.u8(0x18, 1); // fw_init_done_enable
    w.u8(0x1b, 1); // cal_done_enable
    w.finish()
}

/// `wlfw_ind_register_req_msg_v01` as `cnss_wlfw_ind_register_send_sync()`
/// fills it, for the indications this driver handles: `FW_READY` is not
/// asked for ("fw_ready indication is replaced by fw_init_done"). The
/// QDSS, get-info, TWT and async-data indications are left unasked.
pub fn ind_register_cnss(out: &mut [u8], txn: u16) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::IND_REGISTER);
    w.u32(0x15, QMI_WLANFW_CLIENT_ID); // client_id
    w.u8(0x16, 1); // request_mem_enable
    w.u8(0x17, 1); // fw_mem_ready_enable
    w.u8(0x18, 1); // fw_init_done_enable
    w.u8(0x1b, 1); // cal_done_enable
    w.finish()
}

/// `qmi_wlanfw_wlan_mode_req_msg_v01` (`ath11k_qmi_wlanfw_mode_send()`):
/// mode TLV 0x01, `hw_debug` TLV 0x10 (zero).
pub fn wlan_mode(out: &mut [u8], txn: u16, mode: u32) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::WLAN_MODE);
    w.u32(0x01, mode);
    w.u8(0x10, 0);
    w.finish()
}

/// `QMI_WLANFW_MAX_NUM_CE_V01`.
pub const MAX_NUM_CE: usize = 12;
/// `QMI_WLANFW_MAX_NUM_SVC_V01`.
pub const MAX_NUM_SVC: usize = 24;
/// `QMI_WLANFW_MAX_NUM_SHADOW_REG_V2_V01`.
pub const MAX_NUM_SHADOW_REG_V2: usize = 36;
/// `QMI_WLANFW_MAX_STR_LEN_V01`.
pub const MAX_STR_LEN: usize = 16;
/// `QMI_WLANFW_MAX_NUM_SHADOW_REG_V3_V01` (ath12k).
pub const MAX_NUM_SHADOW_REG_V3: usize = 60;

/// Which shadow-register TLV `WLAN_CFG` carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShadowTlv {
    /// ath11k `shadow_reg_v2` (TLV 0x14, at most 36).
    V2,
    /// ath12k `shadow_reg_v3` (TLV 0x17, at most 60).
    V3,
}

impl ShadowTlv {
    /// `(TLV type, most entries)`.
    #[must_use]
    pub const fn tlv(self) -> (u8, usize) {
        match self {
            Self::V2 => (0x14, MAX_NUM_SHADOW_REG_V2),
            Self::V3 => (0x17, MAX_NUM_SHADOW_REG_V3),
        }
    }
}

/// `qmi_wlanfw_wlan_cfg_req_msg_v01` (`ath11k_qmi_wlanfw_wlan_cfg_send()`):
/// host version (0x10), the target CE pipes (0x11), the service-to-pipe
/// map (0x12; the zero terminator row is not sent), and the shadow
/// register addresses (`shadow_reg_v2`, 0x14; ath12k's `shadow_reg_v3`,
/// 0x17) when the chip uses them.
pub fn wlan_cfg(
    out: &mut [u8],
    txn: u16,
    host_version: &str,
    pipes: &[CePipeConfig],
    services: &[ServiceToPipe],
    shadow: &[u32],
    shadow_tlv: ShadowTlv,
) -> Result<usize, QmiError> {
    if pipes.len() > MAX_NUM_CE {
        return Err(QmiError::TooMany {
            ty: 0x11,
            count: pipes.len(),
        });
    }
    if services.len() > MAX_NUM_SVC {
        return Err(QmiError::TooMany {
            ty: 0x12,
            count: services.len(),
        });
    }
    let (shadow_ty, shadow_max) = shadow_tlv.tlv();
    if shadow.len() > shadow_max {
        return Err(QmiError::TooMany {
            ty: shadow_ty,
            count: shadow.len(),
        });
    }
    let v = host_version.as_bytes();
    let v = &v[..v.len().min(MAX_STR_LEN)];
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::WLAN_CFG);
    w.tlv(0x10, &[v]);
    // Arrays: a one-byte count, then the elements, as one TLV value.
    let tlv_array =
        |w: &mut Writer<'_>, ty: u8, count: usize, elem: usize, f: &dyn Fn(usize, &mut [u8])| {
            let len = 1 + count * elem;
            w.put(&[ty]);
            w.put(&(len as u16).to_le_bytes());
            w.put(&[count as u8]);
            let mut e = [0u8; CePipeConfig::QMI_SIZE];
            for i in 0..count {
                f(i, &mut e[..elem]);
                w.put(&e[..elem]);
            }
        };
    tlv_array(
        &mut w,
        0x11,
        pipes.len(),
        CePipeConfig::QMI_SIZE,
        &|i, e| {
            e.copy_from_slice(&pipes[i].encode_qmi());
        },
    );
    tlv_array(
        &mut w,
        0x12,
        services.len(),
        ServiceToPipe::QMI_SIZE,
        &|i, e| {
            e.copy_from_slice(&services[i].encode_qmi());
        },
    );
    if !shadow.is_empty() {
        tlv_array(&mut w, shadow_ty, shadow.len(), 4, &|i, e| {
            e.copy_from_slice(&shadow[i].to_le_bytes());
        });
    }
    w.finish()
}

// ---------------------------------------------------------------------
// Value readers.
// ---------------------------------------------------------------------

fn le16(v: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(v.get(at..at + 2)?.try_into().ok()?))
}

fn le32(v: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(v.get(at..at + 4)?.try_into().ok()?))
}

fn le64(v: &[u8], at: usize) -> Option<u64> {
    Some(u64::from_le_bytes(v.get(at..at + 8)?.try_into().ok()?))
}

impl Message<'_> {
    /// A one-byte TLV (`QMI_UNSIGNED_1_BYTE` behind its `_valid` flag).
    pub fn u8(&self, ty: u8) -> Result<Option<u8>, QmiError> {
        self.fixed(ty, 1, |v| v[0])
    }
    /// A two-byte TLV.
    pub fn u16(&self, ty: u8) -> Result<Option<u16>, QmiError> {
        self.fixed(ty, 2, |v| u16::from_le_bytes([v[0], v[1]]))
    }
    /// A four-byte TLV.
    pub fn u32(&self, ty: u8) -> Result<Option<u32>, QmiError> {
        self.fixed(ty, 4, |v| u32::from_le_bytes([v[0], v[1], v[2], v[3]]))
    }
    /// An eight-byte TLV.
    pub fn u64(&self, ty: u8) -> Result<Option<u64>, QmiError> {
        self.fixed(ty, 8, |v| {
            u64::from_le_bytes([v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]])
        })
    }
    fn fixed<T>(&self, ty: u8, n: usize, f: impl Fn(&[u8]) -> T) -> Result<Option<T>, QmiError> {
        match self.tlv(ty)? {
            None => Ok(None),
            Some(v) if v.len() == n => Ok(Some(f(v))),
            Some(_) => Err(QmiError::Missing(ty)),
        }
    }
}

/// A NUL-free string of at most `N` bytes (`QMI_STRING` with
/// `elem_len = N + 1`), as the decoder copies it (`strscpy`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct QmiStr<const N: usize> {
    bytes: [u8; N],
    len: usize,
}

impl<const N: usize> QmiStr<N> {
    /// The empty string.
    pub const EMPTY: Self = Self {
        bytes: [0; N],
        len: 0,
    };

    /// `b` cut at its first NUL and at `N` bytes.
    #[must_use]
    pub fn new(b: &[u8]) -> Self {
        let b = &b[..b.iter().position(|&c| c == 0).unwrap_or(b.len())];
        let len = b.len().min(N);
        let mut s = Self::EMPTY;
        s.bytes[..len].copy_from_slice(&b[..len]);
        s.len = len;
        s
    }
    /// The bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
    /// The text, if UTF-8.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.as_bytes()).unwrap_or("")
    }
}

impl<const N: usize> Default for QmiStr<N> {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl<const N: usize> core::fmt::Debug for QmiStr<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

/// A request with no TLVs (`QMI_WLANFW_CAP_REQ_V01`, `PHY_CAP`).
pub fn empty_request(out: &mut [u8], txn: u16, msg: u16) -> Result<usize, QmiError> {
    Writer::new(out, QMI_REQUEST, txn, msg).finish()
}

// ---------------------------------------------------------------------
// HOST_CAP.
// ---------------------------------------------------------------------

/// `HOST_CSTATE_BIT`: a non-Qualcomm platform (`nm_modem`).
pub const HOST_CSTATE_BIT: u8 = 0x04;
/// `SLEEP_CLOCK_SELECT_INTERNAL_BIT`.
pub const SLEEP_CLOCK_SELECT_INTERNAL_BIT: u8 = 0x02;
/// `PLATFORM_CAP_PCIE_GLOBAL_RESET`.
pub const PLATFORM_CAP_PCIE_GLOBAL_RESET: u8 = 0x08;
/// `PLATFORM_CAP_PCIE_PME_D3COLD` (ath11k).
pub const PLATFORM_CAP_PCIE_PME_D3COLD: u8 = 0x10;
/// `QMI_WLFW_MAX_NUM_MLO_CHIPS_V01`.
pub const MAX_NUM_MLO_CHIPS: usize = 3;
/// `QMI_WLFW_MAX_NUM_MLO_LINKS_PER_CHIP_V01`.
pub const MAX_NUM_MLO_LINKS_PER_CHIP: usize = 2;

/// `struct wlfw_host_mlo_chip_info_s_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MloChip {
    /// `chip_id` (the device id within the group).
    pub chip_id: u8,
    /// `num_local_links`.
    pub num_local_links: u8,
    /// `hw_link_id`.
    pub hw_link_id: [u8; MAX_NUM_MLO_LINKS_PER_CHIP],
    /// `valid_mlo_link_id`.
    pub valid_mlo_link_id: [u8; MAX_NUM_MLO_LINKS_PER_CHIP],
}

/// The MLO advertisement of ath12k's `HOST_CAP` (`ath12k_host_cap_parse_mlo()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mlo {
    /// `mlo_chip_id` (TLV 0x22).
    pub chip_id: u16,
    /// `mlo_group_id` (0x23).
    pub group_id: u8,
    /// `max_mlo_peer` (0x24).
    pub max_peer: u16,
    /// `mlo_num_chips` (0x25).
    pub num_chips: u8,
    /// `mlo_chip_info` (0x26, a static array of three).
    pub chips: [MloChip; MAX_NUM_MLO_CHIPS],
}

/// `qmi_wlanfw_host_cap_req_msg_v01`: every optional field Linux sets,
/// `None` where it leaves `_valid` clear.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HostCap {
    /// `num_clients` (0x10).
    pub num_clients: Option<u32>,
    /// `nm_modem` (0x13): platform bits.
    pub nm_modem: Option<u8>,
    /// `bdf_support` (0x14).
    pub bdf_support: Option<u8>,
    /// `m3_support` (0x16).
    pub m3_support: Option<u8>,
    /// `m3_cache_support` (0x17).
    pub m3_cache_support: Option<u8>,
    /// `cal_done` (0x1A).
    pub cal_done: Option<u8>,
    /// `mem_cfg_mode` (0x1C).
    pub mem_cfg_mode: Option<u8>,
    /// `mlo_capable` .. `mlo_chip_info` (0x21..0x26, ath12k).
    pub mlo: Option<Mlo>,
    /// `feature_list` (0x27, ath12k).
    pub feature_list: Option<u64>,
    /// `dynamic_mem_support` (0x33, ath12k).
    pub dynamic_mem_support: Option<u8>,
}

/// `QMI_WLFW_MAX_PLATFORM_NAME_LEN_V01`.
pub const MAX_PLATFORM_NAME_LEN: usize = 64;

/// `QMI_HOST_BUILD_TYPE_PRIMARY_V01`: a debug build of the host.
pub const HOST_BUILD_TYPE_PRIMARY: u32 = 1;
/// `QMI_HOST_BUILD_TYPE_SECONDARY_V01`: a release build.
pub const HOST_BUILD_TYPE_SECONDARY: u32 = 2;

/// What `cnss2` adds to `HOST_CAP` about the platform
/// (`cnss_wlfw_host_cap_send_sync()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Platform<'a> {
    /// `wake_msi` (0x11): the WAKE vector's message data.
    pub wake_msi: Option<u32>,
    /// `platform_name` (0x1E): the device tree's root `compatible`.
    pub name: Option<&'a str>,
    /// `host_build_type` (0x20).
    pub build_type: Option<u32>,
}

impl<'a> Platform<'a> {
    fn put(&self, w: &mut Writer<'_>) {
        if let Some(v) = self.wake_msi {
            w.u32(0x11, v);
        }
        if let Some(s) = self.name {
            let s = s.as_bytes();
            w.tlv(0x1e, &[&s[..s.len().min(MAX_PLATFORM_NAME_LEN)]]);
        }
        if let Some(v) = self.build_type {
            w.u32(0x20, v);
        }
    }

    /// Decode from a `HOST_CAP` request (the firmware's side).
    pub fn decode(m: &Message<'a>) -> Result<Self, QmiError> {
        let name = match m.tlv(0x1e)? {
            None => None,
            Some(b) => Some(core::str::from_utf8(b).map_err(|_| QmiError::Missing(0x1e))?),
        };
        Ok(Self {
            wake_msi: m.u32(0x11)?,
            name,
            build_type: m.u32(0x20)?,
        })
    }
}

impl HostCap {
    /// Encode as `QMI_WLANFW_HOST_CAP_REQ_V01`.
    pub fn encode(&self, out: &mut [u8], txn: u16) -> Result<usize, QmiError> {
        self.encode_with(out, txn, &Platform::default())
    }

    /// The same with `cnss2`'s platform fields.
    pub fn encode_with(
        &self,
        out: &mut [u8],
        txn: u16,
        platform: &Platform<'_>,
    ) -> Result<usize, QmiError> {
        let mut w = Writer::new(out, QMI_REQUEST, txn, msg::HOST_CAP);
        if let Some(v) = self.num_clients {
            w.u32(0x10, v);
        }
        for (ty, v) in [
            (0x13, self.nm_modem),
            (0x14, self.bdf_support),
            (0x16, self.m3_support),
            (0x17, self.m3_cache_support),
            (0x1a, self.cal_done),
            (0x1c, self.mem_cfg_mode),
        ] {
            if let Some(v) = v {
                w.u8(ty, v);
            }
        }
        if let Some(m) = &self.mlo {
            w.u8(0x21, 1);
            w.tlv(0x22, &[&m.chip_id.to_le_bytes()]);
            w.u8(0x23, m.group_id);
            w.tlv(0x24, &[&m.max_peer.to_le_bytes()]);
            w.u8(0x25, m.num_chips);
            let mut info = [0u8; 6 * MAX_NUM_MLO_CHIPS];
            for (c, e) in m.chips.iter().zip(info.as_chunks_mut::<6>().0) {
                e[0] = c.chip_id;
                e[1] = c.num_local_links;
                e[2..4].copy_from_slice(&c.hw_link_id);
                e[4..6].copy_from_slice(&c.valid_mlo_link_id);
            }
            w.tlv(0x26, &[&info]);
        }
        if let Some(v) = self.feature_list {
            w.tlv(0x27, &[&v.to_le_bytes()]);
        }
        if let Some(v) = self.dynamic_mem_support {
            w.u8(0x33, v);
        }
        platform.put(&mut w);
        w.finish()
    }

    /// Decode a `HOST_CAP` request (the firmware's side).
    pub fn decode(m: &Message<'_>) -> Result<Self, QmiError> {
        let mlo = match m.u8(0x21)? {
            Some(1) => {
                let info = m.tlv(0x26)?.ok_or(QmiError::Missing(0x26))?;
                if info.len() != 6 * MAX_NUM_MLO_CHIPS {
                    return Err(QmiError::Missing(0x26));
                }
                let mut chips = [MloChip::default(); MAX_NUM_MLO_CHIPS];
                for (c, e) in chips.iter_mut().zip(info.as_chunks::<6>().0) {
                    *c = MloChip {
                        chip_id: e[0],
                        num_local_links: e[1],
                        hw_link_id: [e[2], e[3]],
                        valid_mlo_link_id: [e[4], e[5]],
                    };
                }
                Some(Mlo {
                    chip_id: m.u16(0x22)?.ok_or(QmiError::Missing(0x22))?,
                    group_id: m.u8(0x23)?.ok_or(QmiError::Missing(0x23))?,
                    max_peer: m.u16(0x24)?.ok_or(QmiError::Missing(0x24))?,
                    num_chips: m.u8(0x25)?.ok_or(QmiError::Missing(0x25))?,
                    chips,
                })
            }
            _ => None,
        };
        Ok(Self {
            num_clients: m.u32(0x10)?,
            nm_modem: m.u8(0x13)?,
            bdf_support: m.u8(0x14)?,
            m3_support: m.u8(0x16)?,
            m3_cache_support: m.u8(0x17)?,
            cal_done: m.u8(0x1a)?,
            mem_cfg_mode: m.u8(0x1c)?,
            mlo,
            feature_list: m.u64(0x27)?,
            dynamic_mem_support: m.u8(0x33)?,
        })
    }
}

// ---------------------------------------------------------------------
// PHY_CAP (ath12k).
// ---------------------------------------------------------------------

/// `qmi_wlanfw_phy_cap_resp_msg_v01` past the result.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyCap {
    /// `num_phy` (0x10).
    pub num_phy: Option<u8>,
    /// `board_id` (0x11).
    pub board_id: Option<u32>,
    /// `single_chip_mlo_support` (0x13).
    pub single_chip_mlo_support: Option<u8>,
    /// `dynamic_ddr_support` (0x17).
    pub dynamic_ddr_support: Option<u8>,
}

impl PhyCap {
    /// Decode a response.
    pub fn decode(m: &Message<'_>) -> Result<Self, QmiError> {
        Ok(Self {
            num_phy: m.u8(0x10)?,
            board_id: m.u32(0x11)?,
            single_chip_mlo_support: m.u8(0x13)?,
            dynamic_ddr_support: m.u8(0x17)?,
        })
    }
    /// Encode the response (the firmware's side).
    pub fn encode(&self, out: &mut [u8], txn: u16) -> Result<usize, QmiError> {
        let mut w = Writer::new(out, QMI_RESPONSE, txn, msg::PHY_CAP);
        w.tlv(RESULT_TLV, &[&[0, 0, 0, 0]]);
        if let Some(v) = self.num_phy {
            w.u8(0x10, v);
        }
        if let Some(v) = self.board_id {
            w.u32(0x11, v);
        }
        if let Some(v) = self.single_chip_mlo_support {
            w.u8(0x13, v);
        }
        if let Some(v) = self.dynamic_ddr_support {
            w.u8(0x17, v);
        }
        w.finish()
    }
}

// ---------------------------------------------------------------------
// Firmware memory: REQUEST_MEM_IND, RESPOND_MEM.
// ---------------------------------------------------------------------

/// `ATH11K_QMI_WLANFW_MAX_NUM_MEM_SEG_V01` (and ath12k's).
pub const MAX_NUM_MEM_SEG: usize = 52;
/// `QMI_WLANFW_MAX_NUM_MEM_CFG_V01`.
pub const MAX_NUM_MEM_CFG: usize = 2;

/// Target memory region types (`*_REGION_TYPE`, `qmi_wlanfw_mem_type_enum_v01`).
pub mod mem_type {
    /// `HOST_DDR_REGION_TYPE`.
    pub const HOST_DDR: u32 = 0x1;
    /// `BDF_MEM_REGION_TYPE`.
    pub const BDF: u32 = 0x2;
    /// `M3_DUMP_REGION_TYPE`.
    pub const M3_DUMP: u32 = 0x3;
    /// `CALDB_MEM_REGION_TYPE`.
    pub const CALDB: u32 = 0x4;
    /// `MLO_GLOBAL_MEM_REGION_TYPE` (ath12k).
    pub const MLO_GLOBAL: u32 = 0x8;
    /// `PAGEABLE_MEM_REGION_TYPE`.
    pub const PAGEABLE: u32 = 0x9;
    /// `LPASS_SHARED_V01_REGION_TYPE` (ath12k).
    pub const LPASS_SHARED: u32 = 0xb;
}

/// One `qmi_wlanfw_mem_seg_s_v01` (the `mem_cfg` hints are not used by
/// Linux and are skipped).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemSeg {
    /// `size`.
    pub size: u32,
    /// `type` ([`mem_type`]).
    pub ty: u32,
}

/// `qmi_wlanfw_request_mem_ind_msg_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemRequest {
    segs: [MemSeg; MAX_NUM_MEM_SEG],
    n: usize,
}

impl Default for MemRequest {
    fn default() -> Self {
        Self {
            segs: [MemSeg::default(); MAX_NUM_MEM_SEG],
            n: 0,
        }
    }
}

/// `sizeof` the wire form of one `qmi_wlanfw_mem_cfg_s_v01`.
const MEM_CFG_LEN: usize = 8 + 4 + 1;

impl MemRequest {
    /// A request for `segs` (at most [`MAX_NUM_MEM_SEG`]).
    pub fn new(segs: &[MemSeg]) -> Result<Self, QmiError> {
        if segs.len() > MAX_NUM_MEM_SEG {
            return Err(QmiError::TooMany {
                ty: 0x01,
                count: segs.len(),
            });
        }
        let mut r = Self::default();
        r.segs[..segs.len()].copy_from_slice(segs);
        r.n = segs.len();
        Ok(r)
    }

    /// The segments the firmware asks for.
    #[must_use]
    pub fn segs(&self) -> &[MemSeg] {
        &self.segs[..self.n]
    }

    /// Decode the indication (`qmi_wlanfw_request_mem_ind_msg_v01_ei`):
    /// TLV 0x01, a count byte, then per segment `size`, `type`, a count
    /// byte and that many `mem_cfg` records.
    pub fn decode(m: &Message<'_>) -> Result<Self, QmiError> {
        let v = m.tlv(0x01)?.ok_or(QmiError::Missing(0x01))?;
        let (&count, mut rest) = v.split_first().ok_or(QmiError::Missing(0x01))?;
        let count = count as usize;
        if count > MAX_NUM_MEM_SEG {
            return Err(QmiError::TooMany { ty: 0x01, count });
        }
        let mut r = Self::default();
        for s in r.segs.iter_mut().take(count) {
            let size = le32(rest, 0).ok_or(QmiError::Missing(0x01))?;
            let ty = le32(rest, 4).ok_or(QmiError::Missing(0x01))?;
            let cfgs = *rest.get(8).ok_or(QmiError::Missing(0x01))? as usize;
            if cfgs > MAX_NUM_MEM_CFG {
                return Err(QmiError::TooMany {
                    ty: 0x01,
                    count: cfgs,
                });
            }
            let len = 9 + cfgs * MEM_CFG_LEN;
            rest = rest.get(len..).ok_or(QmiError::Missing(0x01))?;
            *s = MemSeg { size, ty };
        }
        r.n = count;
        Ok(r)
    }

    /// Encode the indication (the firmware's side; no `mem_cfg` hints).
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, QmiError> {
        let mut w = Writer::new(out, QMI_INDICATION, 0, msg::REQUEST_MEM_IND);
        let len = 1 + self.n * 9;
        w.put(&[0x01]);
        w.put(&(len as u16).to_le_bytes());
        w.put(&[self.n as u8]);
        for s in self.segs() {
            w.put(&s.size.to_le_bytes());
            w.put(&s.ty.to_le_bytes());
            w.put(&[0]);
        }
        w.finish()
    }
}

/// One `qmi_wlanfw_mem_seg_resp_s_v01`: where the host put a segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemGrant {
    /// `addr` (bus address; zero for a region the host does not provide).
    pub addr: u64,
    /// `size`.
    pub size: u32,
    /// `type`.
    pub ty: u32,
}

/// `sizeof` the wire form of one `qmi_wlanfw_mem_seg_resp_s_v01`.
const MEM_GRANT_LEN: usize = 8 + 4 + 4 + 1;

/// `qmi_wlanfw_respond_mem_req_msg_v01` (`ath11k_qmi_respond_fw_mem_request()`):
/// TLV 0x01, a count byte, then `addr`, `size`, `type`, `restore` (zero)
/// per segment. An empty list is the "delayed" answer.
pub fn respond_mem(out: &mut [u8], txn: u16, segs: &[MemGrant]) -> Result<usize, QmiError> {
    if segs.len() > MAX_NUM_MEM_SEG {
        return Err(QmiError::TooMany {
            ty: 0x01,
            count: segs.len(),
        });
    }
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::RESPOND_MEM);
    w.put(&[0x01]);
    w.put(&((1 + segs.len() * MEM_GRANT_LEN) as u16).to_le_bytes());
    w.put(&[segs.len() as u8]);
    for s in segs {
        w.put(&s.addr.to_le_bytes());
        w.put(&s.size.to_le_bytes());
        w.put(&s.ty.to_le_bytes());
        w.put(&[0]);
    }
    w.finish()
}

/// Decode a `RESPOND_MEM` request into `out` (the firmware's side);
/// returns the segment count.
pub fn decode_respond_mem(m: &Message<'_>, out: &mut [MemGrant]) -> Result<usize, QmiError> {
    let v = m.tlv(0x01)?.ok_or(QmiError::Missing(0x01))?;
    let (&count, rest) = v.split_first().ok_or(QmiError::Missing(0x01))?;
    let count = count as usize;
    if count > out.len() || count > MAX_NUM_MEM_SEG {
        return Err(QmiError::TooMany { ty: 0x01, count });
    }
    if rest.len() != count * MEM_GRANT_LEN {
        return Err(QmiError::Missing(0x01));
    }
    for (g, e) in out.iter_mut().zip(rest.as_chunks::<MEM_GRANT_LEN>().0) {
        *g = MemGrant {
            addr: le64(e, 0).ok_or(QmiError::Missing(0x01))?,
            size: le32(e, 8).ok_or(QmiError::Missing(0x01))?,
            ty: le32(e, 12).ok_or(QmiError::Missing(0x01))?,
        };
    }
    Ok(count)
}

// ---------------------------------------------------------------------
// CAP.
// ---------------------------------------------------------------------

/// `ATH11K_QMI_WLANFW_MAX_TIMESTAMP_LEN_V01`.
pub const MAX_TIMESTAMP_LEN: usize = 32;
/// `ATH11K_QMI_WLANFW_MAX_BUILD_ID_LEN_V01`.
pub const MAX_BUILD_ID_LEN: usize = 128;
/// `board_id` when the firmware sends none (`0xFF`; ath12k's
/// `ATH12K_BOARD_ID_DEFAULT`).
pub const BOARD_ID_DEFAULT: u32 = 0xff;

/// `struct target_info`: what `QMI_WLANFW_CAP_RESP_V01` says
/// (`ath11k_qmi_request_target_cap()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TargetCap {
    /// `chip_info.chip_id` (0x10).
    pub chip_id: u32,
    /// `chip_info.chip_family`.
    pub chip_family: u32,
    /// `board_info.board_id` (0x11), or [`BOARD_ID_DEFAULT`].
    pub board_id: u32,
    /// `soc_info.soc_id` (0x12).
    pub soc_id: u32,
    /// `fw_version_info.fw_version` (0x13).
    pub fw_version: u32,
    /// `fw_version_info.fw_build_timestamp`.
    pub fw_build_timestamp: QmiStr<MAX_TIMESTAMP_LEN>,
    /// `fw_build_id` (0x14).
    pub fw_build_id: QmiStr<MAX_BUILD_ID_LEN>,
    /// `eeprom_read_timeout` (0x19): nonzero when calibration data comes
    /// from the chip's EEPROM.
    pub eeprom_caldata: u32,
}

impl Default for TargetCap {
    fn default() -> Self {
        Self {
            chip_id: 0,
            chip_family: 0,
            board_id: BOARD_ID_DEFAULT,
            soc_id: 0,
            fw_version: 0,
            fw_build_timestamp: QmiStr::EMPTY,
            fw_build_id: QmiStr::EMPTY,
            eeprom_caldata: 0,
        }
    }
}

impl TargetCap {
    /// Decode a response (the fields Linux reads; the rest skipped).
    pub fn decode(m: &Message<'_>) -> Result<Self, QmiError> {
        let mut t = Self::default();
        if let Some(v) = m.tlv(0x10)? {
            t.chip_id = le32(v, 0).ok_or(QmiError::Missing(0x10))?;
            t.chip_family = le32(v, 4).ok_or(QmiError::Missing(0x10))?;
        }
        if let Some(v) = m.u32(0x11)? {
            t.board_id = v;
        }
        if let Some(v) = m.u32(0x12)? {
            t.soc_id = v;
        }
        if let Some(v) = m.tlv(0x13)? {
            t.fw_version = le32(v, 0).ok_or(QmiError::Missing(0x13))?;
            // A nested string: a length byte, then the bytes.
            let n = *v.get(4).ok_or(QmiError::Missing(0x13))? as usize;
            let s = v.get(5..5 + n).ok_or(QmiError::Missing(0x13))?;
            t.fw_build_timestamp = QmiStr::new(s);
        }
        if let Some(v) = m.tlv(0x14)? {
            t.fw_build_id = QmiStr::new(v);
        }
        if let Some(v) = m.u32(0x19)? {
            t.eeprom_caldata = v;
        }
        Ok(t)
    }

    /// Encode the response (the firmware's side).
    pub fn encode(&self, out: &mut [u8], txn: u16) -> Result<usize, QmiError> {
        let mut w = Writer::new(out, QMI_RESPONSE, txn, msg::CAP);
        w.tlv(RESULT_TLV, &[&[0, 0, 0, 0]]);
        w.tlv(
            0x10,
            &[&self.chip_id.to_le_bytes(), &self.chip_family.to_le_bytes()],
        );
        if self.board_id != BOARD_ID_DEFAULT {
            w.u32(0x11, self.board_id);
        }
        w.u32(0x12, self.soc_id);
        let ts = self.fw_build_timestamp.as_bytes();
        w.tlv(
            0x13,
            &[&self.fw_version.to_le_bytes(), &[ts.len() as u8], ts],
        );
        w.tlv(0x14, &[self.fw_build_id.as_bytes()]);
        if self.eeprom_caldata != 0 {
            w.u32(0x19, self.eeprom_caldata);
        }
        w.finish()
    }
}

// ---------------------------------------------------------------------
// BDF_DOWNLOAD.
// ---------------------------------------------------------------------

/// `QMI_WLANFW_MAX_DATA_SIZE_V01`: the most one `BDF_DOWNLOAD` carries.
pub const MAX_DATA_SIZE: usize = 6144;
/// `ATH11K_QMI_MAX_BDF_FILE_NAME_SIZE`: the "length" of an EEPROM request.
pub const MAX_BDF_FILE_NAME_SIZE: u32 = 64;
/// The largest `BDF_DOWNLOAD` request (`QMI_WLANFW_BDF_DOWNLOAD_REQ_MSG_V01_MAX_LEN`
/// plus the header).
pub const BDF_DOWNLOAD_MAX: usize = HDR_LEN + 6182;

/// `bdf_type` (`enum ath11k_qmi_bdf_type` / file types).
pub mod bdf_type {
    /// `ATH11K_QMI_BDF_TYPE_BIN`.
    pub const BIN: u8 = 0;
    /// `ATH11K_QMI_BDF_TYPE_ELF`.
    pub const ELF: u8 = 1;
    /// `ATH11K_QMI_FILE_TYPE_CALDATA`.
    pub const CALDATA: u8 = 2;
    /// `ATH11K_QMI_FILE_TYPE_EEPROM`.
    pub const EEPROM: u8 = 3;
    /// `ATH11K_QMI_BDF_TYPE_REGDB`.
    pub const REGDB: u8 = 4;
}

/// One `qmi_wlanfw_bdf_download_req_msg_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdfSegment<'a> {
    /// `file_id` (0x10): the board id.
    pub file_id: u32,
    /// `total_size` (0x11): bytes remaining including this segment.
    pub total_size: u32,
    /// `seg_id` (0x12).
    pub seg_id: u32,
    /// `data` (0x13; a 16-bit count, then the bytes); `None` for an EEPROM
    /// request.
    pub data: Option<&'a [u8]>,
    /// `end` (0x14).
    pub end: bool,
    /// `bdf_type` (0x15, [`bdf_type`]).
    pub bdf_type: u8,
}

impl<'a> BdfSegment<'a> {
    /// The segments `ath11k_qmi_load_file_target_mem()` sends for `data` of
    /// type `ty`: [`MAX_DATA_SIZE`] at a time, `end` on the last; an
    /// EEPROM request is one segment without data.
    pub fn chunks(file_id: u32, ty: u8, data: &'a [u8]) -> impl Iterator<Item = Self> + 'a {
        let eeprom = ty == bdf_type::EEPROM;
        let total = if eeprom {
            MAX_BDF_FILE_NAME_SIZE as usize
        } else {
            data.len()
        };
        let n = if eeprom {
            1
        } else {
            total.div_ceil(MAX_DATA_SIZE)
        };
        (0..n).map(move |i| {
            let at = i * MAX_DATA_SIZE;
            let end = eeprom || i + 1 == n;
            Self {
                file_id,
                total_size: (total - at) as u32,
                seg_id: i as u32,
                data: if eeprom {
                    None
                } else {
                    Some(&data[at..(at + MAX_DATA_SIZE).min(total)])
                },
                end,
                bdf_type: ty,
            }
        })
    }

    /// Encode.
    pub fn encode(&self, out: &mut [u8], txn: u16) -> Result<usize, QmiError> {
        let mut w = Writer::new(out, QMI_REQUEST, txn, msg::BDF_DOWNLOAD);
        w.u8(0x01, 1);
        w.u32(0x10, self.file_id);
        w.u32(0x11, self.total_size);
        w.u32(0x12, self.seg_id);
        if let Some(d) = self.data {
            if d.len() > MAX_DATA_SIZE {
                return Err(QmiError::TooMany {
                    ty: 0x13,
                    count: d.len(),
                });
            }
            w.tlv(0x13, &[&(d.len() as u16).to_le_bytes(), d]);
        }
        w.u8(0x14, u8::from(self.end));
        w.u8(0x15, self.bdf_type);
        w.finish()
    }

    /// Decode (the firmware's side).
    pub fn decode(m: &Message<'a>) -> Result<Self, QmiError> {
        let data = match m.tlv(0x13)? {
            None => None,
            Some(v) => {
                let n = le16(v, 0).ok_or(QmiError::Missing(0x13))? as usize;
                Some(v.get(2..2 + n).ok_or(QmiError::Missing(0x13))?)
            }
        };
        Ok(Self {
            file_id: m.u32(0x10)?.unwrap_or(0),
            total_size: m.u32(0x11)?.ok_or(QmiError::Missing(0x11))?,
            seg_id: m.u32(0x12)?.ok_or(QmiError::Missing(0x12))?,
            data,
            end: m.u8(0x14)?.unwrap_or(0) != 0,
            bdf_type: m.u8(0x15)?.unwrap_or(0),
        })
    }
}

// ---------------------------------------------------------------------
// M3_INFO, WLAN_INI.
// ---------------------------------------------------------------------

/// `qmi_wlanfw_m3_info_req_msg_v01`: where the M3 image is (zero when the
/// chip has none).
pub fn m3_info(out: &mut [u8], txn: u16, addr: u64, size: u32) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::M3_INFO);
    w.tlv(0x01, &[&addr.to_le_bytes()]);
    w.u32(0x02, size);
    w.finish()
}

/// Decode an `M3_INFO` request: `(addr, size)`.
pub fn decode_m3_info(m: &Message<'_>) -> Result<(u64, u32), QmiError> {
    Ok((
        m.u64(0x01)?.ok_or(QmiError::Missing(0x01))?,
        m.u32(0x02)?.ok_or(QmiError::Missing(0x02))?,
    ))
}

/// `qmi_wlanfw_aux_uc_info_req_msg_v01`: where the auxiliary microcode is.
pub fn aux_uc_info(out: &mut [u8], txn: u16, addr: u64, size: u32) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::AUX_UC_INFO);
    w.tlv(0x01, &[&addr.to_le_bytes()]);
    w.u32(0x02, size);
    w.finish()
}

/// Decode an `AUX_UC_INFO` request: `(addr, size)`.
pub fn decode_aux_uc_info(m: &Message<'_>) -> Result<(u64, u32), QmiError> {
    decode_m3_info(m)
}

/// `QMI_WLFW_AUX_UC_SUPPORT_V01` in `CAP`'s `fw_caps`.
pub const FW_CAP_AUX_UC: u64 = 1 << 2;

/// `fw_caps` (0x1A) of a `CAP` response, zero when absent.
pub fn fw_caps(m: &Message<'_>) -> Result<u64, QmiError> {
    Ok(m.u64(0x1a)?.unwrap_or(0))
}

/// `qmi_wlanfw_wlan_ini_req_msg_v01` (`enablefwlog`, 0x10).
pub fn wlan_ini(out: &mut [u8], txn: u16, enable_fwlog: bool) -> Result<usize, QmiError> {
    let mut w = Writer::new(out, QMI_REQUEST, txn, msg::WLAN_INI);
    w.u8(0x10, u8::from(enable_fwlog));
    w.finish()
}

/// What an indication from the WLFW service means to the transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Indication {
    /// `QMI_WLFW_FW_READY_IND_V01`: the firmware is up (`ATH11K_QMI_EVENT_FW_READY`).
    FwReady,
    /// `QMI_WLFW_FW_INIT_DONE_IND_V01`.
    FwInitDone,
    /// `QMI_WLFW_COLD_BOOT_CAL_DONE_IND_V01`.
    ColdBootCalDone,
    /// `QMI_WLFW_REQUEST_MEM_IND_V01`: the firmware wants host memory.
    RequestMem,
    /// `QMI_WLFW_FW_MEM_READY_IND_V01`.
    FwMemReady,
    /// Anything else (message id).
    Other(u16),
}

impl Indication {
    /// Classify an indication by id.
    #[must_use]
    pub const fn of(id: u16) -> Self {
        match id {
            msg::FW_READY_IND => Self::FwReady,
            msg::FW_INIT_DONE_IND => Self::FwInitDone,
            msg::COLD_BOOT_CAL_DONE_IND => Self::ColdBootCalDone,
            msg::REQUEST_MEM_IND => Self::RequestMem,
            msg::FW_MEM_READY_IND => Self::FwMemReady,
            x => Self::Other(x),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ce::PipeDir;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn wlan_mode_bytes() {
        let mut b = [0u8; 32];
        let n = wlan_mode(&mut b, 5, mode::NORMAL).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 5, 0, 0x22, 0, 11, 0, 0x01, 4, 0, 0, 0, 0, 0, 0x10, 1, 0, 0
            ]
        );
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(m.tlv(0x01).unwrap(), Some(&[0u8, 0, 0, 0][..]));
        assert_eq!(m.tlv(0x10).unwrap(), Some(&[0u8][..]));
    }

    #[test]
    fn wlan_cfg_arrays() {
        let pipes = [CePipeConfig {
            pipe: 0,
            dir: PipeDir::Out,
            nentries: 32,
            nbytes_max: 2048,
            flags: 0,
        }];
        let svcs = [ServiceToPipe {
            service: 0x100,
            dir: PipeDir::Out,
            pipe: 3,
        }];
        let mut b = [0u8; 256];
        let n = wlan_cfg(
            &mut b,
            1,
            "WIN",
            &pipes,
            &svcs,
            &[0x00a0_0400],
            ShadowTlv::V2,
        )
        .unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(m.tlv(0x10).unwrap(), Some(&b"WIN"[..]));
        let t = m.tlv(0x11).unwrap().unwrap();
        assert_eq!(t.len(), 21);
        assert_eq!(t[0], 1);
        assert_eq!(m.tlv(0x12).unwrap().unwrap()[0], 1);
        assert_eq!(m.tlv(0x14).unwrap().unwrap(), &[1, 0x00, 0x04, 0xa0, 0x00]);
    }

    #[test]
    fn cnss_host_cap_carries_the_platform() {
        let platform = Platform {
            wake_msi: Some(0x23),
            name: Some("qcom,canoe"),
            build_type: Some(HOST_BUILD_TYPE_SECONDARY),
        };
        let c = HostCap {
            num_clients: Some(1),
            ..HostCap::default()
        };
        let mut b = [0u8; 128];
        let n = c.encode_with(&mut b, 9, &platform).unwrap();
        assert_eq!(
            &b[HDR_LEN..n],
            b"\x10\x04\0\x01\0\0\0\x11\x04\0\x23\0\0\0\x1e\x0a\0qcom,canoe\x20\x04\0\x02\0\0\0"
        );
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(Platform::decode(&m), Ok(platform));
        assert_eq!(HostCap::decode(&m), Ok(c));
    }

    #[test]
    fn aux_uc_info_bytes() {
        let mut b = [0u8; 64];
        let n = aux_uc_info(&mut b, 3, 0x1_2345_6000, 0x8000).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 3, 0, 0x5a, 0, 18, 0, // header; the request's 18-byte maximum
                0x01, 8, 0, 0x00, 0x60, 0x45, 0x23, 1, 0, 0, 0, // addr
                0x02, 4, 0, 0x00, 0x80, 0, 0, // size
            ]
        );
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(decode_aux_uc_info(&m), Ok((0x1_2345_6000, 0x8000)));
    }

    #[test]
    fn host_cap_bytes() {
        let c = HostCap {
            num_clients: Some(1),
            nm_modem: Some(0x1e),
            bdf_support: Some(1),
            m3_support: Some(1),
            m3_cache_support: Some(1),
            cal_done: Some(0),
            mem_cfg_mode: Some(0),
            ..HostCap::default()
        };
        let mut b = [0u8; 128];
        let n = c.encode(&mut b, 9).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 9, 0, 0x34, 0, 31, 0, // header
                0x10, 4, 0, 1, 0, 0, 0, // num_clients
                0x13, 1, 0, 0x1e, // nm_modem
                0x14, 1, 0, 1, // bdf_support
                0x16, 1, 0, 1, // m3_support
                0x17, 1, 0, 1, // m3_cache_support
                0x1a, 1, 0, 0, // cal_done
                0x1c, 1, 0, 0, // mem_cfg_mode
            ][..]
        );
    }

    #[test]
    fn respond_mem_bytes() {
        let mut b = [0u8; 64];
        let g = [MemGrant {
            addr: 0x1_2345_6000,
            size: 0x4_0000,
            ty: mem_type::HOST_DDR,
        }];
        let n = respond_mem(&mut b, 3, &g).unwrap();
        assert_eq!(
            &b[7..n],
            &[
                0x01, 18, 0, 1, // TLV, length, count
                0x00, 0x60, 0x45, 0x23, 1, 0, 0, 0, // addr
                0, 0, 4, 0, // size
                1, 0, 0, 0, // type
                0, // restore
            ][..]
        );
        // The delayed answer: no segments.
        let n = respond_mem(&mut b, 4, &[]).unwrap();
        assert_eq!(&b[7..n], &[0x01, 1, 0, 0][..]);
    }

    #[test]
    fn bdf_chunks_cover_the_file() {
        let data: Vec<u8> = (0..13_000u32).map(|i| i as u8).collect();
        let segs: Vec<_> = BdfSegment::chunks(0x106, bdf_type::ELF, &data).collect();
        assert_eq!(segs.len(), 3);
        assert_eq!(
            segs.iter().map(|s| s.total_size).collect::<Vec<_>>(),
            [13_000, 13_000 - 6144, 13_000 - 2 * 6144]
        );
        assert_eq!(
            segs.iter().map(|s| s.end).collect::<Vec<_>>(),
            [false, false, true]
        );
        let eeprom: Vec<_> = BdfSegment::chunks(1, bdf_type::EEPROM, &[]).collect();
        assert_eq!(eeprom.len(), 1);
        assert_eq!(
            (eeprom[0].data, eeprom[0].end, eeprom[0].total_size),
            (None, true, 64)
        );
    }

    fn any_host_cap() -> impl Strategy<Value = HostCap> {
        let o8 = || proptest::option::of(any::<u8>());
        (
            proptest::option::of(any::<u32>()),
            (o8(), o8(), o8(), o8(), o8(), o8()),
            proptest::option::of((
                any::<u16>(),
                any::<u8>(),
                any::<u16>(),
                0u8..=3,
                any::<[u8; 18]>(),
            )),
            proptest::option::of(any::<u64>()),
            o8(),
        )
            .prop_map(
                |(num_clients, (nm, bdf, m3, m3c, cal, mode), mlo, feature_list, dyn_mem)| {
                    HostCap {
                        num_clients,
                        nm_modem: nm,
                        bdf_support: bdf,
                        m3_support: m3,
                        m3_cache_support: m3c,
                        cal_done: cal,
                        mem_cfg_mode: mode,
                        mlo: mlo.map(|(chip_id, group_id, max_peer, num_chips, b)| {
                            let mut chips = [MloChip::default(); MAX_NUM_MLO_CHIPS];
                            for (c, e) in chips.iter_mut().zip(b.as_chunks::<6>().0) {
                                *c = MloChip {
                                    chip_id: e[0],
                                    num_local_links: e[1],
                                    hw_link_id: [e[2], e[3]],
                                    valid_mlo_link_id: [e[4], e[5]],
                                };
                            }
                            Mlo {
                                chip_id,
                                group_id,
                                max_peer,
                                num_chips,
                                chips,
                            }
                        }),
                        feature_list,
                        dynamic_mem_support: dyn_mem,
                    }
                },
            )
    }

    proptest! {
        #[test]
        fn host_cap_round_trips(c in any_host_cap(), txn: u16) {
            let mut b = [0u8; 256];
            let n = c.encode(&mut b, txn).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            prop_assert_eq!((m.hdr.ty, m.hdr.txn, m.hdr.msg), (QMI_REQUEST, txn, msg::HOST_CAP));
            prop_assert_eq!(HostCap::decode(&m).unwrap(), c);
        }

        #[test]
        fn mem_request_round_trips(segs in proptest::collection::vec((any::<u32>(), any::<u32>()), 0..=MAX_NUM_MEM_SEG)) {
            let segs: Vec<_> = segs.iter().map(|&(size, ty)| MemSeg { size, ty }).collect();
            let r = MemRequest::new(&segs).unwrap();
            let mut b = vec![0u8; 1024];
            let n = r.encode(&mut b).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            let d = MemRequest::decode(&m).unwrap();
            prop_assert_eq!(d.segs(), &segs[..]);
        }

        #[test]
        fn respond_mem_round_trips(g in proptest::collection::vec((any::<u64>(), any::<u32>(), any::<u32>()), 0..=MAX_NUM_MEM_SEG)) {
            let g: Vec<_> = g.iter().map(|&(addr, size, ty)| MemGrant { addr, size, ty }).collect();
            let mut b = vec![0u8; 1024];
            let n = respond_mem(&mut b, 1, &g).unwrap();
            let mut out = [MemGrant::default(); MAX_NUM_MEM_SEG];
            let k = decode_respond_mem(&Message::parse(&b[..n]).unwrap(), &mut out).unwrap();
            prop_assert_eq!(&out[..k], &g[..]);
        }

        #[test]
        fn target_cap_round_trips(ids in any::<[u32; 6]>(), ts in "[ -~]{0,32}", build in "[ -~]{0,128}", txn: u16) {
            let t = TargetCap {
                chip_id: ids[0],
                chip_family: ids[1],
                board_id: ids[2],
                soc_id: ids[3],
                fw_version: ids[4],
                fw_build_timestamp: QmiStr::new(ts.as_bytes()),
                fw_build_id: QmiStr::new(build.as_bytes()),
                eeprom_caldata: ids[5],
            };
            let mut b = [0u8; 512];
            let n = t.encode(&mut b, txn).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            prop_assert_eq!(m.result().unwrap(), Ok(()));
            prop_assert_eq!(TargetCap::decode(&m).unwrap(), t);
        }

        #[test]
        fn bdf_segments_reassemble(len in 0usize..20_000, ty in 0u8..=4, file_id: u32) {
            let data: Vec<u8> = (0..len).map(|i| (i * 7) as u8).collect();
            let mut got = Vec::new();
            let mut b = vec![0u8; BDF_DOWNLOAD_MAX];
            let segs: Vec<_> = BdfSegment::chunks(file_id, ty, &data).collect();
            for (i, s) in segs.iter().enumerate() {
                let n = s.encode(&mut b, i as u16).unwrap();
                prop_assert!(n <= BDF_DOWNLOAD_MAX);
                let m = Message::parse(&b[..n]).unwrap();
                let d = BdfSegment::decode(&m).unwrap();
                prop_assert_eq!(d, *s);
                prop_assert_eq!(d.seg_id as usize, i);
                prop_assert_eq!(d.end, i + 1 == segs.len());
                if let Some(x) = d.data { got.extend_from_slice(x); }
            }
            if ty == bdf_type::EEPROM {
                prop_assert_eq!(segs.len(), 1);
            } else {
                prop_assert_eq!(got, data);
            }
        }

        #[test]
        fn decoders_never_panic(body in proptest::collection::vec(any::<u8>(), 0..200), id: u16) {
            let mut b = vec![QMI_RESPONSE, 0, 0];
            b.extend_from_slice(&id.to_le_bytes());
            b.extend_from_slice(&(body.len() as u16).to_le_bytes());
            b.extend_from_slice(&body);
            if let Ok(m) = Message::parse(&b) {
                let _ = HostCap::decode(&m);
                let _ = PhyCap::decode(&m);
                let _ = MemRequest::decode(&m);
                let _ = TargetCap::decode(&m);
                let _ = BdfSegment::decode(&m);
                let _ = decode_m3_info(&m);
                let mut out = [MemGrant::default(); 4];
                let _ = decode_respond_mem(&m, &mut out);
            }
        }
    }

    proptest! {
        #[test]
        fn parse_never_panics(b in proptest::collection::vec(any::<u8>(), 0..64), ty: u8) {
            if let Ok(m) = Message::parse(&b) {
                let _ = m.tlv(ty);
                let _ = m.result();
            }
        }
        #[test]
        fn writer_round_trips(txn: u16, id: u16, vals in proptest::collection::vec((any::<u8>(), any::<u32>()), 0..8)) {
            let mut b = [0u8; 128];
            let mut w = Writer::new(&mut b, QMI_RESPONSE, txn, id);
            for (t, v) in &vals { w.u32(*t, *v); }
            let n = w.finish().unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            prop_assert_eq!(m.hdr.txn, txn);
            prop_assert_eq!(m.hdr.msg, id);
            for (t, v) in &vals {
                // First occurrence wins.
                let first = vals.iter().find(|(x, _)| x == t).unwrap().1;
                prop_assert_eq!(m.tlv(*t).unwrap(), Some(&first.to_le_bytes()[..]));
                let _ = v;
            }
        }
    }
}
