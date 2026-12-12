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

/// `qmi_wlanfw_wlan_cfg_req_msg_v01` (`ath11k_qmi_wlanfw_wlan_cfg_send()`):
/// host version (0x10), the target CE pipes (0x11), the service-to-pipe
/// map (0x12; the zero terminator row is not sent), and the shadow
/// register addresses (0x14, `shadow_reg_v2`) when the chip uses them.
pub fn wlan_cfg(
    out: &mut [u8],
    txn: u16,
    host_version: &str,
    pipes: &[CePipeConfig],
    services: &[ServiceToPipe],
    shadow: &[u32],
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
    if shadow.len() > MAX_NUM_SHADOW_REG_V2 {
        return Err(QmiError::TooMany {
            ty: 0x14,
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
        tlv_array(&mut w, 0x14, shadow.len(), 4, &|i, e| {
            e.copy_from_slice(&shadow[i].to_le_bytes());
        });
    }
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
        let n = wlan_cfg(&mut b, 1, "WIN", &pipes, &svcs, &[0x00a0_0400]).unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(m.tlv(0x10).unwrap(), Some(&b"WIN"[..]));
        let t = m.tlv(0x11).unwrap().unwrap();
        assert_eq!(t.len(), 21);
        assert_eq!(t[0], 1);
        assert_eq!(m.tlv(0x12).unwrap().unwrap()[0], 1);
        assert_eq!(m.tlv(0x14).unwrap().unwrap(), &[1, 0x00, 0x04, 0xa0, 0x00]);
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
