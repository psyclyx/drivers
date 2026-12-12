//! The host-to-card command and card-to-host event headers (Linux
//! `fw.h`): `struct fwcmd_hdr` (`H2C_HDR_*`, `rtw89_h2c_pkt_set_hdr()`),
//! `struct rtw89_c2h_hdr` (`RTW89_C2H_HDR_*`), the done/receive
//! acknowledgements (`struct rtw89_c2h_done_ack`, `rtw89_c2h_rev_ack`),
//! and the register mailbox headers (`RTW89_H2CREG_HDR_*`,
//! `RTW89_C2HREG_HDR_*`).

/// `H2C_HEADER_LEN`.
pub const H2C_HEADER_LEN: usize = 8;
/// `RTW89_C2H_HEADER_LEN`.
pub const C2H_HEADER_LEN: usize = 8;
/// `FWCMD_TYPE_H2C`: the only delivery type Linux uses.
pub const FWCMD_TYPE_H2C: u8 = 0;
/// `H2C_CAT_MAC`.
pub const H2C_CAT_MAC: u8 = 1;
/// `H2C_CL_MAC_FWDL`.
pub const H2C_CL_MAC_FWDL: u8 = 3;
/// `H2C_FUNC_MAC_FWHDR_DL`.
pub const H2C_FUNC_MAC_FWHDR_DL: u8 = 0;
/// `RTW89_C2H_CAT_MAC`.
pub const C2H_CAT_MAC: u8 = 1;
/// `RTW89_MAC_C2H_CLASS_INFO`.
pub const C2H_CLASS_INFO: u8 = 0;
/// `RTW89_MAC_C2H_FUNC_REC_ACK`.
pub const C2H_FUNC_REC_ACK: u8 = 0;
/// `RTW89_MAC_C2H_FUNC_DONE_ACK`.
pub const C2H_FUNC_DONE_ACK: u8 = 1;
/// `RTW89_MAC_C2H_FUNC_C2H_LOG`.
pub const C2H_FUNC_C2H_LOG: u8 = 2;
/// `RTW89_MAC_C2H_CLASS_FWDBG`.
pub const C2H_CLASS_FWDBG: u8 = 5;
/// The largest `TOTAL_LEN` the header field holds.
pub const H2C_TOTAL_LEN_MAX: usize = 0x3fff;

/// The 8-byte header in front of every H2C (`rtw89_h2c_pkt_set_hdr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct H2cHdr {
    /// `H2C_HDR_DEL_TYPE`.
    pub del_type: u8,
    /// `H2C_HDR_CAT`.
    pub cat: u8,
    /// `H2C_HDR_CLASS`.
    pub class: u8,
    /// `H2C_HDR_FUNC`.
    pub func: u8,
    /// `H2C_HDR_H2C_SEQ`.
    pub seq: u8,
    /// `H2C_HDR_TOTAL_LEN`: header plus payload.
    pub total_len: u16,
    /// `H2C_HDR_REC_ACK`: ask for a receive ack.
    pub rec_ack: bool,
    /// `H2C_HDR_DONE_ACK`: ask for a done ack.
    pub done_ack: bool,
}

impl H2cHdr {
    /// The header bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; H2C_HEADER_LEN] {
        let h0 = (self.cat as u32 & 3)
            | ((self.class as u32 & 0x3f) << 2)
            | ((self.func as u32) << 8)
            | ((self.del_type as u32 & 0xf) << 16)
            | ((self.seq as u32) << 24);
        let h1 = (self.total_len as u32 & 0x3fff)
            | if self.rec_ack { 1 << 14 } else { 0 }
            | if self.done_ack { 1 << 15 } else { 0 };
        let a = h0.to_le_bytes();
        let b = h1.to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
    }

    /// Decode header bytes (what the firmware does).
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; H2C_HEADER_LEN]) -> Self {
        let h0 = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let h1 = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        Self {
            cat: (h0 & 3) as u8,
            class: ((h0 >> 2) & 0x3f) as u8,
            func: ((h0 >> 8) & 0xff) as u8,
            del_type: ((h0 >> 16) & 0xf) as u8,
            seq: (h0 >> 24) as u8,
            total_len: (h1 & 0x3fff) as u16,
            rec_ack: h1 & (1 << 14) != 0,
            done_ack: h1 & (1 << 15) != 0,
        }
    }
}

/// `rtw89_h2c_pkt_set_hdr()`'s receive-ack rule on AX: every fourth H2C
/// asks for one (`!(h2c_seq % 4)`), whatever the caller wanted.
#[inline]
#[must_use]
pub const fn ax_forces_rec_ack(seq: u8) -> bool {
    seq.is_multiple_of(4)
}

/// The 8-byte header of every C2H.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct C2hHdr {
    /// `RTW89_C2H_HDR_W0_CATEGORY`.
    pub cat: u8,
    /// `RTW89_C2H_HDR_W0_CLASS`.
    pub class: u8,
    /// `RTW89_C2H_HDR_W0_FUNC`.
    pub func: u8,
    /// `RTW89_C2H_HDR_W1_LEN`: header plus payload.
    pub len: u16,
}

impl C2hHdr {
    /// Decode the first [`C2H_HEADER_LEN`] bytes of `b`; `None` if shorter.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        let w0 = u32::from_le_bytes(b.get(0..4)?.try_into().ok()?);
        let w1 = u32::from_le_bytes(b.get(4..8)?.try_into().ok()?);
        Some(Self {
            cat: (w0 & 3) as u8,
            class: ((w0 >> 2) & 0x3f) as u8,
            func: ((w0 >> 8) & 0xff) as u8,
            len: (w1 & 0x3fff) as u16,
        })
    }

    /// The header bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; C2H_HEADER_LEN] {
        let w0 =
            (self.cat as u32 & 3) | ((self.class as u32 & 0x3f) << 2) | ((self.func as u32) << 8);
        let w1 = self.len as u32 & 0x3fff;
        let a = w0.to_le_bytes();
        let b = w1.to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
    }
}

/// What a C2H says about an earlier H2C.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ack {
    /// `rtw89_mac_c2h_rec_ack()`: the firmware received it.
    Received {
        /// The H2C's category.
        cat: u8,
        /// Its class.
        class: u8,
        /// Its function.
        func: u8,
        /// Its sequence number.
        seq: u8,
    },
    /// `rtw89_mac_c2h_done_ack()`: the firmware executed it.
    Done {
        /// The H2C's category.
        cat: u8,
        /// Its class.
        class: u8,
        /// Its function.
        func: u8,
        /// `H2C_RETURN`: 0 on success.
        ret: u8,
        /// Its sequence number.
        seq: u8,
    },
}

impl Ack {
    /// The acknowledgement a C2H carries, if it is one (category MAC,
    /// class INFO, function REC_ACK or DONE_ACK, at least 12 bytes).
    #[must_use]
    pub fn decode(c2h: &[u8]) -> Option<Self> {
        let h = C2hHdr::decode(c2h)?;
        if h.cat != C2H_CAT_MAC || h.class != C2H_CLASS_INFO {
            return None;
        }
        let w2 = u32::from_le_bytes(c2h.get(8..12)?.try_into().ok()?);
        let cat = (w2 & 3) as u8;
        let class = ((w2 >> 2) & 0x3f) as u8;
        let func = ((w2 >> 8) & 0xff) as u8;
        match h.func {
            C2H_FUNC_REC_ACK => Some(Self::Received {
                cat,
                class,
                func,
                seq: ((w2 >> 16) & 0xff) as u8,
            }),
            C2H_FUNC_DONE_ACK => Some(Self::Done {
                cat,
                class,
                func,
                ret: ((w2 >> 16) & 0xff) as u8,
                seq: (w2 >> 24) as u8,
            }),
            _ => None,
        }
    }

    /// The 12-byte C2H carrying this acknowledgement (what the firmware sends).
    #[must_use]
    pub fn encode(&self) -> [u8; 12] {
        let (func, w2) = match *self {
            Self::Received {
                cat,
                class,
                func,
                seq,
            } => (
                C2H_FUNC_REC_ACK,
                u32::from(cat & 3)
                    | (u32::from(class & 0x3f) << 2)
                    | (u32::from(func) << 8)
                    | (u32::from(seq) << 16),
            ),
            Self::Done {
                cat,
                class,
                func,
                ret,
                seq,
            } => (
                C2H_FUNC_DONE_ACK,
                u32::from(cat & 3)
                    | (u32::from(class & 0x3f) << 2)
                    | (u32::from(func) << 8)
                    | (u32::from(ret) << 16)
                    | (u32::from(seq) << 24),
            ),
        };
        let h = C2hHdr {
            cat: C2H_CAT_MAC,
            class: C2H_CLASS_INFO,
            func,
            len: 12,
        }
        .encode();
        let mut out = [0u8; 12];
        out[..8].copy_from_slice(&h);
        out[8..].copy_from_slice(&w2.to_le_bytes());
        out
    }
}

/// `RTW89_H2CREG_MAX` / `RTW89_C2HREG_MAX`: dwords in a mailbox message.
pub const REG_MSG_DWORDS: usize = 4;
/// `RTW89_H2CREG_HDR_LEN` / `RTW89_C2HREG_HDR_LEN`: header bytes.
pub const REG_HDR_LEN: usize = 2;

/// A register mailbox message (`struct rtw89_mac_h2c_info` /
/// `rtw89_mac_c2h_info`): a 7-bit function id and up to 14 content bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RegMsg {
    /// `RTW89_*REG_HDR_FUNC_MASK`.
    pub func: u8,
    /// The four dwords, header included in dword 0's low 16 bits.
    pub words: [u32; REG_MSG_DWORDS],
}

impl RegMsg {
    /// An H2C mailbox message: `func` with `content_len` content bytes
    /// already in `words` (above the header); `rtw89_fw_write_h2c_reg()`
    /// fills the function and length (in dwords, rounded up, header included).
    #[must_use]
    pub const fn h2c(func: u8, content_len: usize, mut words: [u32; REG_MSG_DWORDS]) -> Self {
        let len = (content_len + REG_HDR_LEN).div_ceil(4) as u32;
        words[0] = (words[0] & !0xf7f) | (func as u32 & 0x7f) | ((len & 0xf) << 8);
        Self { func, words }
    }

    /// A C2H mailbox message as read: `rtw89_fw_read_c2h_reg()`.
    #[must_use]
    pub const fn c2h(words: [u32; REG_MSG_DWORDS]) -> Self {
        Self {
            func: (words[0] & 0x7f) as u8,
            words,
        }
    }

    /// Content bytes the header announces (`(LEN << 2) - HDR_LEN`).
    #[must_use]
    pub const fn content_len(&self) -> usize {
        (((self.words[0] >> 8) & 0xf) as usize * 4).saturating_sub(REG_HDR_LEN)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn h2c_header_round_trips(cat in 0u8..4, class in 0u8..64, func: u8, del in 0u8..16, seq: u8, len in 0u16..0x4000, r: bool, d: bool) {
            let h = H2cHdr { del_type: del, cat, class, func, seq, total_len: len, rec_ack: r, done_ack: d };
            prop_assert_eq!(H2cHdr::decode(&h.encode()), h);
        }

        #[test]
        fn acks_round_trip(cat in 0u8..4, class in 0u8..64, func: u8, ret: u8, seq: u8, done: bool) {
            let a = if done { Ack::Done { cat, class, func, ret, seq } } else { Ack::Received { cat, class, func, seq } };
            prop_assert_eq!(Ack::decode(&a.encode()), Some(a));
        }

        #[test]
        fn c2h_decode_is_total(b in proptest::collection::vec(any::<u8>(), 0..16)) {
            let _ = C2hHdr::decode(&b);
            let _ = Ack::decode(&b);
        }
    }

    #[test]
    fn fwdl_header_matches_linux() {
        // rtw89_h2c_pkt_set_hdr_fwdl(): CAT MAC, CLASS FWDL, FUNC FWHDR_DL, TOTAL_LEN.
        let h = H2cHdr {
            cat: H2C_CAT_MAC,
            class: H2C_CL_MAC_FWDL,
            func: H2C_FUNC_MAC_FWHDR_DL,
            total_len: 72,
            ..H2cHdr::default()
        };
        assert_eq!(h.encode(), [0x0d, 0, 0, 0, 72, 0, 0, 0]);
        assert!(ax_forces_rec_ack(0) && !ax_forces_rec_ack(5));
        let m = RegMsg::h2c(3, 2, [0; 4]);
        assert_eq!(m.words[0], 3 | (1 << 8));
        assert_eq!(RegMsg::c2h(m.words).content_len(), 2);
    }
}
