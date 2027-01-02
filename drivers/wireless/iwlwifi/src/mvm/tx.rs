//! Frames to send (`mvm/tx.c`, `fw/api/tx.h`): the command in front of a
//! frame (`struct iwl_tx_cmd_v6`) with its 802.11 header, and the answer
//! to it (`struct iwl_tx_resp_v3`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Front::data`], [`Front::management`] | `iwl_mvm_set_tx_params()`, `iwl_mvm_set_tx_cmd()`, `iwl_mvm_set_tx_cmd_rate()`, `iwl_mvm_set_tx_cmd_ccmp()`, and the 802.11 header mac80211 writes (`ieee80211_build_hdr()`) |
//! | [`Response`] | `iwl_mvm_rx_tx_cmd_single()`, `iwl_mvm_get_scd_ssn()` |
//!
//! The radio enciphers: the command carries the key, the frame the CCMP
//! header with its packet number, and the device adds the sum.

use super::cmd::{Writer, half, word};

/// `sizeof(struct iwl_tx_cmd_v6)` up to the 802.11 header.
const COMMAND: usize = 56;
/// The longest [`Front`]: a QoS header, its padding, the CCMP header and
/// SNAP.
const FRONT: usize = COMMAND + 28 + 8 + 8;

// enum iwl_tx_flags
const TX_CMD_FLG_PROT_REQUIRE: u32 = 1 << 0;
const TX_CMD_FLG_WRITE_TX_POWER: u32 = 1 << 1;
const TX_CMD_FLG_ACK: u32 = 1 << 3;
const TX_CMD_FLG_STA_RATE: u32 = 1 << 4;
const TX_CMD_FLG_BT_PRIO_POS: u32 = 11;
const TX_CMD_FLG_SEQ_CTL: u32 = 1 << 13;
const TX_CMD_FLG_MH_PAD: u32 = 1 << 20;
/// `TX_CMD_OFFLD_PAD`.
const TX_CMD_OFFLD_PAD: u16 = 1 << 13;
/// `TX_CMD_SEC_CCM`.
const TX_CMD_SEC_CCM: u8 = 2;
/// `IWL_MAX_TID_COUNT`: what is no data.
pub const TID_MANAGEMENT: u8 = 8;

// The frame control's first byte.
const DATA: u8 = 0x08;
const QOS_DATA: u8 = 0x88;
const ASSOC_REQ: u8 = 0x00;
const REASSOC_REQ: u8 = 0x20;
const DISASSOC: u8 = 0xa0;
const ACTION: u8 = 0xd0;
/// The second byte's To DS and Protected bits.
const TO_DS: u8 = 1 << 0;
const PROTECTED: u8 = 1 << 6;

/// The pairwise key and the number of the next frame under it.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct TxKey {
    /// The key.
    pub key: [u8; 16],
    /// Its id.
    pub id: u8,
    /// The packet number (48 bits), which no two frames may share.
    pub pn: u64,
}

impl core::fmt::Debug for TxKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TxKey")
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

impl TxKey {
    /// `iwl_mvm_set_tx_cmd_pn()`: the CCMP header.
    fn header(&self) -> [u8; 8] {
        const EXT_IV: u8 = 0x20;
        let p = self.pn.to_le_bytes();
        [
            p[0],
            p[1],
            0,
            EXT_IV | (self.id << 6),
            p[2],
            p[3],
            p[4],
            p[5],
        ]
    }
}

/// What holds for every frame to the access point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    /// Our address.
    pub mac: [u8; 6],
    /// The access point's.
    pub bssid: [u8; 6],
    /// The firmware's station.
    pub sta: u8,
    /// On 2.4 GHz, shared with Bluetooth.
    pub low_band: bool,
    /// Bluetooth's priorities go by the finer table
    /// (`iwl_mvm_is_mplut_supported()`).
    pub mplut: bool,
    /// The access point knows access categories.
    pub qos: bool,
    /// Rates come from the station's table: once the station is
    /// authorized.
    pub table: bool,
    /// The rate of frames outside the table ([`rate::legacy`](super::rate::legacy)).
    pub rate: u32,
    /// The firmware writes the power into action frames that report it
    /// (`IWL_UCODE_TLV_CAPA_TXPOWER_INSERTION_SUPPORT`).
    pub power_insertion: bool,
}

/// A frame's command, 802.11 header and what else goes before its body.
#[derive(Clone, Copy)]
pub struct Front {
    buf: [u8; FRONT],
    len: usize,
    /// The frame's length, for the byte-count table.
    pub frame: u16,
}

impl core::fmt::Debug for Front {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Front")
            .field("len", &self.len)
            .field("frame", &self.frame)
            .finish_non_exhaustive()
    }
}

struct Command {
    flags: u32,
    tid: u8,
    timeout: u16,
}

impl Front {
    /// The bytes for [`TxQueue::transmit`](crate::queue::txq::TxQueue::transmit).
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    fn build(
        l: &Link,
        c: &Command,
        header: &[u8],
        key: Option<&TxKey>,
        more: &[u8],
        body: usize,
    ) -> Option<Self> {
        const IWL_RTS_DFAULT_RETRY_LIMIT: u8 = 60;
        const IWL_DEFAULT_TX_RETRY: u8 = 15;
        const LIFE_TIME_INFINITE: u32 = 0xffff_ffff;
        let iv = key.map(TxKey::header);
        let iv = iv.as_ref().map_or(&[][..], |h| &h[..]);
        let frame = header.len() + iv.len() + more.len() + body;
        let frame = u16::try_from(frame).ok()?;
        // "pad the header so that the rest is dword aligned".
        let pad = header.len() % 4;
        let (mut flags, mut assist) = (c.flags, 0);
        if pad != 0 {
            flags |= TX_CMD_FLG_MH_PAD;
            assist |= TX_CMD_OFFLD_PAD;
        }
        let w = Writer::<COMMAND>::default()
            .u16(frame)
            .u16(assist)
            .u32(flags)
            .u32(0)
            .u32(if flags & TX_CMD_FLG_STA_RATE != 0 {
                0
            } else {
                l.rate
            })
            .u8(l.sta)
            .u8(if key.is_some() { TX_CMD_SEC_CCM } else { 0 })
            .u8(0)
            .u8(0)
            .bytes(key.map_or(&[0; 16], |k| &k.key))
            .u32(0)
            .u32(LIFE_TIME_INFINITE)
            .u32(0)
            .u8(0)
            .u8(IWL_RTS_DFAULT_RETRY_LIMIT)
            .u8(IWL_DEFAULT_TX_RETRY)
            .u8(c.tid)
            .u16(c.timeout)
            .u16(0)
            .done();
        let mut f = Self {
            buf: [0; FRONT],
            len: 0,
            frame,
        };
        for part in [&w[..], header, &[0; 2][..pad], iv, more] {
            f.buf
                .get_mut(f.len..f.len + part.len())?
                .copy_from_slice(part);
            f.len += part.len();
        }
        Some(f)
    }

    /// A data frame to `da` from `sa` of type `ethertype`, whose `body`
    /// bytes follow. `tid` is its traffic id, `sn` its sequence number
    /// where the access point knows access categories; `port` marks a
    /// frame of the key exchange. `None` when it is too long.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn data(
        l: &Link,
        da: &[u8; 6],
        sa: &[u8; 6],
        ethertype: [u8; 2],
        body: usize,
        tid: u8,
        sn: u16,
        key: Option<&TxKey>,
        port: bool,
    ) -> Option<Self> {
        // IEEE80211_MAX_DATA_LEN; IEEE80211_MAX_RTS_THRESHOLD is above it,
        // so that Linux never asks for protection by length.
        const MAX_DATA: usize = 2304;
        const RTS_THRESHOLD: usize = 2353;
        const SNAP: [u8; 6] = [0xaa, 0xaa, 3, 0, 0, 0];
        /// `PM_FRAME_MGMT`
        const KEEP_AWAKE: u16 = 2;
        if body + 8 > MAX_DATA {
            return None;
        }
        let tid = if l.qos { tid & 7 } else { 0 };
        let n = if l.qos { 26 } else { 24 };
        let mut h = [0u8; 26];
        h[0] = if l.qos { QOS_DATA } else { DATA };
        h[1] = TO_DS | if key.is_some() { PROTECTED } else { 0 };
        h[4..10].copy_from_slice(&l.bssid);
        h[10..16].copy_from_slice(sa);
        h[16..22].copy_from_slice(da);
        let mut flags = TX_CMD_FLG_ACK | (l.priority(Some(tid)) << TX_CMD_FLG_BT_PRIO_POS);
        if l.qos {
            h[22..24].copy_from_slice(&(sn << 4).to_le_bytes());
            h[24] = tid;
        } else {
            flags |= TX_CMD_FLG_SEQ_CTL;
        }
        if l.table {
            flags |= TX_CMD_FLG_STA_RATE;
        }
        if body + n + 8 + 4 > RTS_THRESHOLD {
            flags |= TX_CMD_FLG_PROT_REQUIRE;
        }
        let mut snap = [0u8; 8];
        snap[..6].copy_from_slice(&SNAP);
        snap[6..].copy_from_slice(&ethertype);
        let c = Command {
            flags,
            tid,
            timeout: if port { KEEP_AWAKE } else { 0 },
        };
        Self::build(l, &c, &h[..n], key, &snap, body)
    }

    /// A management frame with the 24 bytes of its `header` as the sender
    /// wrote them, whose `body` bytes follow; `action` are the first two
    /// of them. With `key` it goes protected.
    #[must_use]
    pub fn management(
        l: &Link,
        header: &[u8; 24],
        action: [u8; 2],
        body: usize,
        key: Option<&TxKey>,
    ) -> Option<Self> {
        // enum iwl_mvm_pm_frame: PM_FRAME_NONE, _MGMT, _ASSOC
        let kind = header[0];
        let timeout = match kind {
            ASSOC_REQ | REASSOC_REQ => 3,
            ACTION => 0,
            _ => 2,
        };
        let priority = if kind == DISASSOC {
            0
        } else {
            l.priority(None)
        };
        let mut flags = TX_CMD_FLG_SEQ_CTL | (priority << TX_CMD_FLG_BT_PRIO_POS);
        if header[4] & 1 == 0 {
            flags |= TX_CMD_FLG_ACK;
        }
        // ieee80211_action_contains_tpc(): a radio measurement's link
        // measurement report, or spectrum management's TPC report.
        if l.power_insertion && kind == ACTION && matches!(action, [0 | 5, 3]) {
            flags |= TX_CMD_FLG_WRITE_TX_POWER;
        }
        let mut h = *header;
        if key.is_some() {
            h[1] |= PROTECTED;
        }
        let c = Command {
            flags,
            tid: TID_MANAGEMENT,
            timeout,
        };
        Self::build(l, &c, &h, key, &[], body)
    }
}

impl Link {
    /// `iwl_mvm_bt_coex_tx_prio()`, for data on `tid` or management.
    const fn priority(&self, tid: Option<u8>) -> u32 {
        match (self.low_band, tid) {
            (false, _) => 0,
            (true, None) => 3,
            (true, Some(_)) if !self.qos => 0,
            (true, Some(tid)) => match (access_category(tid), self.mplut) {
                (3, _) | (2, false) => 3,
                (2, true) => 2,
                (1, true) => 1,
                _ => 0,
            },
        }
    }
}

/// The transmit FIFO of a traffic id, which is also the place of its
/// access category in [`MacContext::access`](super::cmd::MacContext):
/// background 0, best effort 1, video 2, voice 3 (`tid_to_mac80211_ac[]`,
/// `iwl_mvm_ac_to_tx_fifo[]`).
#[must_use]
pub const fn access_category(tid: u8) -> u8 {
    match tid {
        1 | 2 => 0,
        4 | 5 => 2,
        6 | 7 => 3,
        _ => 1,
    }
}

/// The answer to one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// `TX_STATUS_*`.
    pub status: u8,
    /// Retries it took (`failure_frame`).
    pub retries: u8,
    /// `initial_rate`.
    pub rate: u32,
    /// The color of the rate table it was sent by (`tlc_info`).
    pub color: u8,
    /// Every frame before this place in the queue is done.
    pub ssn: u16,
}

impl Response {
    /// Bytes [`decode`](Self::decode) looks at.
    pub const SIZE: usize = 44;

    /// A `TX_CMD` answer to a single frame.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        const STATUS: usize = 36;
        // Linux warns about more than one frame here; this op mode starts
        // no aggregates.
        if *b.first()? != 1 {
            return None;
        }
        Some(Self {
            status: half(b, STATUS)? as u8,
            retries: *b.get(3)?,
            rate: word(b, 4)?,
            color: (*b.get(32)? >> 4) & 7,
            ssn: (word(b, STATUS + 4)? & 0xfff) as u16,
        })
    }

    /// The access point acknowledged it (`TX_STATUS_SUCCESS`,
    /// `TX_STATUS_DIRECT_DONE`).
    #[must_use]
    pub const fn good(&self) -> bool {
        matches!(self.status, 1 | 2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINK: Link = Link {
        mac: [2; 6],
        bssid: [4; 6],
        sta: 0,
        low_band: true,
        mplut: true,
        qos: true,
        table: true,
        rate: 0x410d,
        power_insertion: true,
    };
    const KEY: TxKey = TxKey {
        key: [7; 16],
        id: 0,
        pn: 0x0102_0304_0506,
    };

    #[test]
    fn a_protected_qos_frame_is_padded_behind_its_header() {
        let f = Front::data(
            &LINK,
            &[6; 6],
            &[2; 6],
            [8, 0],
            100,
            0,
            5,
            Some(&KEY),
            false,
        )
        .unwrap();
        let b = f.bytes();
        assert_eq!(b.len(), 56 + 28 + 8 + 8);
        assert_eq!(f.frame, 26 + 8 + 8 + 100);
        assert_eq!(half(b, 0), Some(f.frame));
        assert_eq!(half(b, 2), Some(1 << 13));
        assert_eq!(word(b, 4), Some(1 << 20 | 1 << 11 | 1 << 4 | 1 << 3));
        assert_eq!(b[17], 2);
        assert_eq!(b[20..36], [7; 16]);
        assert_eq!((b[49], b[50]), (60, 15));
        let h = &b[56..];
        assert_eq!(h[..2], [0x88, 0x41]);
        assert_eq!(half(h, 22), Some(5 << 4));
        assert_eq!(h[28..36], [6, 5, 0, 0x20, 4, 3, 2, 1]);
        assert_eq!(h[36..], [0xaa, 0xaa, 3, 0, 0, 0, 8, 0]);
    }

    #[test]
    fn a_plain_frame_lets_the_firmware_count() {
        let l = Link {
            qos: false,
            table: false,
            ..LINK
        };
        let f = Front::data(&l, &[6; 6], &[2; 6], [0x88, 0x8e], 99, 7, 0, None, true).unwrap();
        let b = f.bytes();
        assert_eq!(b.len(), 56 + 24 + 8);
        assert_eq!(word(b, 4), Some(1 << 13 | 1 << 3));
        assert_eq!(word(b, 12), Some(0x410d));
        assert_eq!((b[51], b[52]), (0, 2));
        assert!(Front::data(&l, &[6; 6], &[2; 6], [8, 0], 2300, 0, 0, None, false).is_none());
    }

    #[test]
    fn management_goes_with_its_own_patience() {
        let mut h = [0u8; 24];
        h[4] = 4;
        let m = |h: &[u8; 24], a| {
            let f = Front::management(&LINK, h, a, 30, None).unwrap();
            let b = f.bytes();
            (word(b, 4).unwrap(), b[52], b[51])
        };
        assert_eq!(m(&h, [0; 2]), (1 << 13 | 3 << 11 | 1 << 3, 3, 8));
        h[0] = 0xb0;
        assert_eq!(m(&h, [0; 2]).1, 2);
        h[0] = 0xd0;
        assert_eq!(m(&h, [5, 3]), (1 << 13 | 3 << 11 | 1 << 3 | 2, 0, 8));
        h[0] = 0xa0;
        h[4] = 0xff;
        assert_eq!(m(&h, [0; 2]).0, 1 << 13);
        let f = Front::management(&LINK, &h, [0; 2], 2, Some(&KEY)).unwrap();
        assert_eq!(f.bytes()[57], 0x40);
        assert_eq!(f.frame, 24 + 8 + 2);
    }

    #[test]
    fn an_answer_is_read() {
        let mut b = [0u8; 44];
        b[0] = 1;
        b[3] = 2;
        b[4] = 0x0d;
        b[32] = 5 << 4;
        b[36] = 1;
        b[40..44].copy_from_slice(&0x1234u32.to_le_bytes());
        let r = Response::decode(&b).unwrap();
        assert!(r.good());
        assert_eq!((r.retries, r.color, r.ssn), (2, 5, 0x234));
        b[0] = 2;
        assert_eq!(Response::decode(&b), None);
    }
}
