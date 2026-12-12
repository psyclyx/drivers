//! The MCU command channel's framing (`mt76_connac_mcu.h`,
//! `mt76_connac2_mac.h`): command identifiers, the sequence number, the
//! connac2 command descriptor (`struct mt76_connac2_mcu_txd` and
//! `struct mt76_connac2_mcu_uni_txd`) a command is prefixed with, the event
//! header (`struct mt76_connac2_mcu_rxd`) every event starts with, and the
//! pure decisions Linux makes about an event: is it the answer to the
//! command in flight, and what value does it carry.
//!
//! Everything here is pure: encode into a caller's buffer, decode from
//! bytes. The queue a message travels on and the waiting are
//! [`ctrl`](crate::ctrl)'s.

use core::fmt;

// ---------------------------------------------------------------------
// Command identifiers
// ---------------------------------------------------------------------

/// `__MCU_CMD_FIELD_ID`.
const FIELD_ID: u32 = 0xff;
/// `__MCU_CMD_FIELD_EXT_ID`.
const FIELD_EXT_ID_SHIFT: u32 = 8;
/// `__MCU_CMD_FIELD_QUERY`.
const FIELD_QUERY: u32 = 1 << 16;
/// `__MCU_CMD_FIELD_UNI`.
const FIELD_UNI: u32 = 1 << 17;
/// `__MCU_CMD_FIELD_CE`.
const FIELD_CE: u32 = 1 << 18;
/// `__MCU_CMD_FIELD_WA`.
const FIELD_WA: u32 = 1 << 19;
/// `__MCU_CMD_FIELD_WM`.
const FIELD_WM: u32 = 1 << 20;

/// `MCU_CMD_EXT_CID`: the id of every extended command.
pub const MCU_CMD_EXT_CID: u8 = 0xed;

/// An MCU command as Linux encodes it in an `int cmd`: the command id in
/// bits 7:0, the extended id in 15:8, and the `QUERY`, `UNI`, `CE`, `WA`
/// and `WM` flags (`__MCU_CMD_FIELD_*`). Built with the `MCU_*_CMD()`
/// constructors below; the framing reads it back.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cmd(pub u32);

impl Cmd {
    /// `MCU_CMD_TARGET_ADDRESS_LEN_REQ`: start a download to an address.
    pub const TARGET_ADDRESS_LEN_REQ: Self = Self::new(0x01);
    /// `MCU_CMD_FW_START_REQ`: jump into the downloaded RAM code.
    pub const FW_START_REQ: Self = Self::new(0x02);
    /// `MCU_CMD_INIT_ACCESS_REG`.
    pub const INIT_ACCESS_REG: Self = Self::new(0x03);
    /// `MCU_CMD_NIC_POWER_CTRL`: restart the MCU (`mt76_connac_mcu_restart()`).
    pub const NIC_POWER_CTRL: Self = Self::new(0x04);
    /// `MCU_CMD_PATCH_START_REQ`: start a ROM patch download.
    pub const PATCH_START_REQ: Self = Self::new(0x05);
    /// `MCU_CMD_PATCH_FINISH_REQ`: apply the downloaded patch.
    pub const PATCH_FINISH_REQ: Self = Self::new(0x07);
    /// `MCU_CMD_PATCH_SEM_CONTROL`: take or release the patch semaphore.
    pub const PATCH_SEM_CONTROL: Self = Self::new(0x10);
    /// `MCU_CMD_CB_PATCH_SEM_CONTROL` (MT7928): the CBMCU patch semaphore.
    pub const CB_PATCH_SEM_CONTROL: Self = Self::new(0x30);
    /// `MCU_CMD_CB_PATCH_START_REQ` (MT7928): announce a CBMCU download.
    pub const CB_PATCH_START_REQ: Self = Self::new(0x31);
    /// `MCU_CMD_CB_PATCH_FINISH_REQ` (MT7928): apply what was downloaded.
    pub const CB_PATCH_FINISH_REQ: Self = Self::new(0x32);
    /// `MCU_CMD_FW_SCATTER`: a chunk of firmware, on the download ring,
    /// with no descriptor.
    pub const FW_SCATTER: Self = Self::new(0xee);
    /// `MCU_CMD_RESTART_DL_REQ`.
    pub const RESTART_DL_REQ: Self = Self::new(0xef);
    /// `MCU_CE_QUERY(REG_READ)`: read a register through the firmware
    /// (`mt76_connac_mcu_reg_rr()`).
    pub const REG_READ: Self = Self::ce(0xc0).query();
    /// `MCU_CE_CMD(REG_WRITE)` (`mt76_connac_mcu_reg_wr()`, no answer).
    pub const REG_WRITE: Self = Self::ce(0xc0);
    /// `MCU_CE_CMD(GET_NIC_CAPAB)` (`mt7921_mcu_get_nic_capability()`).
    pub const GET_NIC_CAPAB: Self = Self::ce(0x8a);
    /// `MCU_CE_CMD(FWLOG_2_HOST)` (`mt7921_mcu_fw_log_2_host()`).
    pub const FWLOG_2_HOST: Self = Self::ce(0xc5);
    /// `MCU_EXT_CMD(THERMAL_CTRL)`.
    pub const THERMAL_CTRL: Self = Self::ext(0x2c);
    /// `MCU_EXT_CMD(EFUSE_ACCESS)`.
    pub const EFUSE_ACCESS: Self = Self::ext(0x01);

    /// `MCU_CMD(_t)`: a legacy command id.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self(id as u32)
    }
    /// `MCU_EXT_CMD(_t)`: an extended command (`EXT_CID` plus the id).
    #[must_use]
    pub const fn ext(ext_id: u8) -> Self {
        Self(MCU_CMD_EXT_CID as u32 | ((ext_id as u32) << FIELD_EXT_ID_SHIFT))
    }
    /// `MCU_UNI_CMD(_t)`: a unified command.
    #[must_use]
    pub const fn uni(id: u8) -> Self {
        Self(FIELD_UNI | id as u32)
    }
    /// `MCU_CE_CMD(_t)`: a connac offload command.
    #[must_use]
    pub const fn ce(id: u8) -> Self {
        Self(FIELD_CE | id as u32)
    }
    /// `| __MCU_CMD_FIELD_QUERY` (`MCU_EXT_QUERY`, `MCU_CE_QUERY`, ..).
    #[must_use]
    pub const fn query(self) -> Self {
        Self(self.0 | FIELD_QUERY)
    }
    /// `| __MCU_CMD_FIELD_WA` (`MCU_WA_CMD`, `MCU_WA_EXT_CMD`): for the WA
    /// processor of an MT7915-family chip.
    #[must_use]
    pub const fn wa(self) -> Self {
        Self(self.0 | FIELD_WA)
    }
    /// `| __MCU_CMD_FIELD_WM` (`MCU_WM_UNI_CMD`).
    #[must_use]
    pub const fn wm(self) -> Self {
        Self(self.0 | FIELD_WM)
    }

    /// The command id (`__MCU_CMD_FIELD_ID`).
    #[must_use]
    pub const fn id(self) -> u8 {
        (self.0 & FIELD_ID) as u8
    }
    /// The extended id (`__MCU_CMD_FIELD_EXT_ID`), zero when none.
    #[must_use]
    pub const fn ext_id(self) -> u8 {
        (self.0 >> FIELD_EXT_ID_SHIFT) as u8
    }
    /// A query (as opposed to a set)?
    #[must_use]
    pub const fn is_query(self) -> bool {
        self.0 & FIELD_QUERY != 0
    }
    /// A unified command?
    #[must_use]
    pub const fn is_uni(self) -> bool {
        self.0 & FIELD_UNI != 0
    }
    /// A connac offload (`CE`) command?
    #[must_use]
    pub const fn is_ce(self) -> bool {
        self.0 & FIELD_CE != 0
    }
    /// For the WA processor?
    #[must_use]
    pub const fn is_wa(self) -> bool {
        self.0 & FIELD_WA != 0
    }
    /// Firmware download data (`FW_SCATTER`): no descriptor, the download
    /// ring.
    #[must_use]
    pub const fn is_scatter(self) -> bool {
        self.0 == Self::FW_SCATTER.0
    }

    /// `MCU_UNI_CMD(HIF_CTRL)`: connac3 sends it without `MCU_CMD_ACK`.
    pub const UNI_HIF_CTRL: Self = Self::uni(0x07);
    /// `MCU_UNI_CMD(CHIP_CONFIG)`: connac3 sends it without `MCU_CMD_ACK`.
    pub const UNI_CHIP_CONFIG: Self = Self::uni(0x0e);
    /// `MCU_EXT_CMD(SET_SER_TRIGGER)` (`mt7915_mcu_set_ser()`).
    pub const SET_SER_TRIGGER: Self = Self::ext(0x81);

    /// Linux's name for a command this crate knows, if any.
    #[must_use]
    pub const fn name(self) -> Option<&'static str> {
        Some(match self {
            Self::TARGET_ADDRESS_LEN_REQ => "TARGET_ADDRESS_LEN_REQ",
            Self::FW_START_REQ => "FW_START_REQ",
            Self::INIT_ACCESS_REG => "INIT_ACCESS_REG",
            Self::NIC_POWER_CTRL => "NIC_POWER_CTRL",
            Self::PATCH_START_REQ => "PATCH_START_REQ",
            Self::PATCH_FINISH_REQ => "PATCH_FINISH_REQ",
            Self::PATCH_SEM_CONTROL => "PATCH_SEM_CONTROL",
            Self::CB_PATCH_SEM_CONTROL => "CB_PATCH_SEM_CONTROL",
            Self::CB_PATCH_START_REQ => "CB_PATCH_START_REQ",
            Self::CB_PATCH_FINISH_REQ => "CB_PATCH_FINISH_REQ",
            Self::FW_SCATTER => "FW_SCATTER",
            Self::RESTART_DL_REQ => "RESTART_DL_REQ",
            Self::REG_READ => "CE_QUERY(REG_READ)",
            Self::REG_WRITE => "CE_CMD(REG_WRITE)",
            Self::GET_NIC_CAPAB => "CE_CMD(GET_NIC_CAPAB)",
            Self::FWLOG_2_HOST => "CE_CMD(FWLOG_2_HOST)",
            Self::THERMAL_CTRL => "EXT_CMD(THERMAL_CTRL)",
            Self::EFUSE_ACCESS => "EXT_CMD(EFUSE_ACCESS)",
            _ => return None,
        })
    }
}

impl fmt::Debug for Cmd {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl fmt::Display for Cmd {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.name() {
            Some(n) => f.write_str(n),
            None => write!(f, "{:#08x}", self.0),
        }
    }
}

// ---------------------------------------------------------------------
// Sequence numbers
// ---------------------------------------------------------------------

/// `mt76_connac2_mcu_fill_message()`: the next sequence number. The
/// counter (`mcu.msg_seq`) counts every message, `FW_SCATTER` included;
/// the sequence is its low four bits, and zero is skipped (an event with
/// sequence 0 is unsolicited). Returns the new counter and the sequence,
/// which is always in `1..=15`.
#[must_use]
pub const fn next_seq(counter: u32) -> (u32, u8) {
    let c = counter.wrapping_add(1);
    let seq = (c & 0xf) as u8;
    if seq != 0 {
        return (c, seq);
    }
    let c = c.wrapping_add(1);
    (c, (c & 0xf) as u8)
}

// ---------------------------------------------------------------------
// The command descriptor
// ---------------------------------------------------------------------

/// `MT_TXD_SIZE`: the hardware TXD (eight dwords) both descriptors start
/// with.
pub const MT_TXD_SIZE: usize = 32;
/// `sizeof(struct mt76_connac2_mcu_txd)`.
pub const MCU_TXD_LEN: usize = 64;
/// `sizeof(struct mt76_connac2_mcu_uni_txd)`.
pub const UNI_TXD_LEN: usize = 48;
/// `MCU_PKT_ID`: "cmd packet by long format".
pub const MCU_PKT_ID: u8 = 0xa0;
/// `MT_TX_TYPE_CMD` (`MT_TXD0_PKT_FMT`).
pub const MT_TX_TYPE_CMD: u32 = 2;
/// `MT_TX_MCU_PORT_RX_Q0` (`MT_TXD0_Q_IDX`).
pub const MT_TX_MCU_PORT_RX_Q0: u32 = 0x20;
/// `MT_TX_PORT_IDX_MCU`.
pub const MT_TX_PORT_IDX_MCU: u32 = 1;
/// `MT_HDR_FORMAT_CMD` (`MT_TXD1_HDR_FORMAT`).
pub const MT_HDR_FORMAT_CMD: u32 = 1;
/// `MT_TXD1_LONG_FORMAT`.
pub const MT_TXD1_LONG_FORMAT: u32 = 1 << 31;
/// `MCU_PQ_ID(p, q)`.
#[must_use]
pub const fn mcu_pq_id(port: u32, queue: u32) -> u16 {
    ((port << 15) | (queue << 10)) as u16
}

/// `MCU_Q_QUERY` .. `MCU_Q_NA`: the legacy descriptor's `set_query`.
pub mod set_query {
    /// `MCU_Q_QUERY`.
    pub const QUERY: u8 = 0;
    /// `MCU_Q_SET`.
    pub const SET: u8 = 1;
    /// `MCU_Q_NA`.
    pub const NA: u8 = 3;
}

/// `MCU_S2D_*`: command source and destination.
pub mod s2d {
    /// `MCU_S2D_H2N`: host to WM.
    pub const H2N: u8 = 0;
    /// `MCU_S2D_C2N`: WA to WM.
    pub const C2N: u8 = 1;
    /// `MCU_S2D_H2C`: host to WA.
    pub const H2C: u8 = 2;
    /// `MCU_S2D_H2CN`: host to WA and WM.
    pub const H2CN: u8 = 3;
}

/// `MCU_CMD_UNI_EXT_ACK`: `ACK | UNI | SET`, the unified descriptor's
/// `option` Linux always sends.
pub const MCU_CMD_UNI_EXT_ACK: u8 = 0b111;

/// `MT_TXD0_TX_BYTES` holds 16 bits: the largest message, descriptor
/// included.
pub const MAX_MESSAGE: usize = 0xffff;

/// How long the descriptor for `cmd` is: none for `FW_SCATTER`,
/// [`UNI_TXD_LEN`] for a unified command, [`MCU_TXD_LEN`] otherwise.
#[must_use]
pub const fn txd_len(cmd: Cmd) -> usize {
    if cmd.is_scatter() {
        0
    } else if cmd.is_uni() {
        UNI_TXD_LEN
    } else {
        MCU_TXD_LEN
    }
}

/// `MCU_CMD_UNI_QUERY_ACK`: `ACK | UNI`, connac3's option for a unified
/// query.
pub const MCU_CMD_UNI_QUERY_ACK: u8 = 0b011;
/// `MCU_CMD_ACK`.
pub const MCU_CMD_ACK: u8 = 0b001;

/// The command descriptor and event header generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Framing {
    /// `mt76_connac2_mcu_fill_message()` and `struct mt76_connac2_mcu_rxd`
    /// (36 bytes): MT7921 family, MT7915 family.
    Connac2,
    /// `mt7925_mcu_fill_message()` (no `MT_TXD1_LONG_FORMAT`; a unified
    /// query asks `MCU_CMD_UNI_QUERY_ACK`; `HIF_CTRL` and `CHIP_CONFIG`
    /// ask no ACK) and `struct mt7925_mcu_rxd` (eight hardware dwords, 44
    /// bytes).
    Connac3,
}

impl Framing {
    /// The event header's length.
    #[must_use]
    pub const fn rxd_len(self) -> usize {
        match self {
            Self::Connac2 => RXD_LEN,
            Self::Connac3 => RXD3_LEN,
        }
    }
    /// Where the header's `len` field is (the dwords before it are the
    /// hardware's).
    const fn hw_len(self) -> usize {
        match self {
            Self::Connac2 => 24,
            Self::Connac3 => 32,
        }
    }
}

/// `mt76_connac2_mcu_fill_message()`: [`encode_txd_for`] with connac2
/// framing.
pub fn encode_txd(cmd: Cmd, seq: u8, payload_len: usize, out: &mut [u8]) -> usize {
    encode_txd_for(Framing::Connac2, cmd, seq, payload_len, out)
}

/// `mt76_connac2_mcu_fill_message()` / `mt7925_mcu_fill_message()`: write
/// the descriptor for `cmd` with sequence `seq`, ahead of a
/// `payload_len`-byte payload, into `out[..txd_len(cmd)]`. Returns the
/// descriptor length. `out` must hold it, and `txd_len(cmd) +
/// payload_len` must fit [`MAX_MESSAGE`] (the caller checks both; the
/// encoder truncates the length fields).
pub fn encode_txd_for(
    framing: Framing,
    cmd: Cmd,
    seq: u8,
    payload_len: usize,
    out: &mut [u8],
) -> usize {
    let n = txd_len(cmd);
    if n == 0 {
        return 0;
    }
    let out = &mut out[..n];
    out.fill(0);
    let total = (n + payload_len) as u32;
    let txd0 = (total & 0xffff) | (MT_TX_TYPE_CMD << 23) | (MT_TX_MCU_PORT_RX_Q0 << 25);
    let long = match framing {
        Framing::Connac2 => MT_TXD1_LONG_FORMAT,
        Framing::Connac3 => 0,
    };
    let txd1 = long | (MT_HDR_FORMAT_CMD << 16);
    out[0..4].copy_from_slice(&txd0.to_le_bytes());
    out[4..8].copy_from_slice(&txd1.to_le_bytes());
    let len = ((total as usize - MT_TXD_SIZE) as u16).to_le_bytes();
    out[32..34].copy_from_slice(&len);
    if cmd.is_uni() {
        out[34..36].copy_from_slice(&u16::from(cmd.id()).to_le_bytes());
        out[37] = MCU_PKT_ID;
        out[39] = seq;
        out[42] = s2d::H2N;
        out[43] = match framing {
            Framing::Connac2 => MCU_CMD_UNI_EXT_ACK,
            Framing::Connac3 => {
                let o = if cmd.is_query() {
                    MCU_CMD_UNI_QUERY_ACK
                } else {
                    MCU_CMD_UNI_EXT_ACK
                };
                if cmd.0 == Cmd::UNI_HIF_CTRL.0 || cmd.0 == Cmd::UNI_CHIP_CONFIG.0 {
                    o & !MCU_CMD_ACK
                } else {
                    o
                }
            }
        };
        return n;
    }
    out[34..36].copy_from_slice(&mcu_pq_id(MT_TX_PORT_IDX_MCU, MT_TX_MCU_PORT_RX_Q0).to_le_bytes());
    out[36] = cmd.id();
    out[37] = MCU_PKT_ID;
    let ext = cmd.ext_id();
    out[38] = if ext != 0 || cmd.is_ce() {
        if cmd.is_query() {
            set_query::QUERY
        } else {
            set_query::SET
        }
    } else {
        set_query::NA
    };
    out[39] = seq;
    out[41] = ext;
    out[42] = if cmd.is_wa() { s2d::H2C } else { s2d::H2N };
    out[43] = u8::from(ext != 0);
    n
}

/// A command descriptor read back (what the firmware, or a trace reader,
/// sees).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Txd {
    /// `MT_TXD0_TX_BYTES`: the whole message, descriptor included.
    pub tx_bytes: u16,
    /// `MT_TXD0_PKT_FMT`.
    pub pkt_fmt: u8,
    /// `MT_TXD0_Q_IDX`.
    pub q_idx: u8,
    /// `len`: the message without the hardware TXD.
    pub len: u16,
    /// A unified descriptor (`pkt_type` at the same place, the command id
    /// a 16-bit field)?
    pub uni: bool,
    /// The command id.
    pub cid: u16,
    /// `ext_cid` (legacy only).
    pub ext_cid: u8,
    /// `set_query` (legacy) or zero.
    pub set_query: u8,
    /// `seq`.
    pub seq: u8,
    /// `s2d_index`.
    pub s2d: u8,
    /// `option` (unified) or `ext_cid_ack` (legacy).
    pub option: u8,
    /// `pkt_type`: [`MCU_PKT_ID`].
    pub pkt_type: u8,
    /// `MT_TXD1_LONG_FORMAT` (connac2 sets it, connac3 does not).
    pub long_format: bool,
}

impl Txd {
    /// Decode a descriptor. A unified one is told apart by `pq_id`: Linux
    /// writes `MCU_PQ_ID(MCU, RX_Q0)` (0x8000) there in a legacy
    /// descriptor and the 16-bit command id in a unified one, and no
    /// unified command id reaches 0x8000. `None` when `b` is shorter than
    /// the descriptor it starts.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() < UNI_TXD_LEN {
            return None;
        }
        let le32 = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let le16 = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
        let txd0 = le32(0);
        let word = le16(34);
        let uni = word != mcu_pq_id(MT_TX_PORT_IDX_MCU, MT_TX_MCU_PORT_RX_Q0);
        if !uni && b.len() < MCU_TXD_LEN {
            return None;
        }
        Some(Self {
            tx_bytes: txd0 as u16,
            pkt_fmt: ((txd0 >> 23) & 0x3) as u8,
            q_idx: (txd0 >> 25) as u8,
            len: le16(32),
            uni,
            cid: if uni { word } else { u16::from(b[36]) },
            ext_cid: if uni { 0 } else { b[41] },
            set_query: if uni { 0 } else { b[38] },
            seq: b[39],
            s2d: b[42],
            option: b[43],
            pkt_type: b[37],
            long_format: le32(4) & MT_TXD1_LONG_FORMAT != 0,
        })
    }

    /// The descriptor's length.
    #[must_use]
    pub const fn header_len(&self) -> usize {
        if self.uni { UNI_TXD_LEN } else { MCU_TXD_LEN }
    }
}

// ---------------------------------------------------------------------
// The event header
// ---------------------------------------------------------------------

/// `sizeof(struct mt76_connac2_mcu_rxd)`.
pub const RXD_LEN: usize = 36;
/// `sizeof(struct mt7925_mcu_rxd)`: eight hardware dwords, then the same
/// fields.
pub const RXD3_LEN: usize = 44;
/// Where a legacy event's payload starts: Linux reads the status of
/// `PATCH_SEM_CONTROL` and `PATCH_FINISH_REQ` at `sizeof(*rxd) - 4`.
pub const LEGACY_EVENT_HDR: usize = RXD_LEN - 4;

/// `enum rx_pkt_type` (`mt76_connac.h`): `MT_RXD0_PKT_TYPE` values.
pub mod pkt_type {
    /// `PKT_TYPE_TXS`.
    pub const TXS: u8 = 0;
    /// `PKT_TYPE_NORMAL`: a received frame.
    pub const NORMAL: u8 = 2;
    /// `PKT_TYPE_TXRX_NOTIFY`: transmit-free notification.
    pub const TXRX_NOTIFY: u8 = 6;
    /// `PKT_TYPE_RX_EVENT`: an MCU event.
    pub const RX_EVENT: u8 = 7;
    /// `PKT_TYPE_NORMAL_MCU`.
    pub const NORMAL_MCU: u8 = 8;
}

/// MCU event ids Linux dispatches on (`mt76_connac_mcu.h` "event table").
pub mod eid {
    /// `MCU_EVENT_GENERIC` / `TARGET_ADDRESS_LEN` / `FW_START`.
    pub const GENERIC: u8 = 0x01;
    /// `MCU_EVENT_ACCESS_REG`.
    pub const ACCESS_REG: u8 = 0x02;
    /// `MCU_EVENT_MT_PATCH_SEM`.
    pub const PATCH_SEM: u8 = 0x04;
    /// `MCU_EVENT_REG_ACCESS`.
    pub const REG_ACCESS: u8 = 0x05;
    /// Event 0x6, which `mt7921_mcu_rx_event()` always treats as a response.
    pub const RESPONSE_6: u8 = 0x06;
    /// `MCU_EVENT_LP_INFO`.
    pub const LP_INFO: u8 = 0x07;
    /// `MCU_EVENT_SCAN_DONE`.
    pub const SCAN_DONE: u8 = 0x0d;
    /// `MCU_EVENT_TX_DONE`.
    pub const TX_DONE: u8 = 0x0f;
    /// `MCU_EVENT_BSS_BEACON_LOSS`.
    pub const BSS_BEACON_LOSS: u8 = 0x13;
    /// `MCU_EVENT_SCHED_SCAN_DONE`.
    pub const SCHED_SCAN_DONE: u8 = 0x23;
    /// `MCU_EVENT_DBG_MSG`.
    pub const DBG_MSG: u8 = 0x27;
    /// `MCU_EVENT_RSSI_NOTIFY`.
    pub const RSSI_NOTIFY: u8 = 0x96;
    /// `MCU_EVENT_EXT`.
    pub const EXT: u8 = 0xed;
    /// `MCU_EVENT_RESTART_DL`.
    pub const RESTART_DL: u8 = 0xef;
    /// `MCU_EVENT_COREDUMP`: a fragment of a firmware core dump.
    pub const COREDUMP: u8 = 0xf0;
}

/// Extended event ids (`mt76_connac_mcu.h` "ext event table").
pub mod ext_eid {
    /// `MCU_EXT_EVENT_PS_SYNC`.
    pub const PS_SYNC: u8 = 0x05;
    /// `MCU_EXT_EVENT_FW_LOG_2_HOST`.
    pub const FW_LOG_2_HOST: u8 = 0x13;
    /// `MCU_EXT_EVENT_THERMAL_PROTECT`.
    pub const THERMAL_PROTECT: u8 = 0x22;
    /// `MCU_EXT_EVENT_BCC_NOTIFY`.
    pub const BCC_NOTIFY: u8 = 0x75;
    /// `MCU_EXT_EVENT_ASSERT_DUMP`.
    pub const ASSERT_DUMP: u8 = 0x23;
    /// `MCU_EXT_EVENT_WA_TX_STAT`.
    pub const WA_TX_STAT: u8 = 0x74;
    /// `MCU_EXT_EVENT_RATE_REPORT` (`mt7921/mcu.h`).
    pub const RATE_REPORT: u8 = 0x87;
}

/// `MCU_UNI_CMD_UNSOLICITED_EVENT`: an unsolicited unified event.
pub const MCU_UNI_CMD_UNSOLICITED_EVENT: u8 = 1 << 2;

/// An event header (`struct mt76_connac2_mcu_rxd`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rxd {
    /// `MT_RXD0_LENGTH`: the event's length as the hardware wrote it.
    pub rx_len: u16,
    /// `MT_RXD0_PKT_FLAG`.
    pub pkt_flag: u8,
    /// `MT_RXD0_PKT_TYPE` ([`pkt_type`]).
    pub pkt_type: u8,
    /// `len`.
    pub len: u16,
    /// `pkt_type_id`.
    pub pkt_type_id: u16,
    /// `eid` ([`eid`]).
    pub eid: u8,
    /// `seq`: the command's sequence, or 0 for an unsolicited event.
    pub seq: u8,
    /// `option`.
    pub option: u8,
    /// `ext_eid` ([`ext_eid`]).
    pub ext_eid: u8,
    /// `s2d_index`.
    pub s2d: u8,
}

impl Rxd {
    /// Decode a connac2 header; `None` when `b` is shorter than [`RXD_LEN`].
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        Self::decode_for(Framing::Connac2, b)
    }

    /// Decode a header of `framing`; `None` when `b` is shorter than it.
    #[must_use]
    pub fn decode_for(framing: Framing, b: &[u8]) -> Option<Self> {
        if b.len() < framing.rxd_len() {
            return None;
        }
        let h = framing.hw_len();
        let rxd0 = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        Some(Self {
            rx_len: rxd0 as u16,
            pkt_flag: ((rxd0 >> 16) & 0xf) as u8,
            pkt_type: (rxd0 >> 27) as u8,
            len: u16::from_le_bytes([b[h], b[h + 1]]),
            pkt_type_id: u16::from_le_bytes([b[h + 2], b[h + 3]]),
            eid: b[h + 4],
            seq: b[h + 5],
            option: b[h + 6],
            ext_eid: b[h + 8],
            s2d: b[h + 11],
        })
    }

    /// Encode a connac2 header (what a firmware, or the model, writes).
    /// Fields Linux never reads are zero.
    pub fn encode(&self, out: &mut [u8; RXD_LEN]) {
        self.encode_for(Framing::Connac2, out);
    }

    /// Encode a header of `framing` into `out[..framing.rxd_len()]`.
    pub fn encode_for(&self, framing: Framing, out: &mut [u8]) {
        let h = framing.hw_len();
        let out = &mut out[..framing.rxd_len()];
        out.fill(0);
        let rxd0 = u32::from(self.rx_len)
            | (u32::from(self.pkt_flag & 0xf) << 16)
            | (u32::from(self.pkt_type & 0x1f) << 27);
        out[0..4].copy_from_slice(&rxd0.to_le_bytes());
        out[h..h + 2].copy_from_slice(&self.len.to_le_bytes());
        out[h + 2..h + 4].copy_from_slice(&self.pkt_type_id.to_le_bytes());
        out[h + 4] = self.eid;
        out[h + 5] = self.seq;
        out[h + 6] = self.option;
        out[h + 8] = self.ext_eid;
        out[h + 11] = self.s2d;
    }
}

/// What an event on an MCU ring is to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// A candidate answer to the command in flight (`mt76_mcu_rx_event()`:
    /// queued for the waiter, which compares the sequence).
    Response,
    /// A firmware core dump fragment (`MCU_EVENT_COREDUMP`,
    /// `MCU_UNI_EVENT_COREDUMP`): the firmware asserted.
    Coredump,
    /// News the firmware sends on its own (scan done, beacon loss, a debug
    /// message, ..): the MAC layer's.
    Unsolicited,
    /// Not an MCU event at all (`PKT_TYPE` other than `RX_EVENT`: a
    /// transmit-free notification or a transmit status on the same ring).
    Packet,
}

/// `MCU_UNI_EVENT_COREDUMP`.
pub const MCU_UNI_EVENT_COREDUMP: u8 = 0x0a;

/// The `rx_skb` + `mcu_rx_event` dispatch of each family: classify the
/// event with header `rxd`.
///
/// * MT7921 (`mt7921_queue_rx_skb()`, `mt7921_mcu_rx_event()`): event id
///   tables, `MCU_EVENT_COREDUMP`, sequence 0 unsolicited.
/// * MT7915 (`mt7915_queue_rx_skb()`, `mt7915_mcu_rx_event()`): the
///   extended ids of thermal protection, firmware log, assert dump, PS
///   sync and BCC, or sequence 0, are unsolicited, except the WA's
///   transmit statistics (`MCU_EXT_EVENT_WA_TX_STAT`); no core dump event.
/// * MT7925 (`mt7925_queue_rx_skb()`, `mt7925_mcu_rx_event()`): only the
///   `UNSOLICITED` option marks news (`MCU_UNI_EVENT_COREDUMP` among it);
///   everything else is queued as a response.
#[must_use]
pub const fn classify(parse: Parse, rxd: &Rxd) -> Class {
    match parse {
        Parse::Mt7921 => classify_mt7921(rxd),
        Parse::Mt7915 => {
            if rxd.pkt_type != pkt_type::RX_EVENT {
                return Class::Packet;
            }
            let wa_tx_stat = rxd.eid == MCU_CMD_EXT_CID && rxd.ext_eid == ext_eid::WA_TX_STAT;
            let news = matches!(
                rxd.ext_eid,
                ext_eid::THERMAL_PROTECT
                    | ext_eid::FW_LOG_2_HOST
                    | ext_eid::ASSERT_DUMP
                    | ext_eid::PS_SYNC
                    | ext_eid::BCC_NOTIFY
            ) || rxd.seq == 0;
            if news && !wa_tx_stat {
                Class::Unsolicited
            } else {
                Class::Response
            }
        }
        Parse::Mt7925 | Parse::Mt7928 => {
            if rxd.pkt_type != pkt_type::RX_EVENT || rxd.pkt_flag == 0x1 {
                return Class::Packet;
            }
            if rxd.option & MCU_UNI_CMD_UNSOLICITED_EVENT != 0 {
                if rxd.eid == MCU_UNI_EVENT_COREDUMP {
                    return Class::Coredump;
                }
                return Class::Unsolicited;
            }
            Class::Response
        }
    }
}

const fn classify_mt7921(rxd: &Rxd) -> Class {
    if rxd.pkt_type != pkt_type::RX_EVENT || rxd.pkt_flag == 0x1 {
        return Class::Packet;
    }
    if rxd.option & MCU_UNI_CMD_UNSOLICITED_EVENT != 0 {
        return Class::Unsolicited;
    }
    if rxd.eid == eid::RESPONSE_6 {
        return Class::Response;
    }
    if rxd.eid == eid::COREDUMP {
        return Class::Coredump;
    }
    if rxd.ext_eid == ext_eid::RATE_REPORT
        || matches!(
            rxd.eid,
            eid::BSS_BEACON_LOSS
                | eid::SCHED_SCAN_DONE
                | eid::RSSI_NOTIFY
                | eid::SCAN_DONE
                | eid::TX_DONE
                | eid::DBG_MSG
                | eid::LP_INFO
        )
        || rxd.seq == 0
    {
        return Class::Unsolicited;
    }
    Class::Response
}

/// How a chip family frames, classifies and parses its MCU traffic
/// (`mcu_skb_prepare_msg`, `rx_skb`, `mcu_parse_response`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parse {
    /// `mt7921_mcu_parse_response()` (connac2 framing).
    Mt7921,
    /// `mt7915_mcu_parse_response()` (connac2 framing).
    Mt7915,
    /// `mt7925_mcu_parse_response()` (connac3 framing).
    Mt7925,
    /// `mt7925_mcu_parse_response()` on an MT7928: the CBMCU patch's
    /// semaphore and finish answers are taken whatever their sequence and
    /// read as a status byte.
    Mt7928,
}

impl Parse {
    /// The framing this family's firmware speaks.
    #[must_use]
    pub const fn framing(self) -> Framing {
        match self {
            Self::Mt7921 | Self::Mt7915 => Framing::Connac2,
            Self::Mt7925 | Self::Mt7928 => Framing::Connac3,
        }
    }
}

/// What a response means for the command `cmd` waiting with `seq`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// Not this command's (`-EAGAIN`): another sequence, or a unified
    /// event for another command id. Linux drops it and keeps waiting.
    NotOurs,
    /// The answer, with the value Linux's parser returns (the status byte
    /// of `PATCH_SEM_CONTROL`, a register value, a unified status, or 0).
    Value(u32),
}

/// The unified commands whose answer `mt7921_mcu_parse_response()` reads
/// as a `struct mt76_connac_mcu_uni_event` (`DEV_INFO_UPDATE`,
/// `BSS_INFO_UPDATE`, `STA_REC_UPDATE`, `SUSPEND`, `OFFLOAD`, `HIF_CTRL`).
const UNI_STATUS_CMDS: [u8; 6] = [0x01, 0x02, 0x03, 0x05, 0x06, 0x07];
/// The same for `mt7925_mcu_parse_response()` (`DEV_INFO_UPDATE`,
/// `BSS_INFO_UPDATE`, `STA_REC_UPDATE`, `OFFLOAD`, `SUSPEND`, `NAN`).
const UNI3_STATUS_CMDS: [u8; 6] = [0x01, 0x02, 0x03, 0x06, 0x05, 0x56];

/// `mcu_parse_response()`: is `event` (header `rxd`, the whole event in
/// `event`) the answer to `cmd` sent with `seq`, and what value does it
/// carry? Short events read missing bytes as zero.
#[must_use]
pub fn answer(parse: Parse, cmd: Cmd, seq: u8, rxd: &Rxd, event: &[u8]) -> Answer {
    let byte = |o: usize| event.get(o).copied().unwrap_or(0);
    let le32 = |o: usize| u32::from_le_bytes([byte(o), byte(o + 1), byte(o + 2), byte(o + 3)]);
    let wa_tx_stat = rxd.eid == MCU_CMD_EXT_CID && rxd.ext_eid == ext_eid::WA_TX_STAT;
    let hdr = parse.framing().rxd_len();
    match parse {
        Parse::Mt7921 => {
            if rxd.seq != seq {
                return Answer::NotOurs;
            }
            if cmd == Cmd::PATCH_SEM_CONTROL || cmd == Cmd::PATCH_FINISH_REQ {
                Answer::Value(u32::from(byte(hdr - 4)))
            } else if cmd == Cmd::THERMAL_CTRL || cmd == Cmd::REG_READ {
                Answer::Value(le32(hdr + 4))
            } else if cmd.is_uni()
                && !cmd.is_query()
                && cmd.ext_id() == 0
                && contains(&UNI_STATUS_CMDS, cmd.id())
            {
                if byte(hdr) != cmd.id() {
                    return Answer::NotOurs;
                }
                Answer::Value(le32(hdr + 4))
            } else {
                Answer::Value(0)
            }
        }
        Parse::Mt7915 => {
            if rxd.seq != seq && !wa_tx_stat {
                return Answer::NotOurs;
            }
            if cmd == Cmd::PATCH_SEM_CONTROL {
                Answer::Value(u32::from(byte(hdr - 4)))
            } else if cmd == Cmd::THERMAL_CTRL {
                Answer::Value(le32(hdr + 4))
            } else {
                Answer::Value(0)
            }
        }
        Parse::Mt7928
            if cmd.0 == Cmd::CB_PATCH_SEM_CONTROL.0 || cmd.0 == Cmd::CB_PATCH_FINISH_REQ.0 =>
        {
            // "is_mt7928() && cmd != CB_PATCH_SEM_CONTROL && cmd !=
            // CB_PATCH_FINISH_REQ" is what -EAGAINs a stray sequence.
            Answer::Value(u32::from(byte(hdr - 4)))
        }
        Parse::Mt7925 | Parse::Mt7928 => {
            if rxd.seq != seq {
                return Answer::NotOurs;
            }
            if cmd == Cmd::PATCH_SEM_CONTROL || cmd == Cmd::PATCH_FINISH_REQ {
                Answer::Value(u32::from(byte(hdr - 4)))
            } else if cmd.0 == Cmd::uni(cmd.id()).0 && contains(&UNI3_STATUS_CMDS, cmd.id()) {
                if byte(hdr) != cmd.id() {
                    return Answer::NotOurs;
                }
                Answer::Value(le32(hdr + 4))
            } else {
                Answer::Value(0)
            }
        }
    }
}

const fn contains(set: &[u8], v: u8) -> bool {
    let mut i = 0;
    while i < set.len() {
        if set[i] == v {
            return true;
        }
        i += 1;
    }
    false
}

/// Patch semaphore answers (`PATCH_NOT_DL_SEM_FAIL` ..).
pub mod sem {
    /// `PATCH_SEM_RELEASE`: the request to release.
    pub const RELEASE: u32 = 0;
    /// `PATCH_SEM_GET`: the request to take.
    pub const GET: u32 = 1;
    /// `PATCH_NOT_DL_SEM_FAIL`.
    pub const NOT_DL_SEM_FAIL: u8 = 0;
    /// `PATCH_IS_DL`: the patch is already applied.
    pub const IS_DL: u8 = 1;
    /// `PATCH_NOT_DL_SEM_SUCCESS`: download it.
    pub const NOT_DL_SEM_SUCCESS: u8 = 2;
    /// `PATCH_REL_SEM_SUCCESS`.
    pub const REL_SEM_SUCCESS: u8 = 3;
}

/// CBMCU patch semaphore answers (`CB_PATCH_GET_SEM_NEED_PATCH` ..; MT7928).
pub mod cb_sem {
    /// `CB_PATCH_GET_SEM_NEED_PATCH`: download it.
    pub const GET_SEM_NEED_PATCH: u8 = 0;
    /// `CB_PATCH_IS_DL`: already applied.
    pub const IS_DL: u8 = 1;
    /// `CB_PATCH_NO_SEM_NEED_PATCH`.
    pub const NO_SEM_NEED_PATCH: u8 = 2;
    /// `CB_PATCH_REL_SEM_SUCCESS`.
    pub const REL_SEM_SUCCESS: u8 = 3;
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn command_encodings_match_linux_macros() {
        assert_eq!(Cmd::FW_SCATTER.0, 0xee);
        assert_eq!(Cmd::THERMAL_CTRL.0, 0x2ced);
        assert_eq!(Cmd::REG_READ.0, (1 << 18) | (1 << 16) | 0xc0);
        assert_eq!(Cmd::uni(0x01).0, (1 << 17) | 1);
        assert_eq!(Cmd::ext(0x13).wa().0, (1 << 19) | 0x13ed);
        assert_eq!(mcu_pq_id(1, 0x20), 0x8000);
    }

    #[test]
    fn sequence_skips_zero() {
        assert_eq!(next_seq(0), (1, 1));
        assert_eq!(next_seq(14), (15, 15));
        assert_eq!(next_seq(15), (17, 1));
        assert_eq!(next_seq(u32::MAX), (1, 1));
    }

    #[test]
    fn legacy_descriptor_layout() {
        let mut b = [0xaau8; 64];
        let n = encode_txd(Cmd::PATCH_SEM_CONTROL, 5, 4, &mut b);
        assert_eq!(n, 64);
        // txd0: 68 bytes, PKT_FMT CMD, Q_IDX 0x20.
        assert_eq!(
            u32::from_le_bytes(b[0..4].try_into().unwrap()),
            0x44 | (2 << 23) | (0x20 << 25)
        );
        assert_eq!(
            u32::from_le_bytes(b[4..8].try_into().unwrap()),
            (1 << 31) | (1 << 16)
        );
        assert_eq!(&b[32..34], &36u16.to_le_bytes());
        assert_eq!(&b[34..36], &0x8000u16.to_le_bytes());
        assert_eq!((b[36], b[37], b[38], b[39]), (0x10, 0xa0, set_query::NA, 5));
        assert_eq!((b[41], b[42], b[43]), (0, s2d::H2N, 0));
        assert!(b[44..].iter().all(|&x| x == 0));
        let t = Txd::decode(&b).unwrap();
        assert!(!t.uni);
        assert_eq!((t.cid, t.seq, t.len), (0x10, 5, 36));
    }

    #[test]
    fn ext_and_ce_set_query() {
        let mut b = [0u8; 64];
        encode_txd(Cmd::THERMAL_CTRL, 1, 0, &mut b);
        assert_eq!(
            (b[36], b[38], b[41], b[43]),
            (0xed, set_query::SET, 0x2c, 1)
        );
        encode_txd(Cmd::REG_READ, 1, 8, &mut b);
        assert_eq!((b[36], b[38], b[41], b[43]), (0xc0, set_query::QUERY, 0, 0));
        encode_txd(Cmd::ext(0x13).wa(), 1, 0, &mut b);
        assert_eq!(b[42], s2d::H2C);
    }

    #[test]
    fn uni_descriptor_layout() {
        let mut b = [0u8; 48];
        assert_eq!(encode_txd(Cmd::uni(0x07), 9, 10, &mut b), 48);
        assert_eq!(&b[32..34], &26u16.to_le_bytes());
        assert_eq!(&b[34..36], &7u16.to_le_bytes());
        assert_eq!((b[37], b[39], b[42], b[43]), (0xa0, 9, 0, 7));
        let t = Txd::decode(&b).unwrap();
        assert!(t.uni);
        assert_eq!((t.cid, t.seq), (7, 9));
    }

    #[test]
    fn scatter_has_no_descriptor() {
        let mut b = [0u8; 4];
        assert_eq!(encode_txd(Cmd::FW_SCATTER, 3, 4096, &mut b), 0);
    }

    fn rxd(eid: u8, seq: u8) -> Rxd {
        Rxd {
            rx_len: 40,
            pkt_flag: 0,
            pkt_type: pkt_type::RX_EVENT,
            len: 16,
            pkt_type_id: 0,
            eid,
            seq,
            option: 0,
            ext_eid: 0,
            s2d: 0,
        }
    }

    #[test]
    fn classification_follows_mt7921_mcu_rx_event() {
        assert_eq!(
            classify(Parse::Mt7921, &rxd(eid::GENERIC, 3)),
            Class::Response
        );
        assert_eq!(
            classify(Parse::Mt7921, &rxd(eid::GENERIC, 0)),
            Class::Unsolicited
        );
        assert_eq!(
            classify(Parse::Mt7921, &rxd(eid::RESPONSE_6, 0)),
            Class::Response
        );
        assert_eq!(
            classify(Parse::Mt7921, &rxd(eid::COREDUMP, 0)),
            Class::Coredump
        );
        assert_eq!(
            classify(Parse::Mt7921, &rxd(eid::SCAN_DONE, 4)),
            Class::Unsolicited
        );
        let mut r = rxd(eid::GENERIC, 3);
        r.option = MCU_UNI_CMD_UNSOLICITED_EVENT;
        assert_eq!(classify(Parse::Mt7921, &r), Class::Unsolicited);
        r = rxd(eid::GENERIC, 3);
        r.pkt_type = pkt_type::TXRX_NOTIFY;
        assert_eq!(classify(Parse::Mt7921, &r), Class::Packet);
    }

    #[test]
    fn answers() {
        let mut ev = [0u8; 48];
        let r = rxd(eid::PATCH_SEM, 4);
        r.encode((&mut ev[..36]).try_into().unwrap());
        ev[32] = sem::NOT_DL_SEM_SUCCESS;
        assert_eq!(
            answer(Parse::Mt7921, Cmd::PATCH_SEM_CONTROL, 4, &r, &ev),
            Answer::Value(2)
        );
        assert_eq!(
            answer(Parse::Mt7921, Cmd::PATCH_SEM_CONTROL, 5, &r, &ev),
            Answer::NotOurs
        );
        ev[40..44].copy_from_slice(&0x1234u32.to_le_bytes());
        assert_eq!(
            answer(Parse::Mt7921, Cmd::REG_READ, 4, &r, &ev),
            Answer::Value(0x1234)
        );
        // A unified status for another command id is not ours.
        ev[36] = 0x02;
        assert_eq!(
            answer(Parse::Mt7921, Cmd::uni(0x07), 4, &r, &ev),
            Answer::NotOurs
        );
        ev[36] = 0x07;
        assert_eq!(
            answer(Parse::Mt7921, Cmd::uni(0x07), 4, &r, &ev),
            Answer::Value(0x1234)
        );
        // MT7915 does not read PATCH_FINISH's status.
        assert_eq!(
            answer(Parse::Mt7915, Cmd::PATCH_FINISH_REQ, 4, &r, &ev),
            Answer::Value(0)
        );
    }

    #[test]
    fn connac3_descriptor() {
        let mut b = [0u8; 64];
        encode_txd_for(Framing::Connac3, Cmd::uni(0x07), 2, 4, &mut b);
        let t = Txd::decode(&b).unwrap();
        assert!(t.uni && !t.long_format);
        // HIF_CTRL asks no ACK.
        assert_eq!(t.option, MCU_CMD_UNI_EXT_ACK & !MCU_CMD_ACK);
        encode_txd_for(Framing::Connac3, Cmd::uni(0x43).query(), 2, 4, &mut b);
        assert_eq!(Txd::decode(&b).unwrap().option, MCU_CMD_UNI_QUERY_ACK);
        encode_txd_for(Framing::Connac3, Cmd::uni(0x01), 2, 4, &mut b);
        assert_eq!(Txd::decode(&b).unwrap().option, MCU_CMD_UNI_EXT_ACK);
        // Legacy commands are framed alike apart from the long format.
        let mut c2 = [0u8; 64];
        encode_txd(Cmd::PATCH_SEM_CONTROL, 5, 4, &mut c2);
        encode_txd_for(Framing::Connac3, Cmd::PATCH_SEM_CONTROL, 5, 4, &mut b);
        assert!(Txd::decode(&c2).unwrap().long_format);
        assert_eq!(&b[8..], &c2[8..]);
        assert_eq!(b[7] & 0x80, 0);
    }

    #[test]
    fn mt7928_takes_cb_patch_answers_whatever_their_sequence() {
        let r = rxd(eid::PATCH_SEM, 9);
        let mut b = [0u8; 52];
        r.encode_for(Framing::Connac3, &mut b);
        b[40] = cb_sem::IS_DL;
        // Sent with 3, answered with 9: taken, as Linux's MT7928 parser does.
        assert_eq!(
            answer(Parse::Mt7928, Cmd::CB_PATCH_SEM_CONTROL, 3, &r, &b),
            Answer::Value(u32::from(cb_sem::IS_DL))
        );
        assert_eq!(
            answer(Parse::Mt7928, Cmd::CB_PATCH_FINISH_REQ, 3, &r, &b),
            Answer::Value(1)
        );
        // Everything else still matches its sequence, MT7925's way.
        assert_eq!(
            answer(Parse::Mt7928, Cmd::CB_PATCH_START_REQ, 3, &r, &b),
            Answer::NotOurs
        );
        assert_eq!(
            answer(Parse::Mt7925, Cmd::CB_PATCH_SEM_CONTROL, 3, &r, &b),
            Answer::NotOurs
        );
        assert_eq!(Parse::Mt7928.framing(), Framing::Connac3);
    }

    #[test]
    fn connac3_events() {
        let mut r = rxd(MCU_UNI_EVENT_COREDUMP, 0);
        r.option = MCU_UNI_CMD_UNSOLICITED_EVENT;
        let mut b = [0u8; 52];
        r.encode_for(Framing::Connac3, &mut b);
        assert_eq!(b[36], MCU_UNI_EVENT_COREDUMP);
        assert_eq!(Rxd::decode_for(Framing::Connac3, &b), Some(r));
        assert_eq!(classify(Parse::Mt7925, &r), Class::Coredump);
        // Sequence 0 without the option is queued (and matches nothing).
        let r0 = rxd(eid::SCAN_DONE, 0);
        assert_eq!(classify(Parse::Mt7925, &r0), Class::Response);
        assert_eq!(
            answer(Parse::Mt7925, Cmd::uni(1), 3, &r0, &b),
            Answer::NotOurs
        );
        // A unified status at 44.
        let r = rxd(eid::GENERIC, 3);
        r.encode_for(Framing::Connac3, &mut b);
        b[44] = 0x02;
        b[48..52].copy_from_slice(&7u32.to_le_bytes());
        assert_eq!(
            answer(Parse::Mt7925, Cmd::uni(0x02), 3, &r, &b),
            Answer::Value(7)
        );
        assert_eq!(
            answer(Parse::Mt7925, Cmd::uni(0x01), 3, &r, &b),
            Answer::NotOurs
        );
        b[40] = sem::IS_DL;
        assert_eq!(
            answer(Parse::Mt7925, Cmd::PATCH_SEM_CONTROL, 3, &r, &b),
            Answer::Value(1)
        );
    }

    #[test]
    fn mt7915_classification() {
        let mut r = rxd(eid::EXT, 3);
        assert_eq!(classify(Parse::Mt7915, &r), Class::Response);
        r.ext_eid = ext_eid::FW_LOG_2_HOST;
        assert_eq!(classify(Parse::Mt7915, &r), Class::Unsolicited);
        // WA transmit statistics are a response even without a sequence.
        r = rxd(MCU_CMD_EXT_CID, 0);
        r.ext_eid = ext_eid::WA_TX_STAT;
        assert_eq!(classify(Parse::Mt7915, &r), Class::Response);
        assert!(matches!(
            answer(Parse::Mt7915, Cmd::THERMAL_CTRL, 9, &r, &[]),
            Answer::Value(_)
        ));
        // No core dump event: MCU_EVENT_COREDUMP with a sequence answers.
        assert_eq!(
            classify(Parse::Mt7915, &rxd(eid::COREDUMP, 2)),
            Class::Response
        );
    }

    proptest! {
        #[test]
        fn seq_is_never_zero(c: u32) {
            let (n, s) = next_seq(c);
            prop_assert!((1..=15).contains(&s));
            prop_assert_eq!(u32::from(s), n & 0xf);
            prop_assert!(n.wrapping_sub(c) == 1 || n.wrapping_sub(c) == 2);
        }

        #[test]
        fn txd_round_trips(id: u8, ext: u8, flags in 0u32..32, seq in 1u8..16, len in 0usize..4000) {
            let cmd = Cmd(u32::from(id) | (u32::from(ext) << 8) | (flags << 16));
            prop_assume!(!cmd.is_scatter());
            // A unified command carries no extended id.
            let cmd = if cmd.is_uni() { Cmd(cmd.0 & !0xff00) } else { cmd };
            let mut b = [0u8; 64];
            let n = encode_txd(cmd, seq, len, &mut b);
            prop_assert_eq!(n, txd_len(cmd));
            let t = Txd::decode(&b[..n]).unwrap();
            prop_assert_eq!(t.uni, cmd.is_uni());
            prop_assert_eq!(usize::from(t.tx_bytes), n + len);
            prop_assert_eq!(usize::from(t.len), n + len - MT_TXD_SIZE);
            prop_assert_eq!(t.seq, seq);
            prop_assert_eq!(t.pkt_type, MCU_PKT_ID);
            prop_assert_eq!(t.pkt_fmt, 2);
            prop_assert_eq!(t.q_idx, 0x20);
            prop_assert_eq!(t.cid, u16::from(cmd.id()));
            if !cmd.is_uni() {
                prop_assert_eq!(t.ext_cid, cmd.ext_id());
                prop_assert_eq!(t.s2d, if cmd.is_wa() { s2d::H2C } else { s2d::H2N });
            }
        }

        #[test]
        fn rxd_round_trips(len: u16, flag in 0u8..16, ty in 0u8..32, l: u16, id: u16, e: u8, s: u8, o: u8, x: u8, d: u8) {
            let r = Rxd { rx_len: len, pkt_flag: flag, pkt_type: ty, len: l, pkt_type_id: id, eid: e, seq: s, option: o, ext_eid: x, s2d: d };
            let mut b = [0u8; RXD_LEN];
            r.encode(&mut b);
            prop_assert_eq!(Rxd::decode(&b), Some(r));
            let mut b3 = [0u8; RXD3_LEN];
            r.encode_for(Framing::Connac3, &mut b3);
            prop_assert_eq!(Rxd::decode_for(Framing::Connac3, &b3), Some(r));
        }

        #[test]
        fn decoders_never_panic(b in proptest::collection::vec(any::<u8>(), 0..80)) {
            let _ = Txd::decode(&b);
            if let Some(r) = Rxd::decode(&b) {
                let _ = classify(Parse::Mt7921, &r); let _ = classify(Parse::Mt7915, &r); let _ = classify(Parse::Mt7925, &r);
                let _ = answer(Parse::Mt7921, Cmd::uni(1), r.seq, &r, &b);
                let _ = answer(Parse::Mt7915, Cmd::PATCH_SEM_CONTROL, r.seq, &r, &b);
            }
        }
    }
}
