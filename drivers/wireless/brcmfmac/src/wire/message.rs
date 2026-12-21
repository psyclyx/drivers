//! Baseline message buffer ABI.
//! linux: `include/bcmmsgbuf.h`, `dhd_msgbuf.c` dhd_prot_alloc_ring_space,
//! dhd_prot_flow_ring_create, dhd_prot_txdata and dhd_prot_rxbufpost.
use crate::Features;
use hw::{BusAddr, ByteSource, Segment};

/// Message IDs from bcmmsgbuf.h.
pub mod kind {
    /// General device status.
    pub const GENERAL: u8 = 1;
    /// Per-ring status.
    pub const STATUS: u8 = 2;
    /// Create a TX flow ring.
    pub const CREATE: u8 = 3;
    /// Delete a flow after its last TX.
    pub const DELETE: u8 = 5;
    /// Flush parked frames.
    pub const FLUSH: u8 = 7;
    /// Control command with DMA input.
    pub const IOCTL: u8 = 9;
    /// Input DMA complete.
    pub const ACK: u8 = 10;
    /// Supply an output buffer.
    pub const RESPONSE: u8 = 11;
    /// Return an output buffer.
    pub const REPLY: u8 = 12;
    /// Supply an event buffer.
    pub const EVENT: u8 = 13;
    /// Asynchronous WLAN event.
    pub const NOTIFY: u8 = 14;
    /// Transmit one Ethernet frame.
    pub const TX: u8 = 15;
    /// Transmit completion.
    pub const TX_STATUS: u8 = 16;
    /// Supply a data buffer.
    pub const RX: u8 = 17;
    /// Received frame.
    pub const RX_DONE: u8 = 18;
    /// Resume a parked ring.
    pub const RESUME: u8 = 21;
    /// Park an idle ring.
    pub const SUSPEND: u8 = 23;
    /// In-band host mailbox.
    pub const H2D_MAILBOX: u8 = 35;
    /// In-band device mailbox.
    pub const D2H_MAILBOX: u8 = 36;
    /// Aggregated transmit completions for one flow.
    pub const TX_BATCH: u8 = 0x30;
    /// Two receive buffers in one H2D entry.
    pub const RX_PAIR: u8 = 0x31;
    /// Aggregated receive completions for one interface.
    pub const RX_BATCH: u8 = 0x32;
}

/// Reserved packet ID for the single outstanding ioctl.
pub const REQUEST_ID: u32 = 0xfffe;

/// Device-facing queue cursor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cursor {
    /// Next entry.
    pub index: u16,
    /// High bit marks the current traversal.
    pub phase: u8,
    /// Sequence modulo 253.
    pub epoch: u8,
}
impl Cursor {
    /// Position before any submission or completion.
    pub const FIRST: Self = Self {
        index: 0,
        phase: 0x80,
        epoch: 1,
    };
    /// Advance one entry. Use with a nonempty ring and valid position.
    #[must_use]
    pub const fn next(self, depth: u16) -> Self {
        let wrap = self.index >= depth.saturating_sub(1);
        Self {
            index: if wrap { 0 } else { self.index + 1 },
            phase: if wrap { self.phase ^ 0x80 } else { self.phase },
            epoch: if self.epoch >= 252 { 0 } else { self.epoch + 1 },
        }
    }
    /// Verify the trailing sequence or XOR before interpreting a
    /// completion. An early device index update leaves the slot pending.
    pub fn complete(self, features: Features, bytes: &[u8]) -> bool {
        if bytes.len() < 8 || !bytes.len().is_multiple_of(4) {
            return false;
        }
        if features.contains(Features::SEQUENCE) {
            return bytes[bytes.len() - 4..] == u32::from(self.epoch).to_le_bytes();
        }
        if features.contains(Features::XOR) {
            let mut lanes = [0u8; 4];
            for (i, &byte) in bytes.iter().enumerate() {
                lanes[i % 4] ^= byte;
            }
            return bytes[3] == self.epoch && lanes == [0; 4];
        }
        true
    }
}

/// Sender, receiver and traffic class used when establishing a flow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowKey {
    /// Firmware virtual interface.
    pub interface: u8,
    /// Traffic identifier.
    pub tid: u8,
    /// Destination address.
    pub destination: eth::MacAddr,
    /// Source address.
    pub source: eth::MacAddr,
}

/// Control request. Map and synchronize `input` before submission and
/// retain it through ACK. The response goes to a separately posted
/// buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// Firmware virtual interface.
    pub interface: u8,
    /// WLC command number.
    pub code: u32,
    /// Request bytes. May be empty.
    pub input: Segment,
    /// Maximum response length.
    pub output: u16,
}

/// One baseline submission. The host writes the prefix for the selected
/// ring's fixed item length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Submission(pub [u8; 48]);
impl Submission {
    /// Create an empty submission header.
    pub fn new(kind: u8, interface: u8, id: u32) -> Self {
        let mut out = Self([0; 48]);
        out.0[0] = kind;
        out.0[1] = interface;
        out.0[4..8].copy_from_slice(&id.to_le_bytes());
        out
    }
    /// Set the phase and sequence. Flow TX posts have no epoch.
    pub fn position(&mut self, cursor: Cursor) {
        self.0[2] = cursor.phase;
        self.0[3] = if self.0[0] == kind::TX {
            0
        } else {
            cursor.epoch
        };
    }
    /// Host-to-device mailbox.
    pub fn mailbox(bits: u32) -> Self {
        let mut s = Self::new(kind::H2D_MAILBOX, 0, 0);
        s.0[8..12].copy_from_slice(&bits.to_le_bytes());
        s
    }
    /// Create a TX flow ring. Device flow IDs start at two.
    pub fn create(flow: u16, key: FlowKey, depth: u16, addr: BusAddr) -> Self {
        Self::create_extended(flow, key, depth, addr, crate::TxTags::NONE, false)
    }
    /// Create a TX flow ring using the negotiated fixed item stride.
    /// Set `art` only on the active radiotap virtual interface.
    pub fn create_extended(
        flow: u16,
        key: FlowKey,
        depth: u16,
        addr: BusAddr,
        tags: crate::TxTags,
        art: bool,
    ) -> Self {
        let mut s = Self::new(kind::CREATE, key.interface, 0);
        s.0[8..14].copy_from_slice(&key.destination.0);
        s.0[14..20].copy_from_slice(&key.source.0);
        s.0[20] = key.tid;
        s.0[21] = if art { 0x10 } else { 0 };
        s.0[22..24].copy_from_slice(&flow.to_le_bytes());
        s.0[28..30].copy_from_slice(&depth.to_le_bytes());
        s.0[30..32].copy_from_slice(&(tags.item_bytes() as u16).to_le_bytes());
        s.0[32..40].copy_from_slice(&addr.0.to_le_bytes());
        s
    }
    /// Delete, flush, suspend or resume a single flow.
    pub fn flow(kind: u8, interface: u8, flow: u16) -> Self {
        let mut s = Self::new(kind, interface, 0);
        s.0[8..10].copy_from_slice(&flow.to_le_bytes());
        if kind == kind::SUSPEND {
            s.0[38..40].copy_from_slice(&1u16.to_le_bytes());
        }
        s
    }
    /// Control command with a transaction ID chosen by the host.
    pub fn ioctl(cmd: Command, transaction: u16) -> Self {
        let mut s = Self::new(kind::IOCTL, cmd.interface, REQUEST_ID);
        s.0[8..12].copy_from_slice(&cmd.code.to_le_bytes());
        s.0[12..14].copy_from_slice(&transaction.to_le_bytes());
        s.0[14..16].copy_from_slice(&(cmd.input.len as u16).to_le_bytes());
        s.0[16..18].copy_from_slice(&cmd.output.to_le_bytes());
        s.0[24..32].copy_from_slice(&cmd.input.addr.0.to_le_bytes());
        s
    }
    /// Receive, event or ioctl response buffer. Segment length must
    /// fit in 16 bits.
    pub fn post(kind: u8, id: u32, buffer: Segment) -> Self {
        let mut s = Self::new(kind, 0, id);
        let (length, pointer) = if kind == kind::RX { (10, 24) } else { (8, 16) };
        s.0[length..length + 2].copy_from_slice(&(buffer.len as u16).to_le_bytes());
        s.0[pointer..pointer + 8].copy_from_slice(&buffer.addr.0.to_le_bytes());
        s
    }
    /// One Ethernet header and a payload segment excluding this header.
    pub fn tx(interface: u8, id: u32, header: &[u8; 14], priority: u8, payload: Segment) -> Self {
        let mut s = Self::new(kind::TX, interface, id);
        s.0[8..22].copy_from_slice(header);
        s.0[22] = 1 | priority << 5;
        s.0[23] = 1;
        s.0[32..40].copy_from_slice(&payload.addr.0.to_le_bytes());
        s.0[42..44].copy_from_slice(&(payload.len as u16).to_le_bytes());
        s
    }
}

/// D2H common header and optional fields. Use [`Self::kind`] to select
/// the appropriate payload interpretation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response(pub [u8; 40]);
impl Response {
    /// Message type.
    pub const fn kind(&self) -> u8 {
        self.0[0]
    }
    /// Interface number.
    pub const fn interface(&self) -> u8 {
        self.0[1]
    }
    /// Packet identifier.
    pub fn id(&self) -> u32 {
        self.word(4)
    }
    /// Common completion status.
    pub fn status(&self) -> i16 {
        self.half(8).cast_signed()
    }
    /// Ring or flow identifier.
    pub fn ring(&self) -> u16 {
        self.half(10)
    }
    pub(crate) fn half(&self, i: usize) -> u16 {
        self.0.u16_at(i)
    }
    pub(crate) fn word(&self, i: usize) -> u32 {
        self.0.u32_at(i)
    }
}

/// Primary doorbell data encodes the ring and its new H2D write or D2H read
/// pointer. The primary DB0 is used unless IDMA is selected.
pub const fn doorbell(ring: u16, index: u16, submit: bool) -> u32 {
    (if submit { 0xff00_0000 } else { 0xdd00_0000 }) | ((ring as u32) << 16) | index as u32
}
