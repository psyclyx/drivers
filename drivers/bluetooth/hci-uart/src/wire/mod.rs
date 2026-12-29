//! H:4 framing and host-supplied Bluetooth firmware records.
//!
//! linux: hci_h4.c, h4_recv_buf. Length interpretation comes from
//! [`PacketType`], including the fourteen-bit ISO length field.
use crate::{Fault, Invalid, Result};
use bt_hci::{Packet, PacketType};
pub mod bcm;
pub mod peri;
pub mod qca;

/// Vendor extensions recognized only between HCI packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// Standard H:4.
    H4,
    /// Broadcom NULL, LM_DIAG and type 49 and 52 packets.
    Broadcom,
    /// Qualcomm in-band sleep.
    Qca,
    /// In-band sleep and the events of a shared peripheral core.
    Peripheral,
}
/// Single-byte QCA in-band sleep messages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Signal {
    /// HCI_IBS_WAKE_ACK.
    Ack = 0xfc,
    /// HCI_IBS_WAKE_IND.
    Wake = 0xfd,
    /// HCI_IBS_SLEEP_IND.
    Sleep = 0xfe,
}
impl Signal {
    /// Decode a complete control message.
    #[must_use]
    pub const fn parse(byte: u8) -> Option<Self> {
        match byte {
            0xfc => Some(Self::Ack),
            0xfd => Some(Self::Wake),
            0xfe => Some(Self::Sleep),
            _ => None,
        }
    }
}

/// One received frame. The backing bytes belong to [`Decoder`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frame {
    /// HCI packet and length including its header.
    Hci(PacketType, usize),
    /// Broadcom diagnostic packet indicator and payload length.
    Diagnostic(u8, usize),
    /// In-band sleep message.
    Ibs(Signal),
    /// Event of the shared peripheral core and its length.
    Peripheral(usize),
}
#[derive(Debug, Clone, Copy)]
enum Step {
    Indicator,
    Header(PacketType),
    Body(PacketType),
    Diagnostic(u8),
    PeripheralHeader,
    Peripheral,
    Discard(usize),
}

/// Incremental receiver using a caller-owned buffer. The output of a
/// completed frame remains valid until the next input. A length error
/// enters a counted discard phase so its body cannot masquerade as
/// control traffic.
pub struct Decoder<'a> {
    buf: &'a mut [u8],
    protocol: Protocol,
    step: Step,
    pos: usize,
    end: usize,
}
impl<'a> Decoder<'a> {
    /// Four bytes suffice to inspect any supported header. Larger
    /// packets require a larger caller buffer.
    pub fn new(buf: &'a mut [u8], protocol: Protocol) -> Result<Self> {
        if buf.len() < 4 {
            return Err(Invalid::Buffers.into());
        }
        Ok(Self {
            buf,
            protocol,
            step: Step::Indicator,
            pos: 0,
            end: 1,
        })
    }
    /// Reset on a physical line reset or during initial setup.
    pub fn reset(&mut self, protocol: Protocol) {
        self.protocol = protocol;
        self.next(Step::Indicator, 0, 1);
    }
    /// True exactly at a packet boundary.
    #[must_use]
    pub const fn idle(&self) -> bool {
        matches!(self.step, Step::Indicator)
    }
    /// Number of input bytes until the next decoding decision.
    #[must_use]
    pub const fn needed(&self) -> usize {
        self.end - self.pos
    }
    /// Borrow an HCI packet from a just-completed frame.
    #[must_use]
    pub fn packet(&self, frame: Frame) -> Option<Packet<'_>> {
        let Frame::Hci(kind, n) = frame else {
            return None;
        };
        Some(Packet {
            kind,
            bytes: self.buf.get(..n)?,
        })
    }
    /// Borrow the body of a completed Broadcom diagnostic frame.
    #[must_use]
    pub fn diagnostic(&self, frame: Frame) -> Option<&[u8]> {
        let Frame::Diagnostic(_, n) = frame else {
            return None;
        };
        self.buf.get(..n)
    }
    /// Borrow a completed event of the shared peripheral core.
    #[must_use]
    pub fn peripheral(&self, frame: Frame) -> Option<&[u8]> {
        let Frame::Peripheral(n) = frame else {
            return None;
        };
        self.buf.get(..n)
    }
    /// Vendor extensions in use.
    #[must_use]
    pub const fn protocol(&self) -> Protocol {
        self.protocol
    }
    /// Feed through the next complete frame or the first error.
    /// Returns the consumed prefix and any completed frame.
    pub fn feed(&mut self, mut src: &[u8]) -> (usize, Result<Option<Frame>>) {
        let mut used = 0;
        while !src.is_empty() {
            let n = src.len().min(self.needed());
            self.slot()[..n].copy_from_slice(&src[..n]);
            src = &src[n..];
            used += n;
            match self.advance(n) {
                Ok(None) => {}
                other => return (used, other),
            }
        }
        (used, Ok(None))
    }
    pub(crate) fn slot(&mut self) -> &mut [u8] {
        &mut self.buf[self.pos..self.end]
    }
    fn next(&mut self, step: Step, pos: usize, end: usize) {
        self.step = step;
        self.pos = pos;
        self.end = end;
    }
    fn discard(&mut self, n: usize) {
        if n == 0 {
            self.reset(self.protocol);
        } else {
            let step = n.min(self.buf.len());
            self.next(Step::Discard(n - step), 0, step);
        }
    }
    fn finish(&mut self, frame: Frame) -> Frame {
        self.reset(self.protocol);
        frame
    }
    pub(crate) fn advance(&mut self, n: usize) -> Result<Option<Frame>> {
        if n > self.needed() {
            return Err(Fault::Count.into());
        }
        self.pos += n;
        if self.pos != self.end {
            return Ok(None);
        }
        match self.step {
            Step::Indicator => self.indicator(self.buf[0]),
            Step::Header(kind) => {
                let extra = kind
                    .payload_len(&self.buf[..self.end])
                    .ok_or(Fault::Reply)?;
                let total = self.end + extra;
                if total > self.buf.len() {
                    self.discard(extra);
                    return Err(Fault::Length(total).into());
                }
                if extra == 0 {
                    return Ok(Some(self.finish(Frame::Hci(kind, total))));
                }
                self.next(Step::Body(kind), self.end, total);
                Ok(None)
            }
            Step::Body(kind) => Ok(Some(self.finish(Frame::Hci(kind, self.end)))),
            Step::Diagnostic(id) => Ok(Some(self.finish(Frame::Diagnostic(id, self.end)))),
            Step::PeripheralHeader => {
                // Host ID, event code and a length of one byte.
                let total = 3 + usize::from(self.buf[2]);
                if total > self.buf.len() {
                    self.discard(total - 3);
                    return Err(Fault::Length(total).into());
                }
                if total == 3 {
                    return Ok(Some(self.finish(Frame::Peripheral(3))));
                }
                self.next(Step::Peripheral, 3, total);
                Ok(None)
            }
            Step::Peripheral => Ok(Some(self.finish(Frame::Peripheral(self.end)))),
            Step::Discard(left) => {
                self.discard(left);
                Ok(None)
            }
        }
    }
    fn indicator(&mut self, byte: u8) -> Result<Option<Frame>> {
        self.reset(self.protocol);
        if let Some(kind) = PacketType::from_u8(byte)
            && kind != PacketType::Command
        {
            self.next(Step::Header(kind), 0, kind.header_len());
            return Ok(None);
        }
        if self.protocol == Protocol::Peripheral && byte == peri::EVENT {
            self.next(Step::PeripheralHeader, 0, 3);
            return Ok(None);
        }
        if matches!(self.protocol, Protocol::Qca | Protocol::Peripheral)
            && let Some(signal) = Signal::parse(byte)
        {
            return Ok(Some(Frame::Ibs(signal)));
        }
        // linux: hci_bcm.c, bcm_recv_pkts.
        if self.protocol == Protocol::Broadcom {
            match byte {
                0 | 0x31 | 0x34 => return Ok(Some(Frame::Diagnostic(byte, 0))),
                7 => {
                    if self.buf.len() < 63 {
                        self.discard(63);
                        return Err(Fault::Length(63).into());
                    }
                    self.next(Step::Diagnostic(7), 0, 63);
                    return Ok(None);
                }
                _ => {}
            }
        }
        Err(Fault::Indicator(byte).into())
    }
}

/// Check a complete host packet before publishing any prefix.
#[must_use]
pub fn valid_tx(kind: PacketType, packet: &[u8]) -> bool {
    !matches!(kind, PacketType::Event)
        && kind
            .payload_len(packet)
            .is_some_and(|n| n + kind.header_len() == packet.len())
}
