//! Qualcomm Generic Packet Router, the successor of APR on DSPs that run
//! AudioReach.
//!
//! A packet has a 24-byte header with 32-bit ports. A port names a module
//! instance on the DSP and a service or stream on the host. Opcodes are
//! GUIDs whose upper byte gives the message class, so there is no message
//! type field as in APR.
//!
//! [`Header`] encodes a packet into caller storage. [`Packet`] borrows a
//! received one. The caller owns tokens and outstanding command state.
//!
//! linux: audio-kernel ipc/gpr-lite.c (gpr_send_pkt, gpr_callback),
//! include/ipc/gpr-lite.h, include/bindings/qcom,gpr.h, and mainline
//! include/linux/soc/qcom/apr.h, drivers/soc/qcom/apr.c
//! (gpr_do_rx_callback).
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(kani)]
mod proofs;
/// Header size without optional words.
pub const HEADER: usize = 24;
/// Largest encodable packet. The transport has a much lower limit.
pub const MAX_PACKET: usize = (1 << 24) - 1;
/// Final response with the command opcode and a status.
pub const BASIC_RSP_RESULT: u32 = 0x0200_1005;
/// Receipt of a command, before its final response.
pub const BASIC_EVT_ACCEPTED: u32 = 0x0200_1006;
/// RPMsg channel of the audio DSP.
pub const AUDIO_CHANNEL: &[u8] = b"adsp_apps";
/// First host port that mainline gives to a stream.
pub const DYNAMIC_PORT_START: u32 = 0x1000_0000;
/// End of the stream ports, exclusive.
pub const DYNAMIC_PORT_END: u32 = 0x2000_0000;

/// Processor domains.
pub mod domain {
    /// Modem DSP.
    pub const MODEM: u8 = 1;
    /// Audio DSP.
    pub const ADSP: u8 = 2;
    /// Application processor.
    pub const APPS: u8 = 3;
    /// Sensor DSP.
    pub const SDSP: u8 = 4;
    /// Compute DSP.
    pub const CDSP: u8 = 5;
}
/// Host services the vendor kernel registers, used as source ports.
pub mod service {
    /// SPF core. linux: GPR_SVC_ADSP_CORE.
    pub const CORE: u32 = 0x03;
    /// Resource manager client. linux: GPR_SVC_ASM.
    pub const PRM: u32 = 0x07;
    /// User-space audio packets. It also takes every packet that no other
    /// service claims. linux: GPR_SVC_MAX.
    pub const PACKET: u32 = 0x17;
}
/// Framing error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unsupported version or a header below the minimum.
    Header,
    /// Unknown domain.
    Domain,
    /// Encoded length over the limit or different from the datagram.
    Length,
    /// Destination storage too short.
    Space,
    /// Malformed payload of a basic reply.
    Reply,
}
/// Message class in bits 24 to 27 of an opcode.
/// linux: MM_GUID_TYPE_* in gpr-lite.h.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Class {
    /// Control command.
    Command = 1,
    /// Response to a control command.
    Response = 2,
    /// Control event.
    Event = 3,
    /// Data command.
    Data = 4,
    /// Response to a data command.
    DataResponse = 5,
    /// Data event.
    DataEvent = 6,
}
impl Class {
    /// Class of an opcode. Other GUID types, such as a parameter ID, are
    /// not messages.
    pub const fn of(opcode: u32) -> Option<Self> {
        match (opcode >> 24) & 15 {
            1 => Some(Self::Command),
            2 => Some(Self::Response),
            3 => Some(Self::Event),
            4 => Some(Self::Data),
            5 => Some(Self::DataResponse),
            6 => Some(Self::DataEvent),
            _ => None,
        }
    }
    /// Does the sender expect an answer?
    pub const fn is_request(self) -> bool {
        matches!(self, Self::Command | Self::Data)
    }
}
/// One port in a processor domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Address {
    /// Processor domain.
    pub domain: u8,
    /// Service or module instance.
    pub port: u32,
}
impl Address {
    /// Construct an address.
    pub const fn new(domain: u8, port: u32) -> Self {
        Self { domain, port }
    }
    /// Is the domain one of the known processors?
    pub const fn valid(self) -> bool {
        self.domain >= domain::MODEM && self.domain <= domain::CDSP
    }
}
/// Logical header. The encoded lengths derive from the payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Sending port.
    pub source: Address,
    /// Receiving port.
    pub destination: Address,
    /// Private byte of the client.
    pub client: u8,
    /// Identifier echoed in responses.
    pub token: u32,
    /// Message GUID.
    pub opcode: u32,
}
impl Header {
    /// Host-to-audio-DSP message.
    pub const fn adsp(source: u32, destination: u32, token: u32, opcode: u32) -> Self {
        Self {
            source: Address::new(domain::APPS, source),
            destination: Address::new(domain::ADSP, destination),
            client: 0,
            token,
            opcode,
        }
    }
    /// Message in the reverse direction with the same token.
    pub const fn response(self, opcode: u32) -> Self {
        Self {
            source: self.destination,
            destination: self.source,
            opcode,
            ..self
        }
    }
    /// Write the header of a packet and return the whole packet length.
    /// The payload area stays untouched, as does all of `dst` on error.
    #[inline]
    pub fn write(self, dst: &mut [u8], payload: usize) -> Result<usize, Error> {
        if !self.source.valid() || !self.destination.valid() {
            return Err(Error::Domain);
        }
        if payload > MAX_PACKET - HEADER {
            return Err(Error::Length);
        }
        let n = HEADER + payload;
        if n > dst.len() {
            return Err(Error::Space);
        }
        let head = dst.first_chunk_mut::<HEADER>().ok_or(Error::Space)?;
        let word = (n as u32) << 8 | (HEADER as u32 / 4) << 4;
        head[..4].copy_from_slice(&word.to_le_bytes());
        head[4..8].copy_from_slice(&[self.destination.domain, self.source.domain, self.client, 0]);
        head[8..12].copy_from_slice(&self.source.port.to_le_bytes());
        head[12..16].copy_from_slice(&self.destination.port.to_le_bytes());
        head[16..20].copy_from_slice(&self.token.to_le_bytes());
        head[20..24].copy_from_slice(&self.opcode.to_le_bytes());
        Ok(n)
    }
    /// Encode a whole packet and return its length.
    #[inline]
    pub fn encode(self, dst: &mut [u8], payload: &[u8]) -> Result<usize, Error> {
        let n = self.write(dst, payload.len())?;
        dst[HEADER..n].copy_from_slice(payload);
        Ok(n)
    }
    /// Encode the basic response to this command.
    #[inline]
    pub fn result(self, dst: &mut [u8], status: u32) -> Result<usize, Error> {
        let n = self.response(BASIC_RSP_RESULT).write(dst, 8)?;
        dst[HEADER..HEADER + 4].copy_from_slice(&self.opcode.to_le_bytes());
        dst[HEADER + 4..n].copy_from_slice(&status.to_le_bytes());
        Ok(n)
    }
}
/// One received packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Routing, token and opcode.
    pub header: Header,
    /// Protocol version, 0 or 1.
    pub version: u8,
    /// Optional header words. Linux ignores them.
    pub extension: &'a [u8],
    /// Message body.
    pub payload: &'a [u8],
}
/// Answer to an outstanding request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply<'a> {
    /// Accepted. Keep the request pending.
    Accepted,
    /// Basic response with the status of the DSP.
    Result(u32),
    /// Response with its own opcode and body.
    Specific {
        /// Response GUID.
        opcode: u32,
        /// Complete body.
        payload: &'a [u8],
    },
}
fn word(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(*b.get(at..)?.first_chunk()?))
}
impl<'a> Packet<'a> {
    /// Parse one datagram. Its length must equal the encoded one.
    #[inline]
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let b = bytes.first_chunk::<HEADER>().ok_or(Error::Length)?;
        let first = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let version = b[0] & 15;
        let head = usize::from(b[0] >> 4) * 4;
        if version > 1 || head < HEADER {
            return Err(Error::Header);
        }
        let n = (first >> 8) as usize;
        if n != bytes.len() || head > n {
            return Err(Error::Length);
        }
        let port = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        let source = Address::new(b[5], port(8));
        let destination = Address::new(b[4], port(12));
        if !source.valid() || !destination.valid() {
            return Err(Error::Domain);
        }
        Ok(Self {
            header: Header {
                source,
                destination,
                client: b[6],
                token: port(16),
                opcode: port(20),
            },
            version,
            extension: &bytes[HEADER..head],
            payload: &bytes[head..],
        })
    }
    /// Match the reversed ports, the token and, for a basic reply, the
    /// command opcode. None means the packet answers something else.
    #[inline]
    pub fn reply_to(&self, request: Header) -> Result<Option<Reply<'a>>, Error> {
        let r = self.header;
        if !matches!(
            Class::of(r.opcode),
            Some(Class::Response | Class::DataResponse)
        ) || r.source != request.destination
            || r.destination != request.source
            || r.token != request.token
        {
            return Ok(None);
        }
        if !matches!(r.opcode, BASIC_RSP_RESULT | BASIC_EVT_ACCEPTED) {
            return Ok(Some(Reply::Specific {
                opcode: r.opcode,
                payload: self.payload,
            }));
        }
        if word(self.payload, 0).ok_or(Error::Reply)? != request.opcode {
            return Ok(None);
        }
        if r.opcode == BASIC_EVT_ACCEPTED {
            return Ok(Some(Reply::Accepted));
        }
        let status = word(self.payload, 4).ok_or(Error::Reply)?;
        Ok(Some(Reply::Result(status)))
    }
}
