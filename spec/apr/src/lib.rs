//! Qualcomm Asynchronous Packet Router v2.
//!
//! Decode a single APR datagram from a message transport. A `Header`
//! encodes a version-zero command into caller storage. A received
//! `Packet` borrows the original payload and any extended header words.
//! The caller owns token assignment and outstanding command state.
//!
//! linux: techpack/audio/include/ipc/apr.h, techpack/audio/ipc/apr.c
//! (apr_send_pkt and apr_cb_func), include/linux/soc/qcom/apr.h.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
pub mod status;
/// Minimum APR header size.
pub const HEADER: usize = 20;
/// Largest payload of a v0 packet without extension words.
pub const MAX_PAYLOAD: usize = u16::MAX as usize - HEADER;
/// Generic final response carrying command opcode and status.
pub const BASIC_RSP_RESULT: u32 = 0x0001_10e8;
/// Acknowledgement of receipt, before the final response.
pub const RSP_ACCEPTED: u32 = 0x0001_00be;
/// Subsystem reset indication.
pub const RESET_EVENTS: u32 = 0x0001_30d7;
/// RPMsg service for ADSP audio commands.
pub const AUDIO_CHANNEL: &[u8] = b"apr_audio_svc";
/// Domain IDs in Qualcomm APR v2.
pub mod domain {
    /// Simulation.
    pub const SIM: u8 = 1;
    /// External host.
    pub const PC: u8 = 2;
    /// Modem DSP.
    pub const MODEM: u8 = 3;
    /// Audio DSP.
    pub const ADSP: u8 = 4;
    /// Application processor.
    pub const APPS: u8 = 5;
}
/// ADSP service IDs.
pub mod service {
    /// Test service.
    pub const TEST_CLIENT: u8 = 2;
    /// ADSP core.
    pub const CORE: u8 = 3;
    /// Audio front end.
    pub const AFE: u8 = 4;
    /// Voice stream manager.
    pub const VSM: u8 = 5;
    /// Voice processing manager.
    pub const VPM: u8 = 6;
    /// Audio stream manager.
    pub const ASM: u8 = 7;
    /// Audio device manager.
    pub const ADM: u8 = 8;
    /// Multimode voice manager.
    pub const MVM: u8 = 9;
    /// Core voice stream.
    pub const CVS: u8 = 10;
    /// Core voice processing.
    pub const CVP: u8 = 11;
    /// Ultrasound manager.
    pub const USM: u8 = 12;
    /// Listen stream manager.
    pub const LSM: u8 = 13;
    /// Video codec.
    pub const VIDC: u8 = 22;
}
/// Modem service IDs.
pub mod modem {
    /// Multimode voice services.
    pub const MVS: u8 = 3;
    /// Voice manager.
    pub const MVM: u8 = 4;
    /// Core voice stream.
    pub const CVS: u8 = 5;
    /// Core voice processing.
    pub const CVP: u8 = 6;
    /// Service registry.
    pub const SRD: u8 = 7;
}
/// Framing or routing error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Missing, unsupported or reserved header fields.
    Header,
    /// Invalid domain or service number.
    Address,
    /// Encoded length exceeds the protocol limit or disagrees with the datagram.
    Length,
    /// Destination storage too short.
    Space,
    /// Malformed payload of a generic reply.
    Reply,
}
/// Message type in bits 8 and 9.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Asynchronous notification.
    Event = 0,
    /// Response to a command.
    Response = 1,
    /// Ordered command.
    Sequential = 2,
    /// Unordered command.
    NonSequential = 3,
}
/// One service port in an APR domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Address {
    /// Service number, domain-specific.
    pub service: u8,
    /// Source or destination domain.
    pub domain: u8,
    /// Full-width service port, including session and stream bits.
    pub port: u16,
}
impl Address {
    /// Construct a service address.
    pub const fn new(domain: u8, service: u8, port: u16) -> Self {
        Self {
            service,
            domain,
            port,
        }
    }
    /// Check the address limits enforced by apr_cb_func.
    pub const fn valid(self) -> bool {
        self.domain >= domain::SIM && self.domain <= domain::APPS && self.service < 23
    }
    const fn bytes(self) -> [u8; 4] {
        let [lo, hi] = self.port.to_le_bytes();
        [self.service, self.domain, lo, hi]
    }
    const fn read(b: [u8; 4]) -> Self {
        Self::new(b[1], b[0], u16::from_le_bytes([b[2], b[3]]))
    }
}
/// Logical header. The encoded length is derived from the payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Packet type.
    pub kind: Kind,
    /// Sending endpoint.
    pub source: Address,
    /// Receiving endpoint.
    pub destination: Address,
    /// Caller-selected identifier echoed in responses.
    pub token: u32,
    /// Service command, response or event opcode.
    pub opcode: u32,
}
impl Header {
    /// Sequential AP-to-ADSP command. Both domains use the same service
    /// number, as in apr_send_pkt. Ports are supplied by the service.
    pub const fn adsp(service: u8, src_port: u16, dst_port: u16, token: u32, opcode: u32) -> Self {
        Self {
            kind: Kind::Sequential,
            source: Address::new(domain::APPS, service, src_port),
            destination: Address::new(domain::ADSP, service, dst_port),
            token,
            opcode,
        }
    }
    /// Response in the reverse direction with the same token.
    pub const fn response(self, opcode: u32) -> Self {
        Self {
            kind: Kind::Response,
            source: self.destination,
            destination: self.source,
            token: self.token,
            opcode,
        }
    }
    /// Write just the header in a complete packet buffer. Returns the
    /// total length. Leaves caller payload storage untouched on success
    /// and the entire buffer untouched on error.
    #[inline]
    pub fn write(self, dst: &mut [u8], payload_len: usize) -> Result<usize, Error> {
        if !self.source.valid() || !self.destination.valid() {
            return Err(Error::Address);
        }
        if payload_len > MAX_PAYLOAD {
            return Err(Error::Length);
        }
        let n = HEADER + payload_len;
        if n > dst.len() {
            return Err(Error::Space);
        }
        let head = dst.first_chunk_mut::<HEADER>().ok_or(Error::Space)?;
        head[0] = 0x50;
        head[1] = self.kind as u8;
        head[2..4].copy_from_slice(&(n as u16).to_le_bytes());
        head[4..8].copy_from_slice(&self.source.bytes());
        head[8..12].copy_from_slice(&self.destination.bytes());
        head[12..16].copy_from_slice(&self.token.to_le_bytes());
        head[16..20].copy_from_slice(&self.opcode.to_le_bytes());
        Ok(n)
    }
    /// Encode a whole packet, returning its length.
    #[inline]
    pub fn encode(self, dst: &mut [u8], payload: &[u8]) -> Result<usize, Error> {
        let n = self.write(dst, payload.len())?;
        dst[HEADER..n].copy_from_slice(payload);
        Ok(n)
    }
    /// Encode APR_BASIC_RSP_RESULT to this command.
    #[inline]
    pub fn result(self, dst: &mut [u8], status: u32) -> Result<usize, Error> {
        let n = self.response(BASIC_RSP_RESULT).write(dst, 8)?;
        dst[HEADER..HEADER + 4].copy_from_slice(&self.opcode.to_le_bytes());
        dst[HEADER + 4..n].copy_from_slice(&status.to_le_bytes());
        Ok(n)
    }
}
/// Single received packet, split after the indicated number of words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Routing, token and opcode.
    pub header: Header,
    /// Protocol version 0 or 1.
    pub version: u8,
    /// Header words after the fixed part.
    pub extension: &'a [u8],
    /// Service bytes.
    pub payload: &'a [u8],
}
/// Matched response to an outstanding request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply<'a> {
    /// The DSP has accepted the command. Keep the request pending.
    Accepted,
    /// Basic completion, carrying the raw ADSP result.
    Result(u32),
    /// The service defines its own response opcode and contents.
    Service {
        /// Response opcode.
        opcode: u32,
        /// Entire response payload.
        payload: &'a [u8],
    },
}
impl<'a> Packet<'a> {
    /// Parse exactly one unpadded datagram. The transport must strip any
    /// physical alignment bytes before invoking this method.
    #[inline]
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let b = bytes.first_chunk::<HEADER>().ok_or(Error::Length)?;
        let version = b[0] & 15;
        let h = usize::from(b[0] >> 4) * 4;
        if version > 1 || h < HEADER {
            return Err(Error::Header);
        }
        let kind = match b[1] {
            0 => Kind::Event,
            1 => Kind::Response,
            2 => Kind::Sequential,
            3 => Kind::NonSequential,
            _ => return Err(Error::Header),
        };
        let n = usize::from(u16::from_le_bytes([b[2], b[3]]));
        if n != bytes.len() || h > n {
            return Err(Error::Length);
        }
        let source = Address::read([b[4], b[5], b[6], b[7]]);
        let destination = Address::read([b[8], b[9], b[10], b[11]]);
        if !source.valid() || !destination.valid() {
            return Err(Error::Address);
        }
        let token = u32::from_le_bytes([b[12], b[13], b[14], b[15]]);
        let opcode = u32::from_le_bytes([b[16], b[17], b[18], b[19]]);
        Ok(Self {
            header: Header {
                kind,
                source,
                destination,
                token,
                opcode,
            },
            version,
            extension: &bytes[HEADER..h],
            payload: &bytes[h..],
        })
    }
    /// Match reverse endpoints and token. Basic replies must also name
    /// the original opcode. Events and unrelated responses return None,
    /// so a demultiplexer can offer them to other clients.
    #[inline]
    pub fn reply_to(&self, request: Header) -> Result<Option<Reply<'a>>, Error> {
        let r = self.header;
        if !matches!(request.kind, Kind::Sequential | Kind::NonSequential)
            || r.kind != Kind::Response
            || r.source != request.destination
            || r.destination != request.source
            || r.token != request.token
        {
            return Ok(None);
        }
        if !matches!(r.opcode, BASIC_RSP_RESULT | RSP_ACCEPTED) {
            return Ok(Some(Reply::Service {
                opcode: r.opcode,
                payload: self.payload,
            }));
        }
        let (op, payload) = self.payload.split_first_chunk::<4>().ok_or(Error::Reply)?;
        if u32::from_le_bytes(*op) != request.opcode {
            return Ok(None);
        }
        if r.opcode == RSP_ACCEPTED {
            return Ok(Some(Reply::Accepted));
        }
        let status = payload.first_chunk::<4>().ok_or(Error::Reply)?;
        Ok(Some(Reply::Result(u32::from_le_bytes(*status))))
    }
}
