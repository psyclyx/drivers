//! Bounded downlink aggregates and reconstruction over borrowed DMA.
//! linux: rmnet_map_deaggregate, rmnet_frag_checksum_pkt,
//! rmnet_frag_segment_coalesced and rmnet_map_v5_csum_buggy.
use crate::{
    Command, Controller, Error, Fault, Invalid, Path, Result,
    error::{LENGTH, PENDING, SPACE, STATE, ip, map},
};
use hw::{ByteSource, Instant};
use qmap::{Frame, Metadata, Mode, View, coal, control};
use raw_ip::{Headers, Packet, Segment, Status, Sum, Transport, Version};
const BAD: Error = Error::Device(Fault::Checksum);
/// Integrity evidence available for an incoming packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Integrity {
    /// The host verified both network and transport checksums.
    Verified,
    /// The device reports success. For coalesced traffic this is the
    /// packet-specific error bit, independent of the fast-path hint.
    Hardware,
    /// IPv4 UDP carries no transport checksum.
    Absent,
    /// A fragment, unsupported transport or restricted option. Pass it to
    /// the network stack for further processing and integrity checks.
    Unchecked,
    /// Hardware marked this coalesced member bad. It cannot be reconstructed.
    Failed,
}
fn header_sum(src: &(impl ByteSource + ?Sized), pkt: Packet) -> Result<()> {
    if pkt.version() == Version::V4 {
        let mut s = Sum::default();
        s.range(src, 0, pkt.ip_len()).map_err(ip)?;
        if s.checksum() != 0 {
            return Err(BAD);
        }
    }
    Ok(())
}
fn verified(src: &(impl ByteSource + ?Sized)) -> Result<Integrity> {
    match raw_ip::verify(src).map_err(ip)? {
        Status::Valid => Ok(Integrity::Verified),
        Status::Absent => Ok(Integrity::Absent),
        Status::Header | Status::Transport => Err(BAD),
    }
}
fn check(
    src: &(impl ByteSource + ?Sized),
    pkt: Packet,
    metadata: Metadata,
    trust: bool,
) -> Result<Integrity> {
    header_sum(src, pkt)?;
    let headers = match Headers::parse(src) {
        Ok(v) => v,
        Err(raw_ip::Error::Fragment | raw_ip::Error::Extension | raw_ip::Error::Protocol) => {
            return Ok(Integrity::Unchecked);
        }
        Err(e) => return Err(ip(e)),
    };
    if headers.transport() == Transport::Udp && src.array_at::<2>(headers.checksum()) == [0, 0] {
        return if pkt.version() == Version::V4 {
            Ok(Integrity::Absent)
        } else {
            Err(BAD)
        };
    }
    match metadata {
        Metadata::Check(v) if trust && v.valid => Ok(Integrity::Hardware),
        Metadata::Trailer(t) if t.valid => {
            // The v4 engine supplies a complemented sum over the IP packet.
            // Some firmware leaves the range fields zero. Use a software check
            // when the device described a different range.
            if t.start == 0 && (t.length == 0 || usize::from(t.length) == pkt.total()) {
                let mut s = Sum::default();
                s.range(src, 0, pkt.total()).map_err(ip)?;
                if s.checksum() != t.value {
                    return Err(BAD);
                }
            }
            verified(src)
        }
        _ => verified(src),
    }
}
/// A complete uncoalesced network packet, with MAP padding stripped.
#[derive(Debug)]
pub struct Datagram<'a, S: ?Sized> {
    /// Receiving virtual interface.
    pub mux: u8,
    /// Validated IP header geometry.
    pub packet: Packet,
    /// Borrowed IP bytes.
    pub bytes: View<'a, S>,
    /// Available checksum evidence.
    pub integrity: Integrity,
    /// Device priority indication.
    pub priority: bool,
}
/// One reconstructed packet or a same-size run suitable for GRO.
/// Use [`Self::rewrite`] to retain DMA payload ownership, or
/// [`Self::copy`] to materialize the packet.
#[derive(Debug)]
pub struct Member<'a, S: ?Sized> {
    run: coal::Run,
    template: View<'a, S>,
    integrity: Integrity,
}
impl<'a, S: ByteSource + ?Sized> Member<'a, S> {
    /// Position, constituent packet count and transport payload size.
    pub const fn run(&self) -> coal::Run {
        self.run
    }
    /// Device checksum result or single-packet software result.
    pub const fn integrity(&self) -> Integrity {
        self.integrity
    }
    /// Transport data in the original aggregate. Checksum-error packets
    /// remain isolated and cannot acquire a fabricated valid checksum.
    pub fn payload(&self) -> Result<View<'a, S>> {
        if self.integrity == Integrity::Failed {
            return Err(BAD);
        }
        self.template
            .slice(
                usize::from(self.run.first.start),
                usize::from(self.run.bytes),
            )
            .map_err(map)
    }
    /// Header allocation required for [`Self::rewrite`].
    pub fn header_len(&self) -> usize {
        usize::from(self.run.first.length - self.run.first.data)
    }
    fn segment(&self) -> Segment {
        let checksum = if self.run.count > 1 && self.integrity != Integrity::Absent {
            raw_ip::Checksum::Partial
        } else {
            raw_ip::Checksum::Preserve
        };
        Segment {
            id: u16::from(self.run.first.index),
            offset: u32::from(self.run.first.offset),
            last: self.run.last,
            checksum,
        }
    }
    /// Emit just the headers. The returned value is the total IP length.
    /// Runs carry a partial checksum seed for subsequent segmentation.
    pub fn rewrite(&self, dst: &mut [u8]) -> Result<usize> {
        let data = self.payload()?;
        let out = dst.get_mut(..self.header_len()).ok_or(SPACE)?;
        self.template.read_into(0, out);
        raw_ip::rewrite(out, &data, self.segment()).map_err(ip)
    }
    /// Materialize headers and payload. Multi-packet runs need a segmentation
    /// consumer. Use the ordinary iterator for complete independent packets.
    pub fn copy(&self, dst: &mut [u8]) -> Result<usize> {
        let data = self.payload()?;
        if dst.len() < self.header_len() + data.len() {
            return Err(SPACE);
        }
        raw_ip::segment(&self.template, &data, self.segment(), dst).map_err(ip)
    }
}
/// Coalesced packet group. All segment lengths, counts and payload
/// bounds are checked before the first packet is observable.
#[derive(Debug)]
pub struct Coalesced<'a, S: ?Sized> {
    mux: u8,
    template: View<'a, S>,
    headers: Headers,
    integrity: Integrity,
    recheck: bool,
    status: coal::Status,
    segments: coal::Segments,
}
impl<'a, S: ByteSource + ?Sized> Coalesced<'a, S> {
    fn new(mux: u8, mtu: u16, src: View<'a, S>, c: coal::Coalesced) -> Result<Self> {
        let headers = Headers::template(&src).map_err(ip)?;
        if c.entries().iter().any(|p| p.length > mtu) {
            return Err(LENGTH);
        }
        let segments = c.segments(headers.header_len(), src.len()).map_err(map)?;
        let absent = headers.version() == Version::V4
            && headers.transport() == Transport::Udp
            && src.array_at::<2>(headers.checksum()) == [0, 0];
        let recheck = c.recheck() && !absent;
        let integrity = if recheck {
            if Packet::parse(&src).map_err(ip)?.total() != src.len() {
                return Err(LENGTH);
            }
            verified(&src)?
        } else if absent {
            Integrity::Absent
        } else {
            Integrity::Hardware
        };
        Ok(Self {
            mux,
            template: src,
            headers,
            integrity,
            recheck,
            status: c.status(),
            segments,
        })
    }
    /// Virtual interface.
    pub const fn mux(&self) -> u8 {
        self.mux
    }
    /// Shared header layout.
    pub const fn headers(&self) -> Headers {
        self.headers
    }
    /// Coalescing closure reason, virtual channel and error mask.
    pub const fn status(&self) -> coal::Status {
        self.status
    }
    fn member(&self, run: coal::Run) -> Member<'a, S> {
        let integrity = if run.first.error && !self.recheck {
            Integrity::Failed
        } else {
            self.integrity
        };
        Member {
            run,
            template: self.template,
            integrity,
        }
    }
    /// Consume a run of same-size packets. Each failed packet or empty
    /// transport payload is returned on its own. IP options and IPv6
    /// extension headers also force individual reconstruction.
    pub fn next_run(&mut self) -> Option<Member<'a, S>> {
        let base = if self.headers.version() == Version::V4 {
            20
        } else {
            40
        };
        if self.headers.ip_len() != base || self.segments.clone().next()?.data == 0 {
            return self.next();
        }
        let run = self.segments.next_run()?;
        Some(self.member(run))
    }
}
impl<'a, S: ByteSource + ?Sized> Iterator for Coalesced<'a, S> {
    type Item = Member<'a, S>;
    fn next(&mut self) -> Option<Self::Item> {
        let first = self.segments.next()?;
        Some(self.member(coal::Run {
            first,
            count: 1,
            bytes: first.data,
            last: first.last,
        }))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.segments.size_hint()
    }
}
impl<S: ByteSource + ?Sized> ExactSizeIterator for Coalesced<'_, S> {}
impl<S: ByteSource + ?Sized> core::iter::FusedIterator for Coalesced<'_, S> {}
/// A validated packet, coalesced group or processed control event.
#[derive(Debug)]
pub enum Inbound<'a, S: ?Sized> {
    /// Ordinary IP datagram.
    Packet(Datagram<'a, S>),
    /// Multiple IP packets sharing transport headers.
    Coalesced(Coalesced<'a, S>),
    /// Processed MAP command.
    Control(Command<'a, S>),
}
/// Receive cursor over one preflighted transfer.
pub struct Receive<'a, S: ?Sized> {
    bytes: &'a S,
    mode: Mode,
    epoch: u64,
    offset: usize,
    remaining: u16,
}
impl Controller<'_> {
    /// Verify the boundaries of every frame before exposing any commands
    /// or data. The entire source must remain stable until all views expire.
    pub fn receive<'a, S: ByteSource + ?Sized>(&self, src: &'a S) -> Result<Receive<'a, S>> {
        let down = self.online()?.down;
        if src.is_empty() || src.len() > down.bytes as usize {
            return Err(LENGTH);
        }
        let mut count = 0;
        for frame in down.mode.frames(src) {
            frame.map_err(map)?;
            if count == down.datagrams {
                return Err(LENGTH);
            }
            count += 1;
        }
        Ok(Receive {
            bytes: src,
            mode: down.mode,
            epoch: self.epoch,
            offset: 0,
            remaining: count,
        })
    }
    fn downlink<'a, S: ByteSource + ?Sized>(
        &mut self,
        now: Instant,
        f: Frame<'a, S>,
    ) -> Result<Inbound<'a, S>> {
        if f.header().command {
            let command = control::Command::parse(f).map_err(map)?;
            return self
                .dispatch(now, command, Path::Data)
                .map(Inbound::Control);
        }
        let mux = f.header().mux;
        let mtu = self.mtu(mux).ok_or(Error::Device(Fault::Interface(mux)))?;
        let bytes = f.payload();
        let inbound = if let Metadata::Coalesced(c) = f.metadata() {
            Inbound::Coalesced(Coalesced::new(mux, mtu, bytes, c)?)
        } else {
            let packet = Packet::parse(&bytes).map_err(ip)?;
            if packet.total() != bytes.len() || bytes.len() > usize::from(mtu) {
                return Err(LENGTH);
            }
            let integrity = check(&bytes, packet, f.metadata(), self.config.trust_v5)?;
            let priority = matches!(f.metadata(),Metadata::Check(v)if v.priority);
            Inbound::Packet(Datagram {
                mux,
                packet,
                bytes,
                integrity,
                priority,
            })
        };
        self.traffic(now);
        Ok(inbound)
    }
}
impl<'a, S: ByteSource + ?Sized> Receive<'a, S> {
    /// Bytes consumed, including rejected datagrams but excluding any
    /// command blocked by a preceding acknowledgement.
    pub const fn consumed(&self) -> usize {
        self.offset
    }
    /// Number of remaining MAP frames.
    pub const fn remaining(&self) -> u16 {
        self.remaining
    }
    /// Process a single frame. Retry on [`Invalid::Pending`] after publishing
    /// feedback. A packet error consumes only the offending frame.
    pub fn next(
        &mut self,
        controller: &mut Controller<'_>,
        now: Instant,
    ) -> Result<Option<Inbound<'a, S>>> {
        if controller.epoch != self.epoch || controller.online()?.down.mode != self.mode {
            return Err(STATE);
        }
        if self.remaining == 0 {
            return Ok(None);
        }
        let f = self.mode.at(self.bytes, self.offset).map_err(map)?;
        let item = controller.downlink(now, f);
        if matches!(item, Err(Error::Invalid(Invalid::Pending))) {
            return Err(PENDING);
        }
        self.offset += f.wire().len();
        self.remaining -= 1;
        item.map(Some)
    }
}
