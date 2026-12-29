//! Aggregation and offload with credit reserved until publication.
//! linux: rmnet_map_checksum_uplink_packet, rmnet_map_tx_aggregate,
//! qmi_rmnet_get_queue and dfc_qmi_burst_check.
use crate::{
    Binding, Controller, Error, Format, Invalid, Result,
    error::{IFACE, PENDING, SPACE, STATE, packet},
};
use hw::{ByteSource, Clock, Diag, Instant};
use qmap::{Envelope, Insertion, Metadata, Mode};
use raw_ip::{Headers, Packet, Transport};
/// Uplink checksum policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Checksum {
    /// Preserve the packet exactly, including non-TCP or fragmented traffic.
    Complete,
    /// Calculate the IPv4 and TCP or UDP checksums before transmission.
    Software,
    /// Request negotiated hardware offload and fall back to software on plain MAP.
    Offload,
}

/// Per-packet uplink selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Virtual interface.
    pub mux: u8,
    /// QoS mark resolved together with the packet IP version.
    pub mark: u32,
    /// Transport checksum policy.
    pub checksum: Checksum,
    /// Send this packet in its own aggregate.
    pub priority: bool,
}

impl Route {
    /// Default mark, existing checksums, ordinary priority.
    pub const fn new(mux: u8) -> Self {
        Self {
            mux,
            mark: 0,
            checksum: Checksum::Complete,
            priority: false,
        }
    }
}
fn framing(mode: Mode, route: Route, headers: Option<Headers>, priority: bool) -> Result<Metadata> {
    let request = route.checksum == Checksum::Offload;
    Ok(match mode {
        Mode::Plain => Metadata::None,
        Mode::UplinkV4 => {
            let insertion = if request {
                let h = headers.ok_or(STATE)?;
                Insertion {
                    start: h.ip_len() as u16,
                    offset: h.transport().checksum() as u16,
                    udp: h.transport() == Transport::Udp,
                    enabled: true,
                }
            } else {
                Insertion::NONE
            };
            Metadata::Insert(insertion)
        }
        Mode::V5 => Metadata::Check(qmap::Checksum {
            valid: request,
            priority,
        }),
        Mode::DownlinkV4 => return Err(STATE),
    })
}

/// Layout of one admitted scatter/gather frame. Append the initialized
/// prefix, the indicated range from the original packet, then padding.
/// Omit empty pieces. Keep all submitted memory immutable until DMA
/// completion. Reuse the layout only with its original source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Split {
    prefix: usize,
    offset: usize,
    length: usize,
    padding: u8,
}
impl Split {
    /// Number of bytes written to the supplied prefix buffer.
    pub const fn prefix(self) -> usize {
        self.prefix
    }
    /// Bytes that can be transmitted directly from the source.
    pub const fn range(self) -> core::ops::Range<usize> {
        self.offset..self.length
    }
    /// Required trailing bytes, after the entire source range.
    pub fn padding(self) -> &'static [u8] {
        &[0; 63][..usize::from(self.padding)]
    }
    /// Total framed length including MAP metadata and padding.
    pub const fn size(self) -> usize {
        self.prefix + (self.length - self.offset) + self.padding as usize
    }
    fn layout(envelope: Envelope, offset: usize) -> Result<Self> {
        if offset > envelope.payload() || envelope.metadata().suffix() != 0 {
            return Err(STATE);
        }
        Ok(Self {
            prefix: envelope.metadata().prefix() + offset,
            offset,
            length: envelope.payload(),
            padding: envelope.header().padding,
        })
    }
    fn encode(
        src: &(impl ByteSource + ?Sized),
        head: &mut [u8],
        envelope: Envelope,
        checksum: Checksum,
        headers: Option<Headers>,
    ) -> Result<Self> {
        let metadata = envelope.metadata();
        let first = metadata.prefix();
        let offset = headers.map_or(0, Headers::header_len);
        let split = Self::layout(envelope, offset)?;
        let out = head.get_mut(..split.prefix()).ok_or(SPACE)?;
        envelope.prefix(out).map_err(|_| SPACE)?;
        if let Some(h) = headers {
            let header = &mut out[first..];
            src.read_into(0, header);
            let payload = qmap::View::new(src)
                .slice(offset, src.len() - offset)
                .map_err(|_| STATE)?;
            let offload = checksum == Checksum::Offload && metadata != Metadata::None;
            let checksum = if offload {
                raw_ip::Checksum::Partial
            } else {
                raw_ip::Checksum::Full
            };
            raw_ip::rewrite(
                header,
                &payload,
                raw_ip::Segment {
                    checksum,
                    ..raw_ip::Segment::SINGLE
                },
            )
            .map_err(packet)?;
            if offload && matches!(metadata, Metadata::Insert(_)) {
                // v4 expects a complemented seed. v5 uses the ordinary partial seed.
                let at = h.checksum();
                header[at] = !header[at];
                header[at + 1] = !header[at + 1];
            }
        }
        Ok(split)
    }
    fn append(self, src: &(impl ByteSource + ?Sized), dst: &mut [u8]) {
        let end = self.prefix + self.range().len();
        src.read_into(self.offset, &mut dst[self.prefix..end]);
        dst[end..self.size()].copy_from_slice(self.padding());
    }
}
/// One physical transfer backed by independent caller-owned fragments.
/// A single set of credit reservations covers every admitted packet.
/// Dropping before publication restores the staged credit.
pub struct Gather<'c, 'a> {
    controller: &'c mut Controller<'a>,
    format: Format,
    limit: usize,
    start: Instant,
    length: usize,
    count: u16,
    single: bool,
    closed: bool,
}
/// A contiguous physical transfer backed by one caller-owned staging buffer.
pub struct Batch<'c, 'b, 'a> {
    gather: Gather<'c, 'a>,
    buffer: &'b mut [u8],
}
impl<'a> Controller<'a> {
    /// Begin a scatter/gather transfer, bounded by the negotiated
    /// physical byte limit and optionally a smaller queue limit.
    pub fn gather<'c>(&'c mut self, limit: usize) -> Result<Gather<'c, 'a>> {
        let format = self.ready()?;
        let limit = limit.min(format.up.bytes as usize);
        if limit < qmap::HEADER {
            return Err(SPACE);
        }
        // Even a deliberately forgotten previous transfer cannot leak reservations.
        for b in self.tables.active_mut() {
            b.staged = 0;
        }
        Ok(Gather {
            controller: self,
            format,
            limit,
            start: Instant::ZERO,
            length: 0,
            count: 0,
            single: false,
            closed: false,
        })
    }
    /// Borrow a staging area. The buffer remains the caller's property.
    pub fn batch<'c, 'b>(&'c mut self, buffer: &'b mut [u8]) -> Result<Batch<'c, 'b, 'a>> {
        Ok(Batch {
            gather: self.gather(buffer.len())?,
            buffer,
        })
    }
}
impl Gather<'_, '_> {
    /// Total wire length of every admitted frame.
    pub const fn size(&self) -> usize {
        self.length
    }
    /// Number of IP datagrams in this transfer.
    pub const fn count(&self) -> u16 {
        self.count
    }
    /// Remaining physical bytes including any new MAP headers.
    pub const fn remaining(&self) -> usize {
        self.limit - self.length
    }
    /// Count, priority, capacity or deadline requests immediate publication.
    pub fn ready(&self, now: Instant) -> bool {
        self.count != 0
            && (self.single
                || self.count == self.format.up.datagrams
                || self.remaining() < self.format.up.overhead() as usize + 20
                || now.since(self.start) >= self.controller.config.timeouts.aggregate)
    }
    /// Append one packet and prepare the prefix in `head`. Complete
    /// packets only need a MAP header. Software checksum and offload
    /// also copy IP and transport headers for repair, preserving the
    /// source. The payload remains in place. On [Invalid::Flush] submit
    /// the existing aggregate first. Failed admission consumes no credit.
    pub fn push(
        &mut self,
        now: Instant,
        route: Route,
        src: &(impl ByteSource + ?Sized),
        head: &mut [u8],
    ) -> Result<Split> {
        if self.closed {
            return Err(STATE);
        }
        if self.controller.has_feedback() {
            return Err(PENDING);
        }
        if self.ready(now) {
            return Err(Error::Invalid(Invalid::Flush));
        }
        let iface = self.controller.tables.link(route.mux).ok_or(IFACE)?;
        if !iface.enabled {
            return Err(Error::Invalid(Invalid::Blocked));
        }
        if src.len() > usize::from(iface.mtu) {
            return Err(Error::Invalid(Invalid::Length));
        }
        let pkt = Packet::parse(src).map_err(packet)?;
        if pkt.total() != src.len() {
            return Err(Error::Invalid(Invalid::Length));
        }
        let binding = Binding {
            mux: route.mux,
            version: pkt.version(),
            mark: route.mark,
        };
        let index = self.controller.tables.mapping(binding);
        let ack = (self.controller.config.priority_ack || index.is_some())
            && self.controller.config.commands.is_bypass(src);
        let priority = route.priority || self.controller.config.priority_ack && ack;
        if priority && self.count != 0 {
            return Err(Error::Invalid(Invalid::Flush));
        }
        let row = index.and_then(|i| self.controller.tables.bearers[i].0.as_mut());
        if row.as_ref().is_some_and(|b| !b.admission(ack)) {
            return Err(Error::Invalid(Invalid::Blocked));
        }
        let headers = if route.checksum == Checksum::Complete {
            None
        } else {
            Some(Headers::parse(src).map_err(packet)?)
        };
        let meta = framing(self.format.up.mode, route, headers, priority)?;
        let pad = qmap::padding(src.len(), self.format.alignment).map_err(|_| STATE)?;
        let e = Envelope::new(route.mux, false, meta, src.len(), pad)
            .map_err(|_| Error::Invalid(Invalid::Length))?;
        if e.size() > self.limit - self.length {
            return Err(if self.count == 0 {
                SPACE
            } else {
                Error::Invalid(Invalid::Flush)
            });
        }
        let split = Split::encode(src, head, e, route.checksum, headers)?;
        if self.count == 0 {
            self.start = now;
            self.single = priority
                || self
                    .controller
                    .last_tx
                    .is_some_and(|t| now.since(t) > self.controller.config.timeouts.bypass);
        }
        if let Some(b) = row {
            b.staged += src.len() as u32;
        }
        self.length += e.size();
        self.count += 1;
        Ok(split)
    }
    fn published(&mut self, now: Instant) {
        for b in self.controller.tables.active_mut() {
            // Sleep grants permit wake traffic only. A fresh query follows
            // the WDA wake acknowledgement, never the wake packet itself.
            if self.controller.state == crate::State::Sleeping {
                b.staged = 0;
            } else {
                b.commit(self.controller.config.control);
            }
        }
        self.controller.last_tx = Some(now);
        self.controller.traffic(now);
        self.closed = true;
    }
    /// Commit after a DMA queue accepted every frame in order.
    /// A failed submission must drop the batch or retry without committing.
    pub fn commit(mut self, now: Instant) -> Result<()> {
        if self.closed || self.count == 0 {
            return Err(STATE);
        }
        self.published(now);
        Ok(())
    }
}
impl Batch<'_, '_, '_> {
    /// Bytes ready for submission. Keep the returned data immutable during DMA.
    pub fn wire(&self) -> &[u8] {
        &self.buffer[..self.gather.size()]
    }
    /// Number of IP datagrams in the batch.
    pub const fn count(&self) -> u16 {
        self.gather.count()
    }
    /// Maximum remaining physical bytes, including each new MAP header.
    pub fn remaining(&self) -> usize {
        self.gather.remaining()
    }
    /// Count, priority, capacity or deadline requests immediate publication.
    pub fn ready(&self, now: Instant) -> bool {
        self.gather.ready(now)
    }
    /// Append exactly one datagram and return its framed size. A failed
    /// append preserves the previous batch and all grants. On
    /// [Invalid::Flush] publish first, then retry this datagram.
    pub fn push(
        &mut self,
        now: Instant,
        route: Route,
        src: &(impl ByteSource + ?Sized),
    ) -> Result<usize> {
        let dst = &mut self.buffer[self.gather.size()..];
        let split = self.gather.push(now, route, src, dst)?;
        split.append(src, dst);
        Ok(split.size())
    }
    /// Commit after a DMA queue accepted the exact bytes in [Self::wire].
    pub fn commit(self, now: Instant) -> Result<()> {
        self.gather.commit(now)
    }
    /// Try to publish to a packet endpoint. A busy link leaves all bytes
    /// and reservations intact. An endpoint error invalidates the link.
    pub fn try_send<P: ipc::Packet + ?Sized, H: Clock + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut P,
    ) -> Result<bool> {
        if self.gather.closed || self.gather.count == 0 {
            return Err(STATE);
        }
        let size = self.gather.size();
        match self
            .gather
            .controller
            .send_packet(h, crate::Path::Data, p, &self.buffer[..size])
        {
            Ok(false) => Ok(false),
            Ok(true) => {
                self.gather.published(h.now());
                Ok(true)
            }
            Err(e) => {
                self.gather.closed = true;
                Err(e)
            }
        }
    }
}
impl Drop for Gather<'_, '_> {
    fn drop(&mut self) {
        if !self.closed && self.count != 0 {
            for b in self.controller.tables.active_mut() {
                b.staged = 0;
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn split_bounds() {
    let meta = if kani::any() {
        Metadata::None
    } else if kani::any() {
        Metadata::Insert(Insertion::NONE)
    } else {
        Metadata::Check(qmap::Checksum {
            valid: kani::any(),
            priority: kani::any(),
        })
    };
    let payload = usize::from(kani::any::<u16>());
    let pad = kani::any();
    let offset = kani::any();
    if let Ok(envelope) = Envelope::new(2, false, meta, payload, pad)
        && let Ok(split) = Split::layout(envelope, offset)
    {
        assert!(offset <= payload);
        assert_eq!(split.prefix(), meta.prefix() + offset);
        assert_eq!(split.range().len() + offset, payload);
        assert_eq!(split.padding().len(), usize::from(pad));
        assert_eq!(split.size(), envelope.size());
    }
}
