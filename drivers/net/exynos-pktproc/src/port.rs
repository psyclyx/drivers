//! Channel-addressed raw IP datagrams and optional receive coalescing.
//!
//! linux: cpif_build_skb_gro. Hardware keeps the IP and transport headers
//! on the first segment. Subsequent descriptors carry only payload.
use crate::{Controller, Error, Fault, Invalid, Result};
use cpif::pktproc::{Lro, Rx, Status};
use hw::{Barrier, ByteSource, DmaBuffer};
use ipc::Datagram;
use raw_ip::{Checksum, Headers, Segment};

/// Local identity of a queue completion. The sequence is independent of
/// the ring size so discarding a whole lap cannot reconnect an aggregate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct Position {
    pub(crate) generation: u64,
    pub(crate) queue: u8,
    pub(crate) sequence: u64,
}
impl Position {
    pub(crate) fn follows(self, prior: Self) -> bool {
        self.generation == prior.generation
            && self.queue == prior.queue
            && prior.sequence.checked_add(1) == Some(self.sequence)
    }
}
#[derive(Clone, Copy, Debug)]
struct Group {
    position: Position,
    channel: u8,
    len: usize,
    index: u16,
    bytes: u32,
}
/// Retained IP and transport headers of one active aggregate.
/// Use one splitter per queue. Reset it after queue restart or a drop.
pub struct Splitter<'a> {
    template: &'a mut [u8],
    group: Option<Group>,
}
impl<'a> Splitter<'a> {
    /// Header storage including TCP options or IPv6 extensions.
    pub const fn new(template: &'a mut [u8]) -> Self {
        Self {
            template,
            group: None,
        }
    }
    /// Whether another segment is expected.
    pub const fn pending(&self) -> bool {
        self.group.is_some()
    }
    /// Drop partial header state.
    pub fn reset(&mut self) {
        self.group = None;
    }

    fn first(
        &mut self,
        position: Position,
        descriptor: Rx,
        slot: &(impl ByteSource + ?Sized),
        dst: &mut [u8],
    ) -> Result<usize> {
        if self.pending() {
            return Err(Fault::Sequence.into());
        }
        let h = Headers::template(slot).map_err(Fault::Header)?;
        let len = h.header_len();
        if self.template.len() < len {
            return Err(Invalid::Buffer(len).into());
        }
        let n = copy_into(slot, dst)?;
        let (header, body) = dst[..n].split_at_mut(len);
        self.template[..len].copy_from_slice(header);
        raw_ip::rewrite(
            header,
            body,
            Segment {
                last: false,
                checksum: Checksum::Preserve,
                ..Segment::SINGLE
            },
        )
        .map_err(Fault::Header)?;
        self.group = Some(Group {
            position,
            channel: descriptor.channel,
            len,
            index: 1,
            bytes: (n - len) as u32,
        });
        Ok(n)
    }
    fn next(
        &mut self,
        position: Position,
        descriptor: Rx,
        slot: &(impl ByteSource + ?Sized),
        dst: &mut [u8],
        last: bool,
    ) -> Result<usize> {
        let group = self.group.ok_or(Fault::Sequence)?;
        if !position.follows(group.position) || group.channel != descriptor.channel {
            return Err(Fault::Sequence.into());
        }
        let n = group.len + slot.len();
        if dst.len() < n {
            return Err(Invalid::Buffer(n).into());
        }
        let part = Segment {
            id: group.index,
            offset: group.bytes,
            last,
            checksum: Checksum::Preserve,
        };
        let new = if last {
            None
        } else {
            Some(Group {
                position,
                index: group.index.checked_add(1).ok_or(Fault::Sequence)?,
                bytes: group
                    .bytes
                    .checked_add(slot.len() as u32)
                    .ok_or(Fault::Sequence)?,
                ..group
            })
        };
        let size =
            raw_ip::segment(&self.template[..group.len], slot, part, dst).map_err(Fault::Header)?;
        self.group = new;
        Ok(size)
    }
}
fn copy_into(slot: &(impl ByteSource + ?Sized), dst: &mut [u8]) -> Result<usize> {
    let n = slot.len();
    slot.read_into(0, dst.get_mut(..n).ok_or(Invalid::Buffer(n))?);
    Ok(n)
}
pub(crate) fn copy(
    position: Position,
    descriptor: Rx,
    slot: &(impl ByteSource + ?Sized),
    split: Option<&mut Splitter<'_>>,
    dst: &mut [u8],
) -> Result<usize> {
    let flags = descriptor.lro;
    let sequence = flags.0 & (Lro::FIRST | Lro::MIDDLE | Lro::LAST).0;
    if sequence == 0 {
        if split.is_some_and(|s| s.pending()) {
            return Err(Fault::Sequence.into());
        }
        return copy_into(slot, dst);
    }
    let split = split.ok_or(Invalid::Splitter)?;
    // A software checksum generated from unchecked aggregate bytes
    // cannot establish their original integrity. CP reports checksum
    // validation on the first descriptor, with failure bits per slot.
    let status = descriptor.status;
    if (flags.contains(Lro::FIRST) && !status.checksum_ok())
        || status.intersects(Status::TCPCF | Status::IPCSF | Status::IGNR)
    {
        return Err(Fault::Checksum(status.0).into());
    }
    if flags == Lro::ON.with(Lro::FIRST) {
        split.first(position, descriptor, slot, dst)
    } else if sequence == Lro::MIDDLE.0 || sequence == Lro::LAST.0 {
        split.next(position, descriptor, slot, dst, sequence == Lro::LAST.0)
    } else {
        Err(Fault::Sequence.into())
    }
}

/// A datagram endpoint for one receive queue and all configured uplinks.
/// The address is a raw IP channel, never a queue index.
pub struct Port<'a, 's, D, B: ?Sized> {
    controller: &'a mut Controller<D>,
    barrier: &'a B,
    queue: u8,
    splitter: Option<&'a mut Splitter<'s>>,
}
impl<D: DmaBuffer> Controller<D> {
    fn port_for<'a, 's, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
        queue: u8,
        splitter: Option<&'a mut Splitter<'s>>,
    ) -> Result<Port<'a, 's, D, B>> {
        self.running()?;
        if self.layout.rx(queue).is_none() && !(self.config.rx.is_none() && queue == 0) {
            return Err(Invalid::Queue(queue).into());
        }
        Ok(Port {
            controller: self,
            barrier: b,
            queue,
            splitter,
        })
    }
    /// Raw IP endpoint. Aggregated packets remain queued until consumed
    /// with a splitter or directly with [`Self::receive`].
    pub fn port<'a, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
        queue: u8,
    ) -> Result<Port<'a, 'static, D, B>> {
        self.port_for(b, queue, None)
    }
    /// Raw IP endpoint that reconstructs individual datagrams from
    /// hardware aggregates. Keep `splitter` alive across polls.
    pub fn split_port<'a, 's, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
        queue: u8,
        splitter: &'a mut Splitter<'s>,
    ) -> Result<Port<'a, 's, D, B>> {
        self.port_for(b, queue, Some(splitter))
    }
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Datagram for Port<'_, '_, D, B> {
    type Address = u8;
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.controller.generation())
    }
    fn try_send_to(&mut self, channel: u8, bytes: &[u8]) -> Result<bool> {
        self.controller.send(self.barrier, channel, bytes)
    }
    fn try_recv_from(&mut self, dst: &mut [u8]) -> Result<Option<(u8, usize)>> {
        if self.controller.config.rx.is_none() {
            return Ok(None);
        }
        let queue = self.queue;
        let splitter = self.splitter.as_deref_mut();
        self.controller.receive(self.barrier, queue, |slot| {
            let descriptor = slot.descriptor();
            let bytes = copy(slot.position, descriptor, &slot, splitter, dst)?;
            Ok((descriptor.channel, bytes))
        })
    }
}
