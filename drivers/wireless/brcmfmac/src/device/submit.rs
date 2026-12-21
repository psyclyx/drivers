//! Ownership of packet IDs and asynchronous flow control.
//! linux: `dhd_msgbuf.c` dhd_prot_rxbufpost, dhd_prot_ioctl,
//! dhd_prot_flow_ring_create, dhd_prot_flow_ring_delete,
//! dhd_prot_flow_ring_flush and dhd_prot_txdata.
use super::{Device, Ioctl};
use crate::{
    Command, Features, FlowKey, Invalid, Result, Unsupported,
    wire::{
        ipc::addressable,
        message::{Cursor, Submission, kind},
        post::{Checksum, Extra, HostFrame},
    },
};
use hw::{Barrier, DmaBuffer, Mmio, Segment};

/// Class of a device-write payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Buffer {
    /// Ethernet receive buffer including DMA headroom.
    Receive,
    /// Firmware event including DMA headroom.
    Event,
    /// Control request response.
    Response,
}

/// Description of one outstanding packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Packet {
    /// Device writes to this posted segment.
    Posted {
        /// Destination class.
        buffer: Buffer,
        /// Caller-provided mapping.
        segment: Segment,
        /// Caller-owned identifier.
        cookie: u64,
    },
    /// Device reads this payload on a flow.
    Transmit {
        /// Flow ID.
        flow: u16,
        /// Mapped payload. With [`HostFrame`], includes the 802.3 prefix.
        segment: Segment,
        /// Caller-owned identifier.
        cookie: u64,
    },
}

/// Host storage for a single outstanding packet ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot(pub(super) Option<Packet>);
impl Slot {
    /// Initial storage value.
    pub const EMPTY: Self = Self(None);
    /// Mappings still outstanding. Use for reclamation after shutdown.
    pub const fn packet(&self) -> Option<Packet> {
        self.0
    }
}

/// A flow transition completes through a control message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowState {
    /// Unused and reusable.
    Free,
    /// Waiting for a create response.
    Creating,
    /// TX enabled.
    Open,
    /// Waiting for queued packets to be flushed.
    Flushing,
    /// Waiting for a delete response.
    Deleting,
    /// Deleted but still awaiting earlier TX completions.
    Draining,
    /// Waiting for idle suspension.
    Suspending,
    /// Idle.
    Suspended,
    /// Waiting for resume.
    Resuming,
}
/// Caller storage for a dynamic TX flow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flow {
    pub(super) state: FlowState,
    pub(super) key: Option<FlowKey>,
    pub(super) cursor: Cursor,
    pub(super) inflight: u16,
}
impl Flow {
    /// Unused ring.
    pub const EMPTY: Self = Self {
        state: FlowState::Free,
        key: None,
        cursor: Cursor::FIRST,
        inflight: 0,
    };
    /// Current transition.
    pub const fn state(&self) -> FlowState {
        self.state
    }
    /// Configured endpoints and traffic class.
    pub const fn key(&self) -> Option<FlowKey> {
        self.key
    }
    /// Submitted frames whose completions have not been consumed.
    pub const fn inflight(&self) -> u16 {
        self.inflight
    }
    pub(super) const fn busy(&self) -> bool {
        self.inflight != 0
            || !matches!(
                self.state,
                FlowState::Free | FlowState::Open | FlowState::Suspended
            )
    }
}

enum Frame<'a> {
    Ethernet(&'a eth::frame::Header, u8, Option<Checksum>),
    Host(HostFrame, u8),
    Radio(&'a wondertap::Tx<'a>),
}

impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    /// Outstanding mappings, including errored entries retained for
    /// shutdown. The packet ID is one-based.
    pub fn outstanding(&self) -> impl Iterator<Item = (u32, Packet)> + '_ {
        self.slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.0.map(|packet| (i as u32 + 1, packet)))
    }
    /// Outstanding command, transaction and input DMA acknowledgement.
    pub fn command(&self) -> Option<(Command, u16, bool)> {
        self.ioctl
            .map(|io| (io.command, io.transaction, io.acknowledged))
    }
    /// Number of posted receive, event or response buffers.
    pub const fn posted(&self, buffer: Buffer) -> u16 {
        self.counts[buffer as usize]
    }
    /// Look up a device flow ID. The first usable ID is two.
    pub fn flow(&self, id: u16) -> Option<&Flow> {
        self.flows.get(usize::from(id.checked_sub(2)?))
    }
    fn free_slots(&self) -> impl Iterator<Item = usize> + '_ {
        (self.next..self.slots.len())
            .chain(0..self.next)
            .filter(|&i| self.slots[i].0.is_none())
    }
    fn free_slot(&self) -> Result<usize> {
        self.free_slots()
            .next()
            .ok_or_else(|| Invalid::Token.into())
    }
    fn commit(&mut self, index: usize, packet: Packet) {
        self.slots[index] = Slot(Some(packet));
        self.next = if index + 1 == self.slots.len() {
            0
        } else {
            index + 1
        };
    }
    pub(super) fn segment(&self, segment: Segment) -> Result<()> {
        if segment.len > u32::from(u16::MAX)
            || !addressable(segment.addr.0, segment.len as usize, self.ctrl.cfg.dma_bits)
        {
            return Err(Invalid::Dma.into());
        }
        // Never let a packet, event or control command alias a live
        // descriptor, index, or firmware halt indication.
        let arena = self.layout()?.arena;
        let base = self.dma.bus_addr().0;
        if segment.addr.0 <= base + (arena.bytes() as u64 - 1)
            && base <= segment.addr.0 + (u64::from(segment.len) - 1)
        {
            return Err(Invalid::Dma.into());
        }
        Ok(())
    }
    pub(super) fn interface(&self, id: u8) -> Result<()> {
        let limit = self.active()?.shared.interfaces;
        if limit != 0 && u16::from(id) >= limit {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
    /// Post one mapped writable buffer. Synchronize for device access
    /// before posting. On success the device owns it through completion.
    /// Returns a protocol packet ID.
    pub fn post(
        &mut self,
        h: &(impl Barrier + ?Sized),
        buffer: Buffer,
        segment: Segment,
        cookie: u64,
    ) -> Result<u32> {
        let shared = &self.active()?.shared;
        self.segment(segment)?;
        let (kind, ring, max, minimum) = match buffer {
            Buffer::Receive => (kind::RX, 1, shared.max_rx, u32::from(shared.rx_offset) + 14),
            Buffer::Event => (kind::EVENT, 0, 32, u32::from(shared.rx_offset) + 1),
            Buffer::Response => (
                kind::RESPONSE,
                0,
                8,
                self.ioctl.map_or(1, |io| u32::from(io.command.output)),
            ),
        };
        if segment.len < minimum {
            return Err(Invalid::Dma.into());
        }
        if self.posted(buffer) >= max {
            return Err(Invalid::Full.into());
        }
        let slot = self.free_slot()?;
        let id = slot as u32 + 1;
        self.submit(h, ring, Submission::post(kind, id, segment))?;
        self.commit(
            slot,
            Packet::Posted {
                buffer,
                segment,
                cookie,
            },
        );
        self.counts[buffer as usize] += 1;
        Ok(id)
    }

    /// Supply two synchronized receive buffers in one RXPOST.
    /// Validation and packet-ID reservation cover both buffers before
    /// writing the descriptor. A failure leaves both with the caller.
    /// Continue using [Self::post] for single buffers.
    pub fn post_pair(
        &mut self,
        h: &(impl Barrier + ?Sized),
        buffers: [(Segment, u64); 2],
    ) -> Result<[u32; 2]> {
        let setup = self.active()?;
        if !setup.limits.modes().contains(crate::Aggregation::POST) {
            return Err(Unsupported::Ipc.into());
        }
        let buffer = Buffer::Receive;
        if setup.shared.max_rx.saturating_sub(self.posted(buffer)) < 2 {
            return Err(Invalid::Full.into());
        }
        let segments = buffers.map(|(s, _)| s);
        for segment in segments {
            self.segment(segment)?;
            if segment.len < u32::from(setup.shared.rx_offset) + 14 {
                return Err(Invalid::Dma.into());
            }
        }
        let slots = {
            let mut free = self.free_slots();
            [
                free.next().ok_or(Invalid::Token)?,
                free.next().ok_or(Invalid::Token)?,
            ]
        };
        let ids = slots.map(|slot| slot as u32 + 1);
        self.submit(h, 1, crate::wire::aggregate::pair(ids, segments)?)?;
        for (index, (segment, cookie)) in slots.into_iter().zip(buffers) {
            self.commit(
                index,
                Packet::Posted {
                    buffer,
                    segment,
                    cookie,
                },
            );
        }
        self.counts[buffer as usize] += 2;
        Ok(ids)
    }

    /// Submit a command. At least one response buffer must be posted.
    /// All posted response buffers must accommodate the requested
    /// length. Keep input mapped through ACK.
    pub fn ioctl(&mut self, h: &(impl Barrier + ?Sized), command: Command) -> Result<u16> {
        self.interface(command.interface)?;
        if self.ioctl.is_some() || self.direct.pending() {
            return Err(Invalid::Busy.into());
        }
        if !command.input.is_empty() {
            self.segment(command.input)?;
        }
        let too_short = self.slots.iter().any(|slot| match slot.packet() {
            Some(Packet::Posted {
                buffer: Buffer::Response,
                segment,
                ..
            }) => segment.len < u32::from(command.output),
            _ => false,
        });
        if self.posted(Buffer::Response) == 0 || too_short {
            return Err(Invalid::Command.into());
        }
        let transaction = self.transaction.wrapping_add(1);
        self.submit(h, 0, Submission::ioctl(command, transaction))?;
        self.transaction = transaction;
        self.ioctl = Some(Ioctl {
            command,
            transaction,
            acknowledged: false,
        });
        Ok(transaction)
    }

    /// Start a dynamic TX ring. Return the device flow ID. Wait for the
    /// creation response before transmitting.
    pub fn create(&mut self, h: &(impl Barrier + ?Sized), key: FlowKey) -> Result<u16> {
        self.interface(key.interface)?;
        if key.tid > 7 || self.flows.iter().any(|f| f.key == Some(key)) {
            return Err(Invalid::Flow.into());
        }
        let i = self
            .flows
            .iter()
            .position(|f| f.state == FlowState::Free)
            .ok_or(Invalid::Full)?;
        let id = i as u16 + 2;
        let ring = id + 3;
        let setup = self.layout()?;
        let (offset, depth, _) = setup.arena.ring(ring).ok_or(Invalid::Flow)?;
        let art = self
            .art
            .filter(|(binding, _)| binding.interface == key.interface);
        if self.art_busy || self.direct.pending() || (self.art.is_some() && art.is_none()) {
            return Err(Invalid::Busy.into());
        }
        if let Some((_, profile)) = art
            && (key.source != profile.mac
                || key.destination.is_zero()
                || key.destination == profile.mac
                || key.destination == profile.bssid)
        {
            return Err(Invalid::Flow.into());
        }
        let msg = Submission::create_extended(
            id,
            key,
            depth,
            self.dma.bus_addr_at(offset),
            setup.arena.tags(),
            art.is_some(),
        );
        // Only reset our write index. Firmware owns the read index.
        if setup.shared.features.contains(Features::DMA_INDEX) {
            let at = setup.host_index(ring, true);
            self.dma.write_u16_le(at, 0);
            self.dma.sync_for_device(at, 2);
        } else {
            self.ctrl.put16(setup.tcm_index(ring, true), 0);
        }
        self.submit(h, 0, msg)?;
        self.flows[i] = Flow {
            key: Some(key),
            state: FlowState::Creating,
            ..Flow::EMPTY
        };
        Ok(id)
    }
    fn transition(&mut self, h: &(impl Barrier + ?Sized), id: u16, kind: u8) -> Result<()> {
        let shared = &self.active()?.shared;
        let flow = self.flow(id).ok_or(Invalid::Flow)?;
        let flow_state = match (kind, flow.state) {
            (kind::FLUSH, FlowState::Open) => FlowState::Flushing,
            (kind::DELETE, FlowState::Open) => FlowState::Deleting,
            (kind::SUSPEND, FlowState::Open) if flow.inflight == 0 => {
                if !shared.features.contains(Features::IDLE_FLOW) {
                    return Err(Unsupported::Ipc.into());
                }
                FlowState::Suspending
            }
            (kind::RESUME, FlowState::Suspended) => FlowState::Resuming,
            _ => return Err(Invalid::Flow.into()),
        };
        let interface = flow.key.ok_or(Invalid::Flow)?.interface;
        self.submit(h, 0, Submission::flow(kind, interface, id))?;
        self.flows[usize::from(id - 2)].state = flow_state;
        Ok(())
    }
    /// Flush frames queued for the given open ring.
    pub fn flush(&mut self, h: &(impl Barrier + ?Sized), id: u16) -> Result<()> {
        self.transition(h, id, kind::FLUSH)
    }
    /// Delete a ring. Outstanding packets remain owned by firmware
    /// until TX completion, even if the delete response arrives first.
    pub fn delete(&mut self, h: &(impl Barrier + ?Sized), id: u16) -> Result<()> {
        self.transition(h, id, kind::DELETE)
    }
    /// Park an idle ring when supported by firmware.
    pub fn suspend_flow(&mut self, h: &(impl Barrier + ?Sized), id: u16) -> Result<()> {
        self.transition(h, id, kind::SUSPEND)
    }
    /// Reactivate a parked ring.
    pub fn resume_flow(&mut self, h: &(impl Barrier + ?Sized), id: u16) -> Result<()> {
        self.transition(h, id, kind::RESUME)
    }
    /// Send one frame on an open flow. Supply the Ethernet header
    /// separately and map only the following payload bytes.
    pub fn transmit(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u16,
        header: &eth::frame::Header,
        priority: u8,
        payload: Segment,
        cookie: u64,
    ) -> Result<u32> {
        self.send_packet(
            h,
            id,
            Frame::Ethernet(header, priority, None),
            payload,
            cookie,
        )
    }
    /// Send a complete IP datagram whose transport field contains the
    /// pseudo-header checksum seed. The [`Checksum`] must have been
    /// derived from the bytes mapped by `payload`.
    pub fn transmit_checksum(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u16,
        header: &eth::frame::Header,
        priority: u8,
        payload: (Segment, Checksum),
        cookie: u64,
    ) -> Result<u32> {
        self.send_packet(
            h,
            id,
            Frame::Ethernet(header, priority, Some(payload.1)),
            payload.0,
            cookie,
        )
    }
    /// Submit a host-prepared 802.3 and LLC/SNAP frame after
    /// [`super::station::Session::discover_offloads`]. The inline
    /// work-item header retains the original Ethernet II type.
    pub fn transmit_llc(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u16,
        frame: HostFrame,
        priority: u8,
        cookie: u64,
    ) -> Result<u32> {
        self.send_packet(h, id, Frame::Host(frame, priority), frame.segment(), cookie)
    }
    /// Send QoS data on the bound Wondertap interface. Map only
    /// [`wondertap::Tx::body`] as `payload`. Use the same cookie and
    /// completion contract as [`Self::transmit`].
    pub fn transmit_art(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u16,
        frame: &wondertap::Tx<'_>,
        payload: Segment,
        cookie: u64,
    ) -> Result<u32> {
        self.send_packet(h, id, Frame::Radio(frame), payload, cookie)
    }
    fn send_packet(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u16,
        frame: Frame<'_>,
        payload: Segment,
        cookie: u64,
    ) -> Result<u32> {
        let tags = self.active()?.arena.tags();
        self.segment(payload)?;
        let key = self
            .flow(id)
            .filter(|f| f.state == FlowState::Open)
            .and_then(Flow::key)
            .ok_or(Invalid::Flow)?;
        let art = self
            .art
            .filter(|(binding, _)| binding.interface == key.interface);
        let slot = self.free_slot()?;
        let ticket = slot as u32 + 1;
        let (msg, extra) = match (frame, art) {
            (Frame::Ethernet(header, priority, checksum), None) if priority <= 7 => {
                let extra = match checksum {
                    None => Extra::EMPTY,
                    Some(c) if c.matches(header, payload.len) => Extra::checksum(c, tags)?,
                    Some(_) => return Err(Invalid::Frame.into()),
                };
                (
                    Submission::tx(key.interface, ticket, &header.encode(), priority, payload),
                    extra,
                )
            }
            (Frame::Host(frame, priority), None) if priority <= 7 => {
                if !self.offloads.host_llc {
                    return Err(Unsupported::Ipc.into());
                }
                let extra = match frame.checksum {
                    Some(checksum) => Extra::checksum(checksum, tags)?,
                    None => Extra::EMPTY,
                };
                let mut msg = Submission::tx(
                    key.interface,
                    ticket,
                    &frame.header.encode(),
                    priority,
                    payload,
                );
                msg.0[22] |= 0x10;
                (msg, extra)
            }
            (Frame::Radio(tx), Some((binding, profile))) => {
                if self.art_busy
                    || tx.binding() != binding
                    || tx.destination() != key.destination
                    || tx.body().len() != payload.len as usize
                    || tx.tid() & 7 != key.tid
                    || tx.header()[10..16] != profile.mac.0
                    || tx.header()[16..22] != profile.bssid.0
                    || (tx.aggregated() && !profile.features.contains(wondertap::Features::AMSDU))
                {
                    return Err(Invalid::Frame.into());
                }
                let mut msg = Submission::tx(key.interface, ticket, &[0; 14], key.tid, payload);
                if self.offloads.host_llc {
                    msg.0[22] |= 0x10;
                }
                msg.0[44] = 0x80;
                (msg, Extra::art(tx, tags)?)
            }
            _ => return Err(Invalid::Frame.into()),
        };
        self.submit_extra(h, id + 3, msg, &extra)?;
        self.commit(
            slot,
            Packet::Transmit {
                flow: id,
                segment: payload,
                cookie,
            },
        );
        self.flows[usize::from(id - 2)].inflight += 1;
        Ok(ticket)
    }
}
