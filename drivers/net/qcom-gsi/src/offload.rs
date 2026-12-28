//! External ring programming for Wi-Fi WDI2 and DWC3 xDCI. linux:
//! ipa3_connect_gsi_wdi_pipe, ipa3_wdi2_gsi_alloc_evt_ring,
//! ipa3_usb_request_xdci_channel and ipa3_xdci_start.
//!
//! The peer owns the actual rings, mappings and descriptor publications.
//! Pin them before setup. Stop peer publication before reset or release.
use crate::{
    Controller, EventRing, Invalid, Prefetch, QueueState, Result, Version,
    program::{ChannelImage, EventImage, Resource},
    regs::{ChannelContext as C, EventContext as E, Qos, read},
    row::Row,
    wire::overlap,
};
use hw::{Barrier, BusAddr, Diag, Hal, Mmio, Reg, Segment, lifecycle::enter};
/// Peer channel assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// GSI channel index.
    pub channel: u8,
    /// Associated event ring index.
    pub event: u8,
    /// Firmware prefetch mode.
    pub prefetch: Prefetch,
    /// Empty level threshold.
    pub threshold: u8,
}

/// xDCI uses one TRB ring shared by the event and transfer engines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Xdci {
    /// Pinned TRB ring including its Link TRB.
    pub trbs: Segment,
    /// USB to IPA.
    pub producer: bool,
    /// DWC3 DEPCMD register.
    pub command: BusAddr,
    /// DWC3 GEVNTCOUNT register.
    pub count: BusAddr,
    /// Buffer size in KiB.
    pub kilobytes: u8,
    /// Transfer resource from DWC3 Start Transfer.
    pub resource: u8,
}

impl Xdci {
    /// Channel scratch including the low 16 bits of the terminal TRB address.
    pub const fn scratch(&self) -> Option<[u32; 4]> {
        if !valid_ring(self.trbs, 16)
            || self.trbs.len < 48
            || self.trbs.len > 65536
            || self.command.0 >> 40 != 0
            || self.count.0 >> 40 != 0
            || !self.command.is_aligned(4)
            || !self.count.is_aligned(4)
            || self.kilobytes == 0
            || self.kilobytes >= 32
            || self.resource >= 128
        {
            return None;
        }
        Some([
            ((self.trbs.end() - 16) as u32 & 0xffff)
                | ((self.resource as u32) << 20)
                | ((self.kilobytes as u32) << 27),
            self.command.0 as u32,
            (self.command.0 >> 32) as u32,
            0,
        ])
    }
    /// Channel empty test including rollover at the Link TRB. The snapshot
    /// is meaningful only with peer publication suspended.
    pub fn empty(&self, p: Pointers) -> bool {
        if self.producer {
            return p.read == p.write;
        }
        if self.scratch().is_none() {
            return false;
        }
        if p.write.0 == self.trbs.end() - 16 {
            p.event_read == self.trbs.addr
        } else {
            p.event_read == p.write
        }
    }
}
/// Wi-Fi receives packets for IPA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WifiRx {
    /// Wi-Fi RX ring read index word.
    pub read_index: BusAddr,
    /// Endpoint metadata register offset in dwords.
    pub metadata: u16,
    /// QMAP multiplexer identifier.
    pub mux: u8,
}

/// Wi-Fi data interface version 2 rings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wdi2 {
    /// Ready or TX descriptor ring.
    pub transfers: Segment,
    /// Completion or copy-engine ring.
    pub events: Segment,
    /// Event producer update word.
    pub write_index: BusAddr,
    /// Wi-Fi RX details for a producer, absent for a TX consumer.
    pub rx: Option<WifiRx>,
    /// Index update threshold, Linux uses eight.
    pub moderation: u8,
}

impl Wdi2 {
    const fn sizes(self) -> (u32, u32) {
        if self.rx.is_some() { (16, 8) } else { (8, 16) }
    }
    /// Channel scratch layout used from IPA 4.7.
    pub const fn scratch(&self) -> Option<[u32; 4]> {
        let (tx, ev) = self.sizes();
        if !valid_ring(self.transfers, tx)
            || !valid_ring(self.events, ev)
            || self.events.end().checked_add(ev as u64).is_none()
            || overlap(self.transfers, self.events)
            || self.moderation >= 32
            || !valid_index(self.write_index, self.transfers, self.events)
        {
            return None;
        }
        let n = self.events.len / ev;
        let limit = if n < (self.moderation as u32) {
            n
        } else {
            self.moderation as u32
        };
        let Some(rx) = self.rx else {
            return Some([0, 0, limit, 0]);
        };
        if rx.read_index.0 == self.write_index.0
            || !valid_index(rx.read_index, self.transfers, self.events)
        {
            return None;
        }
        Some([
            rx.read_index.0 as u32,
            (rx.read_index.0 >> 32) as u32,
            limit | ((rx.mux as u32) << 5) | ((rx.metadata as u32) << 16),
            0xffff,
        ])
    }
}
// The two peer index words are separate from the descriptor rings. The
// ring ranges have already been checked by the caller.
const fn valid_index(address: BusAddr, transfers: Segment, events: Segment) -> bool {
    let index = Segment::new(address, 4);
    address.is_aligned(4)
        && address.0.checked_add(4).is_some()
        && !overlap(index, transfers)
        && !overlap(index, events)
}
const fn valid_ring(s: Segment, elem: u32) -> bool {
    s.len >= 2 * elem
        && s.len < 1 << 20
        && s.len.is_multiple_of(elem)
        && s.addr.is_aligned(s.len.next_power_of_two() as u64)
        && s.addr.0.checked_add(s.len as u64).is_some()
}
/// Peripheral protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Peer {
    /// Wi-Fi WDI2.
    Wifi(Wdi2),
    /// DWC3 xDCI.
    Usb(Xdci),
}

impl Peer {
    const fn producer(self) -> bool {
        match self {
            Self::Wifi(c) => c.rx.is_some(),
            Self::Usb(c) => c.producer,
        }
    }
    const fn protocol(self) -> u32 {
        match self {
            Self::Wifi(_) => 4,
            Self::Usb(_) => 3,
        }
    }
    const fn sizes(self) -> (u32, u32) {
        match self {
            Self::Wifi(c) => c.sizes(),
            Self::Usb(_) => (16, 16),
        }
    }
    const fn transfers(self) -> Segment {
        match self {
            Self::Wifi(c) => c.transfers,
            Self::Usb(c) => c.trbs,
        }
    }
    const fn scratch(self) -> Option<[u32; 4]> {
        match self {
            Self::Wifi(c) => c.scratch(),
            Self::Usb(c) => c.scratch(),
        }
    }
}
/// Hardware ring cursors sampled once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pointers {
    /// Transfer consumer.
    pub read: BusAddr,
    /// Transfer producer.
    pub write: BusAddr,
    /// Event consumer in GSI naming.
    pub event_read: BusAddr,
    /// Event producer in GSI naming.
    pub event_write: BusAddr,
}

/// Doorbell addresses in the peer's domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Doorbells {
    /// Channel doorbell.
    pub transfer: BusAddr,
    /// Event doorbell.
    pub event: BusAddr,
}

/// Two device-owned rings and their reserved GSI resources.
#[derive(Debug)]
pub struct Offload {
    link: Link,
    peer: Peer,
    state: QueueState,
}
impl Offload {
    /// Validate external mappings without taking ownership from the caller.
    pub fn new(link: Link, peer: Peer) -> Result<Self> {
        if link.channel >= 32 || link.event >= 32 {
            return Err(Invalid::Index.into());
        }
        peer.scratch().ok_or(Invalid::Ring)?;
        Ok(Self {
            link,
            peer,
            state: QueueState::New,
        })
    }
    /// Current ownership.
    pub const fn state(&self) -> QueueState {
        self.state
    }
    /// Active mapping and scratch parameters.
    pub const fn peer(&self) -> Peer {
        self.peer
    }
    /// Compute peer-visible doorbell addresses from its GSI 2.11 aperture base.
    pub fn doorbells(&self, base: BusAddr) -> Result<Doorbells> {
        self.doorbells_for(Version::V2_11, base)
    }
    /// Compute peer-visible doorbell addresses for one register generation.
    pub fn doorbells_for(&self, version: Version, base: BusAddr) -> Result<Doorbells> {
        let row = version.row();
        if !base.is_aligned(4) || base.0.checked_add(version.aperture() as u64).is_none() {
            return Err(Invalid::Address.into());
        }
        Ok(Doorbells {
            transfer: base.offset(row.ch_db.at(self.link.channel as usize, 8).offset as u64),
            event: base.offset(row.ev_db.at(self.link.event as usize, 8).offset as u64),
        })
    }
    /// Program the peer's event and transfer contexts.
    pub async fn setup<M: Mmio>(&mut self, c: &mut Controller<M>, h: &impl Hal) -> Result<()> {
        c.setup_group(h, self).await
    }
    /// Permit the peer to submit descriptors.
    pub async fn start<M: Mmio>(&mut self, c: &mut Controller<M>, h: &impl Hal) -> Result<()> {
        c.start_group(h, self).await
    }
    /// Halt at a transfer or doorbell boundary.
    pub async fn stop<M: Mmio>(
        &mut self,
        c: &mut Controller<M>,
        h: &impl Hal,
        doorbell: bool,
    ) -> Result<()> {
        c.stop_group(h, self, doorbell).await
    }
    /// Reset and reprogram with the current scratch parameters.
    pub async fn reset<M: Mmio>(&mut self, c: &mut Controller<M>, h: &impl Hal) -> Result<()> {
        c.reset_group(h, self, false).await
    }
    /// Stop and deallocate both contexts.
    pub async fn release<M: Mmio>(&mut self, c: &mut Controller<M>, h: &impl Hal) -> Result<()> {
        c.reset_group(h, self, true).await
    }
    /// Invalidate this assignment after a confirmed external GSI reset.
    pub fn lost(&mut self, h: &impl Diag) {
        enter(h, &mut self.state, QueueState::Released);
    }
    fn check<M: Mmio>(&self, c: &Controller<M>) -> Result<()> {
        if !matches!(
            self.state,
            QueueState::Ready | QueueState::Paused | QueueState::Running
        ) || self.channels() & c.channels == 0
            || c.events & (1 << self.link.event) == 0
        {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Update a WDI2 uplink metadata route while retaining the threshold.
    pub fn set_mux<M: Mmio>(
        &mut self,
        c: &mut Controller<M>,
        metadata: u16,
        mux: u8,
    ) -> Result<()> {
        self.check(c)?;
        let Peer::Wifi(w) = &mut self.peer else {
            return Err(Invalid::Protocol.into());
        };
        let rx = w.rx.as_mut().ok_or(Invalid::Protocol)?;
        rx.metadata = metadata;
        rx.mux = mux;
        c.m.write(
            c.row
                .ch_scratch
                .at(2, 4)
                .at(self.link.channel as usize, 128),
            w.scratch().ok_or(Invalid::Ring)?[2],
        );
        read(&c.m, c.row.status)?;
        Ok(())
    }
    /// Record the DWC3 transfer resource before a channel start.
    pub fn set_resource<M: Mmio>(&mut self, c: &mut Controller<M>, resource: u8) -> Result<()> {
        self.check(c)?;
        if self.state == QueueState::Running || resource >= 128 {
            return Err(Invalid::State.into());
        }
        let Peer::Usb(usb) = &mut self.peer else {
            return Err(Invalid::Protocol.into());
        };
        usb.resource = resource;
        c.m.write(
            c.row.ch_scratch.at(self.link.channel as usize, 128),
            usb.scratch().ok_or(Invalid::Ring)?[0],
        );
        read(&c.m, c.row.status)?;
        Ok(())
    }
    /// Capture both cursor pairs. Validated rings have a constant address high word.
    pub fn pointers<M: Mmio>(&self, c: &Controller<M>) -> Result<Pointers> {
        self.check(c)?;
        let addr = |reg: Reg<u32>, id: u8| -> Result<BusAddr> {
            let low = read(&c.m, reg.at(id as usize, 128))?;
            let high = c.m.read(reg.at(1, 4).at(id as usize, 128));
            Ok(BusAddr((u64::from(high) << 32) | u64::from(low)))
        };
        let p = Pointers {
            read: addr(c.row.ch.at(4, 4), self.link.channel)?,
            write: addr(c.row.ch.at(6, 4), self.link.channel)?,
            event_read: addr(c.row.ev.at(4, 4), self.link.event)?,
            event_write: addr(c.row.ev.at(6, 4), self.link.event)?,
        };
        read(&c.m, c.row.status)?;
        Ok(p)
    }
}
impl Resource for Offload {
    fn event(&self) -> EventRing {
        let id = self.link.event;
        match self.peer {
            Peer::Usb(_) => EventRing {
                id,
                ticks: 0,
                count: 0,
                enabled: false,
            },
            Peer::Wifi(_) => EventRing {
                enabled: false,
                ..EventRing::new(id)
            },
        }
    }
    fn channels(&self) -> u32 {
        1 << self.link.channel
    }
    fn state(&mut self) -> &mut QueueState {
        &mut self.state
    }
    fn needs_reap(&self) -> bool {
        false
    }
    // The phone with GSI 5.5 attaches Wi-Fi through WDI3, so the WDI2
    // scratch layout has no confirmed form there.
    fn supports(&self, version: Version) -> bool {
        version == Version::V2_11 || matches!(self.peer, Peer::Usb(_))
    }
    fn initialize(&mut self, m: &impl Mmio, row: &Row, b: &impl Barrier) {
        let id = self.link.event as usize;
        let size = self.peer.sizes().1;
        let (region, update, scratch) = match self.peer {
            Peer::Wifi(w) => (w.events, w.write_index.0, [u32::from(w.moderation), 0]),
            Peer::Usb(usb) => (
                Segment::new(usb.trbs.addr, usb.trbs.len - 16),
                0,
                [usb.count.0 as u32, (usb.count.0 >> 32) as u32],
            ),
        };
        let image = EventImage {
            config: self.event(),
            context: E(0)
                .with(E::PROTOCOL, self.peer.protocol())
                .with(E::INTERRUPT, 1)
                .with(E::SIZE, size),
            region,
            update,
            msi: 0,
            vector: 0,
        };
        image.write(m, row);
        m.write(row.ev_scratch.at(id, 128), scratch[0]);
        m.write(row.ev_scratch.at(1, 4).at(id, 128), scratch[1]);
        if matches!(self.peer, Peer::Wifi(_)) {
            // linux: gsi_prime_evt_ring_wdi uses max_num_elem + 2.
            image.prime(m, row, b, region.end() + u64::from(size));
        }
    }
    fn program(&mut self, m: &impl Mmio, row: &Row, id: u8) -> Result<()> {
        let producer = self.peer.producer();
        let context = C(0)
            .with(C::PROTOCOL, self.peer.protocol())
            .with(C::DIRECTION, u32::from(producer))
            .with(C::EVENT, u32::from(self.link.event))
            .with(C::SIZE, self.peer.sizes().0);
        let qos = Qos(0)
            .with(Qos::PREFETCH, self.link.prefetch as u32)
            .with(Qos::THRESHOLD, u32::from(self.link.threshold));
        let qos = match self.peer {
            Peer::Wifi(_) => qos.with(Qos::DB_ENGINE, 1).with(Qos::WEIGHT, 1),
            Peer::Usb(_) => qos
                .with(Qos::BYTES, 1)
                .with(Qos::WEIGHT, if producer { 4 } else { 5 }),
        };
        ChannelImage {
            id,
            context,
            region: self.peer.transfers(),
            qos: qos.0,
            scratch: self.peer.scratch().ok_or(Invalid::Ring)?,
        }
        .write(m, row);
        Ok(())
    }
    fn high(&self, _: u8) -> u32 {
        (self.peer.transfers().addr.0 >> 32) as u32
    }
}
