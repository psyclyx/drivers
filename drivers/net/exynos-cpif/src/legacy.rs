//! Legacy queue cursor ownership.
//!
//! linux: link_device_memory_legacy.c init_legacy_link,
//! xmit_to_legacy_link, recv_from_legacy_link. A ring of size N holds
//! up to N - 1 bytes. AP owns TX head and RX tail. CP owns TX tail
//! and RX head. A repeated IRQ need not imply cursor movement.
mod rx;
mod tx;
use crate::{
    Capabilities, Controller, Error, Fault, Invalid, Pair, Result, State,
    map::{ACCESS, MAGIC},
};
use cpif::{Flags, Kind, Mode, Sequence};
use hw::{Barrier, DmaBuffer, Fence};
pub use tx::Transfer;

/// Physical legacy lane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Lane {
    /// Formatted, OEM and WFS0 traffic.
    Formatted,
    /// Raw, file, GNSS, boot and dump traffic.
    Raw,
    /// Optional QoS raw lane.
    Priority,
}
impl Lane {
    pub(crate) const ALL: [Self; 3] = [Self::Formatted, Self::Raw, Self::Priority];
    const fn send(self) -> Flags {
        match self {
            Self::Formatted => Flags::SEND_FMT,
            _ => Flags::SEND_RAW,
        }
    }
    const fn request(self) -> Flags {
        match self {
            Self::Formatted => Flags::REQ_ACK_FMT,
            _ => Flags::REQ_ACK_RAW,
        }
    }
    const fn response(self) -> Flags {
        match self {
            Self::Formatted => Flags::RES_ACK_FMT,
            _ => Flags::RES_ACK_RAW,
        }
    }
}

/// Byte counts from a validated two-way snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Occupancy {
    /// Published TX bytes still owned by CP.
    pub pending: u32,
    /// TX bytes available for publication.
    pub space: u32,
    /// RX bytes published by CP.
    pub received: u32,
}
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Cursors {
    pub(crate) tx: u32,
    pub(crate) consumed: u32,
    pub(crate) rx: u32,
    pub(crate) produced: u32,
}
pub(crate) struct Legacy {
    cursors: [Cursors; 3],
    sequence: [Sequence; 256],
    serial: u64,
    partial: [Option<(u64, u8)>; 3],
    pub(crate) requested: Flags,
    pub(crate) paused: bool,
}
impl Default for Legacy {
    fn default() -> Self {
        Self {
            cursors: [Cursors::default(); 3],
            sequence: [Sequence::default(); 256],
            serial: 0,
            partial: [None; 3],
            requested: Flags::NONE,
            paused: false,
        }
    }
}
pub(crate) fn distance(cap: u32, from: u32, to: u32) -> u32 {
    if to >= from {
        to - from
    } else {
        cap - (from - to)
    }
}
pub(crate) fn advance(cap: u32, off: u32, len: u32) -> u32 {
    let rest = cap - off;
    if len >= rest { len - rest } else { off + len }
}
impl Cursors {
    pub(crate) fn update(&mut self, p: Pair, consumed: u32, produced: u32) -> Result<Occupancy> {
        if consumed == u32::MAX || produced == u32::MAX {
            return Err(Error::Gone);
        }
        if consumed >= p.tx
            || distance(p.tx, self.consumed, consumed) > distance(p.tx, self.consumed, self.tx)
        {
            return Err(Fault::Cursor(consumed).into());
        }
        let space = p.rx - 1 - distance(p.rx, self.rx, self.produced);
        if produced >= p.rx || distance(p.rx, self.produced, produced) > space {
            return Err(Fault::Cursor(produced).into());
        }
        self.consumed = consumed;
        self.produced = produced;
        let pending = distance(p.tx, consumed, self.tx);
        Ok(Occupancy {
            pending,
            space: p.tx - 1 - pending,
            received: distance(p.rx, self.rx, produced),
        })
    }
}
impl<D: DmaBuffer> Controller<D> {
    /// Current modem network flow control request. Also apply this
    /// to packet-processor TX in the host's network scheduler.
    pub const fn paused(&self) -> bool {
        self.data.paused
    }
    pub(crate) fn class(&self, ch: u8) -> Option<Kind> {
        let extended = Capabilities(self.cfg.caps[0]).contains(Capabilities::EXTENDED);
        let kind = self.cfg.rx.protocol.classify(ch, extended)?;
        match self.mode {
            Mode::Boot if kind == Kind::Boot => Some(kind),
            Mode::Dump if kind.bootdump() => Some(kind),
            Mode::Ipc if !kind.bootdump() => Some(kind),
            _ => None,
        }
    }
    pub(crate) fn pair(&self, lane: Lane) -> Result<Pair> {
        let m = self.cfg.map;
        match lane {
            Lane::Formatted => Ok(m.fmt),
            Lane::Raw => Ok(m.raw),
            Lane::Priority => m.priority.ok_or(Invalid::Missing.into()),
        }
    }
    pub(crate) fn can_receive(&self) -> Result<()> {
        if !matches!(
            self.state,
            State::Boot
                | State::Dump
                | State::Ready
                | State::Announcing
                | State::Holding
                | State::Online
        ) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Check magic, access and both cursor pairs. Reject a CP tail
    /// beyond the bytes sent or an RX head overrunning unread data.
    pub fn occupancy(&mut self, b: &(impl Barrier + ?Sized), lane: Lane) -> Result<Occupancy> {
        self.can_receive()?;
        let p = self.pair(lane)?;
        if self.cfg.magic {
            self.check_word(MAGIC, self.cfg.rx.protocol.magic(self.mode))?;
            self.check_word(ACCESS, 1)?;
        }
        let s = self.data.cursors[lane as usize];
        self.check_word(p.cursors, s.tx)?;
        self.check_word(p.cursors + 12, s.rx)?;
        let consumed = self.get(p.cursors + 4);
        let produced = self.get(p.cursors + 8);
        b.fence(Fence::DmaRead);
        self.data.cursors[lane as usize].update(p, consumed, produced)
    }
    /// Host or peer work keeps the link awake. Also check the packet
    /// processor and controller-specific power conditions before sleep.
    pub fn busy(&mut self, b: &(impl Barrier + ?Sized)) -> Result<bool> {
        self.can_receive()?;
        if self.pending() || self.data.partial.iter().any(Option::is_some) {
            return Ok(true);
        }
        for lane in Lane::ALL {
            if lane == Lane::Priority && self.cfg.map.priority.is_none() {
                continue;
            }
            let o = self.occupancy(b, lane)?;
            if o.pending != 0 || o.received != 0 {
                return Ok(true);
            }
        }
        Ok(false)
    }
    fn commit(&mut self, b: &(impl Barrier + ?Sized), off: u32, cursor: u32) {
        b.fence(Fence::DmaWrite);
        self.put(off, cursor);
        b.fence(Fence::Full);
    }
}
