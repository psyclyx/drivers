//! Join status and link events carry different parts of each record.
//! Validate a whole snapshot before making any part visible.
use super::{Config, LINKS};
use crate::{
    Invalid, Result,
    wire::wl::{
        channel,
        event::{Event, Kind},
    },
};
use eth::MacAddr;
use hw::ByteSource;
use wlan::Definition;

/// Firmware interface and BSS configuration indices assigned to a link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Dongle interface index.
    pub interface: u8,
    /// BSS configuration index.
    pub bss: u8,
}

/// Link power in status v2, independent of the PCIe power state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Power {
    /// No status or unspecified.
    Unknown,
    /// Awake.
    Active,
    /// Power management enabled.
    Save,
    /// Dormant.
    Dormant,
}

/// Access point identity from status v2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// Link-specific address.
    pub address: MacAddr,
    /// Multi-link device address, absent for a legacy peer.
    pub mld: Option<MacAddr>,
}

/// One operative link. Consult `index` for the local slot and `id` for
/// the AP's link identifier. These need not have the same value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    /// Local configuration index. Zero is the association link.
    pub index: u8,
    /// Four-bit AP link identifier.
    pub id: u8,
    /// Local link address.
    pub address: MacAddr,
    /// Channel supplied by the event or status.
    pub channel: Definition,
    /// Assigned indices, available after the link event.
    pub route: Option<Route>,
    /// Peer, available after a status refresh.
    pub peer: Option<Peer>,
    /// Power state as of the last status refresh.
    pub power: Power,
}

fn address(d: &[u8], offset: usize) -> MacAddr {
    MacAddr(d.array_at(offset))
}

impl Link {
    fn parse(d: &[u8]) -> Result<Self> {
        Ok(Self {
            id: d[0],
            index: d[1],
            address: address(d, 2),
            channel: channel::decode(d.u16_at(8))?,
            route: None,
            peer: None,
            power: Power::Unknown,
        })
    }
    fn status(d: &[u8]) -> Result<Self> {
        let mut link = Self::parse(d)?;
        let peer = address(d, 12);
        let mld = address(d, 18);
        if d[10] != 1 || !peer.is_valid() || (!mld.is_zero() && !mld.is_valid()) {
            return Err(Invalid::Event.into());
        }
        link.peer = Some(Peer {
            address: peer,
            mld: (!mld.is_zero()).then_some(mld),
        });
        link.power = match d[11] {
            0 => Power::Unknown,
            1 => Power::Active,
            2 => Power::Save,
            3 => Power::Dormant,
            _ => return Err(Invalid::Event.into()),
        };
        Ok(link)
    }
    fn event(d: &[u8]) -> Result<Self> {
        let mut link = Self::parse(&d[2..])?;
        link.route = Some(Route {
            interface: d[0],
            bss: d[1],
        });
        Ok(link)
    }
}

/// Station-local record of one MLO connection. Process events in order
/// and discard this owner across interface deletion or firmware reset.
/// This does not imply authorization to pass network traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Station {
    config: Config,
    device: Route,
    by_slot: [Option<Link>; LINKS],
    mode: Option<u8>,
    preference: Option<u8>,
}

impl Station {
    /// Empty state for the MLD interface receiving link events.
    pub const fn new(config: Config, device: Route) -> Self {
        Self {
            config,
            device,
            by_slot: [None; LINKS],
            mode: None,
            preference: None,
        }
    }
    /// MLD interface, distinct from the individual link interfaces.
    pub const fn device(&self) -> Route {
        self.device
    }
    /// Current status mode. Values 0 and 1 indicate STR and eMLSR.
    /// A topology change invalidates this until the next status query.
    pub const fn mode(&self) -> Option<u8> {
        self.mode
    }
    /// Firmware-preferred local link slot, if known.
    pub const fn preference(&self) -> Option<u8> {
        self.preference
    }
    /// Enumerate operative links in configuration order, skipping holes.
    pub fn links(&self) -> impl Iterator<Item = &Link> {
        self.by_slot.iter().flatten()
    }
    /// Lookup by local configuration index.
    pub fn link(&self, index: u8) -> Option<&Link> {
        self.by_slot.get(usize::from(index))?.as_ref()
    }
    /// Lookup by pair of indices from a link-specific firmware event.
    pub fn routed(&self, route: Route) -> Option<&Link> {
        self.links().find(|link| link.route == Some(route))
    }
    /// Forget all links while keeping the configured MLD.
    pub fn clear(&mut self) {
        *self = Self::new(self.config, self.device);
    }
    fn insert(&mut self, link: Link) -> Result<()> {
        if self.config.link_address(link.index) != Some(link.address)
            || link.id > 15
            || self.link(link.index).is_some()
            || self.links().any(|old| {
                old.id == link.id
                    || (link.route.is_some() && old.route == link.route)
                    || matches!((link.peer, old.peer), (Some(a), Some(b))
                        if a.mld != b.mld || a.address == b.address)
            })
        {
            return Err(Invalid::Event.into());
        }
        self.by_slot[usize::from(link.index)] = Some(link);
        Ok(())
    }
    /// Replace the operative link set using `wl_mlo_status_v2_t`. A
    /// non-MLO association returns zero links. Require exactly one peer
    /// per link and preserve routes for matching link identities.
    pub fn refresh(&mut self, data: &[u8]) -> Result<()> {
        if data.len() < 12
            || data.u16_at(0) != 2
            || address(data, 4) != self.config.address()
            || data[11] > self.config.slots()
        {
            return Err(Invalid::Event.into());
        }
        let size = 12 + 24 * usize::from(data[11]);
        if usize::from(data.u16_at(2)) != size || data.len() < size {
            return Err(Invalid::Event.into());
        }
        let mut next = Self::new(self.config, self.device);
        next.mode = Some(data[10]);
        for d in data[12..size].as_chunks::<24>().0 {
            let mut link = Link::status(d)?;
            if let Some(old) = self.link(link.index)
                && old.id == link.id
                && old.address == link.address
            {
                link.route = old.route;
                if self.preference == Some(old.index) {
                    next.preference = self.preference;
                }
            }
            next.insert(link)?;
        }
        *self = next;
        Ok(())
    }
    /// Apply a link event on the MLD or clear all records on link down.
    /// Unrelated events leave state unchanged. Returns whether the
    /// published state changed, including a need to refresh status.
    pub fn observe(&mut self, event: Event<'_>) -> Result<bool> {
        if self.device.interface != event.interface || self.device.bss != event.bss {
            return Ok(false);
        }
        let mut next = *self;
        match event.kind {
            Kind::LINK if event.flags & 1 == 0 => next.clear(),
            Kind::MLO_LINK_INFO if event.status == 0 => next.update(event.data)?,
            _ => return Ok(false),
        }
        let changed = next != *self;
        *self = next;
        Ok(changed)
    }
    fn update(&mut self, d: &[u8]) -> Result<()> {
        if d.len() < 16
            || d.u16_at(0) != 1
            || usize::from(d.u16_at(2)) != d.len()
            || d[5] != 1
            || address(d, 6) != self.config.address()
            || d[12] > self.config.slots()
            || d.len() != 16 + 12 * usize::from(d[12])
        {
            return Err(Invalid::Event.into());
        }
        let entries = d[16..].as_chunks::<12>().0;
        match d[4] {
            // ADD and roam UPDATE are complete snapshots. Reconfiguration
            // adds only the named links. Always refetch peer data on roam.
            1 | 3 | 5 => {
                if d[4] != 5 {
                    self.clear();
                }
                for entry in entries {
                    self.insert(Link::event(entry)?)?;
                }
                self.mode = None;
            }
            2 | 6 => {
                for entry in entries {
                    self.remove(entry)?;
                }
            }
            4 => {
                if self.link(d[13]).is_none() {
                    return Err(Invalid::Event.into());
                }
                self.preference = Some(d[13]);
            }
            _ => return Err(Invalid::Event.into()),
        }
        Ok(())
    }
    fn remove(&mut self, d: &[u8]) -> Result<()> {
        let Some(old) = self
            .routed(Route {
                interface: d[0],
                bss: d[1],
            })
            .or_else(|| self.link(d[3]).filter(|item| item.route.is_none()))
        else {
            // A status response can win the race with a delete event.
            return Ok(());
        };
        if d[2] != old.id || d[3] != old.index || address(d, 4) != old.address {
            return Err(Invalid::Event.into());
        }
        if self.preference == Some(old.index) {
            self.preference = None;
        }
        self.by_slot[usize::from(d[3])] = None;
        self.mode = None;
        Ok(())
    }
}
