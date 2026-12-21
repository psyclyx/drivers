//! Independent MLO command and event peer for one station interface.
use super::{Reply, Station};
use hw::ByteSource;

/// One channel advertised by the synthetic multi-link access point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AccessLink {
    /// AP-chosen link ID.
    pub id: u8,
    /// AP link address.
    pub peer: [u8; 6],
    /// Raw firmware chanspec.
    pub channel: u16,
    /// Power state for status v2.
    pub power: u8,
}

/// Optional MLO support for a model radio. Joining a network on the
/// first AP link selects these links when station EHT is enabled.
#[derive(Clone, Debug)]
pub struct MultiLink {
    /// EHT features, including the station disable bit.
    pub features: u32,
    /// Beacon and data policy.
    pub active: u8,
    /// Peer multi-link address.
    pub mld: [u8; 6],
    /// AP links in local configuration order.
    pub links: Vec<AccessLink>,
    max: u8,
    addresses: Vec<[u8; 6]>,
    owner: Option<u8>,
    connected: bool,
}

impl MultiLink {
    /// Advertise up to three local slots and the specified peer.
    pub fn new(max: u8, mld: [u8; 6], links: Vec<AccessLink>) -> Self {
        assert!(max <= 3 && links.len() <= usize::from(max));
        Self {
            features: 0,
            active: 1,
            mld,
            links,
            max,
            addresses: vec![],
            owner: None,
            connected: false,
        }
    }
    pub(super) fn wake_link(&self, interface: u8, index: u8) -> Option<u8> {
        if self.connected && self.owner == Some(interface) {
            self.links.get(usize::from(index)).map(|l| l.id)
        } else {
            None
        }
    }
    pub(super) fn reset(&mut self) {
        self.addresses.clear();
        self.owner = None;
        self.connected = false;
        self.active = 1;
    }

    /// Local addresses from the most recent configuration.
    pub fn addresses(&self) -> &[[u8; 6]] {
        &self.addresses
    }
    fn configure(&mut self, iface: u8, local: [u8; 6], data: &[u8]) -> Reply {
        if data.len() != 16 + usize::from(self.max) * 8
            || self.connected
            || self.owner.is_some_and(|owner| owner != iface)
        {
            return Err(-2);
        }
        if data[8] == 0 && data[9] == 255 && data.iter().enumerate().all(|(i, b)| i == 9 || *b == 0)
        {
            self.owner = None;
            self.addresses.clear();
            return Ok(vec![]);
        }
        if data.u16_at(0) != 1
            || usize::from(data.u16_at(2)) != data.len()
            || data.u32_at(4) != 0
            || data[8] != self.max
            || data[9] != 2
            || data[10..16] != local
        {
            return Err(-2);
        }
        let mut addrs = vec![];
        for link in data[16..].as_chunks::<8>().0 {
            let addr = link.array_at(0);
            if link.u16_at(6) != 0 || link[0] & 1 != 0 || addr == [0; 6] || addrs.contains(&addr) {
                return Err(-2);
            }
            addrs.push(addr);
        }
        self.owner = Some(iface);
        self.addresses = addrs;
        Ok(vec![])
    }

    pub(super) fn control(
        &mut self,
        iface: u8,
        local: [u8; 6],
        name: &str,
        set: bool,
        data: &[u8],
    ) -> Reply {
        match (name, set, data) {
            ("eht", false, [2, 0, 0, 0]) => Ok(self.features.to_le_bytes().to_vec()),
            ("eht", true, [2, 0, 4, 0, _, _, _, _]) if data.u32_at(4) ^ self.features == 4 => {
                self.features = data.u32_at(4);
                Ok(vec![])
            }
            ("mlo", false, [5, 0, 8, 0, 1, 0, 8, 0, 0, 0, 0, 0]) => {
                Ok(vec![1, 0, 8, 0, self.max, self.max.min(2), self.max, 1])
            }
            ("mlo", false, [7, 0, 0, 0]) => Ok(vec![self.active]),
            ("mlo", true, [7, 0, 1, 0, value @ 0..=3, 0]) => {
                self.active = *value;
                Ok(vec![])
            }
            ("mlo", true, [1, 0, n, 0, payload @ ..]) if usize::from(*n) == payload.len() => {
                self.configure(iface, local, payload)
            }
            ("mlo", false, [2, 0, 12, 0, 2, 0, 12, 0, zero @ ..])
                if zero.len() >= 8 && zero.iter().all(|b| *b == 0) =>
            {
                self.status(iface, local)
            }
            _ => Err(-2),
        }
    }

    fn status(&self, iface: u8, local: [u8; 6]) -> Reply {
        let links = if self.connected && self.owner == Some(iface) {
            &self.links[..]
        } else {
            &[]
        };
        if links.len() > self.addresses.len() {
            return Err(-2);
        }
        let mut out = vec![2, 0, (12 + 24 * links.len()) as u8, 0];
        out.extend(local);
        out.extend([if links.is_empty() { 6 } else { 0 }, links.len() as u8]);
        for (i, link) in links.iter().enumerate() {
            out.extend([link.id, i as u8]);
            out.extend(self.addresses[i]);
            out.extend(link.channel.to_le_bytes());
            out.extend([1, link.power]);
            out.extend(link.peer);
            out.extend(self.mld);
        }
        Ok(out)
    }
    fn event(&mut self, iface: u8, local: [u8; 6], peer: [u8; 6], join: bool) -> Option<Vec<u8>> {
        if self.owner != Some(iface) || self.links.len() > self.addresses.len() {
            return None;
        }
        let active = self.features & 4 == 0 && self.links.first()?.peer == peer;
        let notify = if join { active } else { self.connected };
        self.connected = join && active;
        if !notify {
            return None;
        }
        let mut data = vec![
            1,
            0,
            (16 + self.links.len() * 12) as u8,
            0,
            if join { 1 } else { 2 },
            1,
        ];
        data.extend(local);
        data.extend([self.links.len() as u8, 0, 0, 0]);
        for (i, link) in self.links.iter().enumerate() {
            let index = i as u8;
            data.extend([index + 4, index + 8, link.id, index]);
            data.extend(self.addresses[i]);
            data.extend(link.channel.to_le_bytes());
        }
        Some(data)
    }
}

impl Station {
    pub(super) fn link_event(&mut self, interface: u8, peer: [u8; 6], join: bool) {
        if let Some(data) = self
            .multi_link
            .as_mut()
            .and_then(|radio| radio.event(interface, self.mac, peer, join))
        {
            self.emit(interface, 203, 0, 0, peer, &data);
        }
    }
}
