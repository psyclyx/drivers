//! Logical connections. Linux: nci_core_conn_create_cmd and
//! nci_core_conn_create_rsp. AOSP: nfc_ncif_proc_credits.
use crate::{Credits, Error, Fragments, Tag};
/// The static RF connection.
pub const RF: u8 = 0;
/// The static HCI connection when advertised by an NCI 2 controller.
pub const HCI: u8 = 1;
/// Destination selected by CORE_CONN_CREATE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Destination {
    /// Remote peer identified during RF discovery.
    Remote {
        /// Discovery identifier.
        id: u8,
        /// RF protocol.
        protocol: u8,
    },
    /// Off-host environment and interface.
    Environment {
        /// NFCEE identifier.
        id: u8,
        /// NFCEE interface.
        interface: u8,
    },
}
impl Destination {
    /// CORE_CONN_CREATE with one destination-specific parameter.
    pub const fn create(self) -> [u8; 6] {
        match self {
            Self::Remote { id, protocol } => [2, 1, 0, 2, id, protocol],
            Self::Environment { id, interface } => [3, 1, 1, 2, id, interface],
        }
    }
}
/// Logical connection negotiated with the controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Connection {
    id: u8,
    limit: u8,
    credits: Credits,
}
impl Connection {
    /// Bind an RF, HCI or dynamic connection.
    pub const fn new(id: u8, limit: u8, credits: u8) -> Result<Self, Error> {
        if id >= 16 {
            return Err(Error::Header);
        }
        if limit == 0 {
            return Err(Error::Length);
        }
        Ok(Self {
            id,
            limit,
            credits: Credits::new(credits),
        })
    }
    /// Parse fields after a successful CORE_CONN_CREATE_RSP status.
    pub const fn created(parameters: &[u8]) -> Result<Self, Error> {
        match parameters {
            [_, _, 0] => Err(Error::Header),
            [limit, credits, id] => Self::new(*id, *limit, *credits),
            _ => Err(Error::Length),
        }
    }
    /// Logical connection ID.
    pub const fn id(self) -> u8 {
        self.id
    }
    /// Maximum data bytes per packet.
    pub const fn limit(self) -> u8 {
        self.limit
    }
    /// Number of transmit credits, None when unlimited.
    pub const fn available(self) -> Option<u8> {
        self.credits.available()
    }
    /// Construct the packet sequence. Reserve one credit per packet.
    pub fn packets(self, data: &[u8]) -> Result<Fragments<'_>, Error> {
        Fragments::new(Tag::Data(self.id), data, self.limit)
    }
    /// Spend one credit immediately before submission.
    pub fn take(&mut self) -> Result<(), Error> {
        self.credits.take()
    }
    /// Apply one full CORE_CONN_CREDITS_NTF payload, ignoring other connections.
    pub fn replenish(&mut self, notification: &[u8]) -> Result<(), Error> {
        self.credits.replenish(self.id, notification)
    }
}
/// Logical connections indexed by the four-bit connection identifier.
/// Holds counters and packet limits, never caller payloads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Links {
    slots: [Option<Connection>; 16],
}
impl Links {
    /// Empty table. Load any negotiated HCI connection at initialization.
    pub const EMPTY: Self = Self { slots: [None; 16] };
    /// Bind one connection without replacing an existing owner.
    pub fn open(&mut self, c: Connection) -> Result<(), Error> {
        let slot = &mut self.slots[usize::from(c.id)];
        if slot.is_some() {
            return Err(Error::Sequence);
        }
        *slot = Some(c);
        Ok(())
    }
    /// Unbind a closed connection.
    pub fn close(&mut self, id: u8) -> Option<Connection> {
        self.slots.get_mut(usize::from(id))?.take()
    }
    /// Look up current transfer limits and credits.
    pub fn get(&self, id: u8) -> Option<Connection> {
        self.slots.get(usize::from(id)).copied().flatten()
    }
    /// Reserve one data packet.
    pub fn take(&mut self, id: u8) -> Result<(), Error> {
        self.slots
            .get_mut(usize::from(id))
            .and_then(Option::as_mut)
            .ok_or(Error::Sequence)?
            .take()
    }
    /// Apply a credit notification atomically. Ignore late returns on
    /// closed connections, but validate every identifier and count.
    pub fn replenish(&mut self, notification: &[u8]) -> Result<(), Error> {
        let mut next = self.slots;
        for &[id, credits] in Credits::entries(notification)? {
            if let Some(c) = &mut next[usize::from(id)] {
                c.credits.add(credits)?;
            }
        }
        self.slots = next;
        Ok(())
    }
}
