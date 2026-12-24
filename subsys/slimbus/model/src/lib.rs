//! In-memory SLIMbus manager, unicast elements and channel reservations.
//!
//! The model commits pending changes independently per owner and rejects
//! conflicting channel numbers and excess aggregate bandwidth. Injection
//! can lose a response after the request has already taken effect.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Hal, Kind, wait};
use slimbus::{
    Access, Action, Bus, Command, Element, Elemental, Flow, Framer, Logical, Manager, Operation,
    Port, Schedule, Space, schedule,
};
use std::collections::BTreeMap;

/// Link parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Bus root clock.
    pub framer: Framer,
    /// Simulated time from publication to completion.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            framer: Framer::new(24_576_000).unwrap(),
            latency: Duration::ZERO,
        }
    }
}
/// Next request's fault, relative to the current operation counter.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Fail before the indexed operation.
    Before(usize, Kind),
    /// Apply the indexed operation, then fail the response.
    After(usize, Kind),
    /// Remove the whole adapter immediately before the indexed operation.
    Gone(usize),
}
/// Observed transactions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// Address query.
    Resolve(Elemental),
    /// Transfer including outgoing data.
    Transfer(Logical, Operation, Element, Vec<u8>),
    /// Connect a port.
    Connect(Port, u8),
    /// Disconnect a port.
    Disconnect(Port),
    /// Define channels with an optional activation.
    Define(Logical, Vec<u8>, Schedule, bool),
    /// Manage a set of channels.
    Manage(Logical, Vec<u8>, Action),
    /// Reserve slots.
    Reserve(Logical, u16),
    /// Commit staged changes.
    Commit(Logical),
}
impl From<Command<'_>> for Event {
    fn from(c: Command<'_>) -> Self {
        match c {
            Command::Connect { port, channel } => Self::Connect(port, channel),
            Command::Disconnect { port } => Self::Disconnect(port),
            Command::Define {
                owner,
                channels,
                schedule,
                activate,
            } => Self::Define(owner, channels.to_vec(), schedule, activate),
            Command::Manage {
                owner,
                channels,
                action,
            } => Self::Manage(owner, channels.to_vec(), action),
            Command::Reserve { owner, slots } => Self::Reserve(owner, slots),
            Command::Reconfigure { owner } => Self::Commit(owner),
        }
    }
}
/// One peripheral's addressable spaces, with absent values reading as zero.
#[derive(Debug, Default)]
pub struct Device {
    /// Ordinary value bytes.
    pub values: BTreeMap<u16, u8>,
    /// Information bytes with write-one-to-clear semantics.
    pub information: BTreeMap<u16, u8>,
}
impl Device {
    /// Execute an element access on the device. Exchange reads the prior
    /// value before applying the replacement or clear mask.
    pub fn apply(&mut self, mut access: Access<'_>) {
        let op = access.operation();
        let map = match op.space() {
            Space::Value => &mut self.values,
            Space::Information => &mut self.information,
        };
        let start = access.element().offset();
        if let Some(dst) = access.response() {
            for (i, byte) in dst.iter_mut().enumerate() {
                *byte = map.get(&(start + i as u16)).copied().unwrap_or(0);
            }
        }
        for (i, &byte) in access.data().iter().enumerate() {
            let target = map.entry(start + i as u16).or_default();
            match op.space() {
                Space::Value => *target = byte,
                Space::Information => *target &= !byte,
            }
        }
    }
}

/// Committed or pending channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Segment geometry.
    pub schedule: Schedule,
    /// Currently transmitting.
    pub active: bool,
}

#[derive(Debug, Clone, Default)]
struct Group {
    slots: u16,
    channels: BTreeMap<u8, Channel>,
}
impl Group {
    fn cost(&self) -> u32 {
        self.channels.values().fold(u32::from(self.slots), |n, c| {
            n + u32::from(c.schedule.cost(1).unwrap())
        })
    }
}

/// Bus model. Use [`Self::request`] and [`Self::change`] to embed this
/// backing store in a synchronous hardware simulator.
#[derive(Debug, Default)]
pub struct Model {
    config: ModelConfig,
    devices: BTreeMap<Logical, Device>,
    addresses: BTreeMap<Elemental, Logical>,
    ports: BTreeMap<(Logical, u8), (Flow, u8)>,
    active: BTreeMap<Logical, Group>,
    pending: BTreeMap<Logical, Group>,
    /// Ordered history of attempted requests, including injected failures.
    pub events: Vec<Event>,
    fault: Option<Fault>,
    gone: bool,
}
impl Model {
    /// Start with no enumerated devices.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            ..Self::default()
        }
    }
    /// Link parameters.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Add one peripheral function. Duplicate addresses indicate a
    /// misconfigured fixture.
    pub fn attach(&mut self, ea: Elemental, la: Logical) -> &mut Device {
        assert!(!self.addresses.contains_key(&ea) && !self.devices.contains_key(&la));
        self.addresses.insert(ea, la);
        self.devices.entry(la).or_default()
    }
    /// Look up an address without recording a request.
    #[must_use]
    pub fn address(&self, ea: Elemental) -> Option<Logical> {
        self.addresses.get(&ea).copied()
    }
    /// Access a fixture's register spaces.
    #[must_use]
    pub fn device(&self, la: Logical) -> Option<&Device> {
        self.devices.get(&la)
    }
    /// Change device registers asynchronously from the bus.
    #[must_use]
    pub fn device_mut(&mut self, la: Logical) -> Option<&mut Device> {
        self.devices.get_mut(&la)
    }
    /// Inspect one connection.
    #[must_use]
    pub fn port(&self, la: Logical, number: u8) -> Option<(Flow, u8)> {
        self.ports.get(&(la, number)).copied()
    }
    /// Current channel after the last successful commit.
    #[must_use]
    pub fn channel(&self, la: Logical, number: u8) -> Option<Channel> {
        self.active.get(&la)?.channels.get(&number).copied()
    }
    /// Current message reservation.
    #[must_use]
    pub fn slots(&self, la: Logical) -> u16 {
        self.active.get(&la).map_or(0, |a| a.slots)
    }
    /// Total committed demand, excluding framing and guide slots.
    #[must_use]
    pub fn used(&self) -> u32 {
        self.active.values().map(Group::cost).sum()
    }
    /// Schedule a one-shot fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the adapter permanently.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Clear all port and channel configuration while keeping the
    /// simulated enumeration.
    pub fn reset(&mut self) {
        self.ports.clear();
        self.active.clear();
        self.pending.clear();
    }
    fn begin(&mut self, event: Event) -> Result<Option<Kind>, Kind> {
        self.events.push(event);
        if self.gone {
            return Err(Kind::Gone);
        }
        match self.fault.take() {
            Some(Fault::Before(0, k)) => return Err(k),
            Some(Fault::After(0, k)) => return Ok(Some(k)),
            Some(Fault::Gone(0)) => {
                self.vanish();
                return Err(Kind::Gone);
            }
            Some(Fault::Before(n, k)) => self.inject(Fault::Before(n - 1, k)),
            Some(Fault::After(n, k)) => self.inject(Fault::After(n - 1, k)),
            Some(Fault::Gone(n)) => self.inject(Fault::Gone(n - 1)),
            None => {}
        }
        Ok(None)
    }
    /// Execute a logical address request.
    pub fn lookup(&mut self, ea: Elemental) -> Result<Option<Logical>, Kind> {
        let response = self.begin(Event::Resolve(ea))?;
        response.map_or(Ok(self.address(ea)), Err)
    }
    /// Execute one register request.
    pub fn request(&mut self, la: Logical, access: Access<'_>) -> Result<(), Kind> {
        let event = Event::Transfer(
            la,
            access.operation(),
            access.element(),
            access.data().to_vec(),
        );
        let response = self.begin(event)?;
        self.devices.get_mut(&la).ok_or(Kind::Device)?.apply(access);
        response.map_or(Ok(()), Err)
    }
    fn staged(&mut self, la: Logical) -> Result<&mut Group, Kind> {
        if !self.devices.contains_key(&la) {
            return Err(Kind::Device);
        }
        Ok(self
            .pending
            .entry(la)
            .or_insert_with(|| self.active.get(&la).cloned().unwrap_or_default()))
    }
    fn connect(&mut self, port: Port, channel: u8) -> Result<(), Kind> {
        if !self.devices.contains_key(&port.device) {
            return Err(Kind::Device);
        }
        let key = (port.device, port.number);
        let route = (port.flow, channel);
        if self.ports.get(&key).is_some_and(|&old| old != route) {
            return Err(Kind::Device);
        }
        if port.flow == Flow::Source && self.ports.iter().any(|(k, v)| *k != key && *v == route) {
            return Err(Kind::Device);
        }
        self.ports.insert(key, route);
        Ok(())
    }
    fn commit(&mut self, owner: Logical) -> Result<(), Kind> {
        self.staged(owner)?;
        let next = &self.pending[&owner];
        let mut cost = next.cost();
        for (&other, active) in &self.active {
            if other == owner {
                continue;
            }
            if next
                .channels
                .keys()
                .any(|n| active.channels.contains_key(n))
            {
                return Err(Kind::Device);
            }
            cost += active.cost();
        }
        if cost > u32::from(schedule::AVAILABLE) {
            return Err(Kind::Device);
        }
        let next = self.pending.remove(&owner).unwrap();
        // The ports of a channel go with it.
        let old = self.active.get(&owner);
        self.ports.retain(|_, (_, n)| {
            next.channels.contains_key(n) || !old.is_some_and(|g| g.channels.contains_key(n))
        });
        self.active.insert(owner, next);
        Ok(())
    }
    /// Execute one management operation. A rejected commit leaves the
    /// previous schedule intact.
    pub fn change(&mut self, c: Command<'_>) -> Result<(), Kind> {
        c.validate(self.config.framer).map_err(|e| e.kind())?;
        let response = self.begin(c.into())?;
        match c {
            Command::Connect { port, channel } => self.connect(port, channel)?,
            Command::Disconnect { port } => {
                self.ports.remove(&(port.device, port.number));
            }
            Command::Define {
                owner,
                channels,
                schedule,
                activate,
            } => {
                let group = self.staged(owner)?;
                for &number in channels {
                    group.channels.insert(
                        number,
                        Channel {
                            schedule,
                            active: activate,
                        },
                    );
                }
            }
            Command::Manage {
                owner,
                channels,
                action,
            } => {
                let group = self.staged(owner)?;
                if action != Action::Remove
                    && channels.iter().any(|n| !group.channels.contains_key(n))
                {
                    return Err(Kind::Device);
                }
                for n in channels {
                    if action == Action::Remove {
                        group.channels.remove(n);
                    } else {
                        group.channels.get_mut(n).unwrap().active = action == Action::Activate;
                    }
                }
            }
            Command::Reserve { owner, slots } => self.staged(owner)?.slots = slots,
            Command::Reconfigure { owner } => self.commit(owner)?,
        }
        response.map_or(Ok(()), Err)
    }
}
impl Bus for Model {
    type Error = Kind;
    async fn resolve<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        address: Elemental,
    ) -> Result<Option<Logical>, Kind> {
        let response = self.lookup(address);
        wait::delay(h, self.config.latency).await;
        response
    }
    async fn transfer<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        access: Access<'_>,
    ) -> Result<(), Kind> {
        let response = self.request(device, access);
        wait::delay(h, self.config.latency).await;
        response
    }
}
impl Manager for Model {
    fn framer(&self) -> Framer {
        self.config.framer
    }
    async fn command<H: Hal + ?Sized>(&mut self, h: &H, command: Command<'_>) -> Result<(), Kind> {
        let response = self.change(command);
        wait::delay(h, self.config.latency).await;
        response
    }
}
