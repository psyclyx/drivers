//! Simulated QSEE application and listener services. The endpoint
//! checks command IDs, typed arguments, DMA ranges and empty grant tables.
//! Authentication succeeds only against explicit model grants.
#![forbid(unsafe_code)]
mod decode;
use hw::BusAddr;
use qtee::app::{Features, Listener};
use scm::{Reply, Request};
pub use scm_model::endpoint::Failure;
use sim::Bus;
use std::collections::{BTreeMap, VecDeque};
/// Single-attempt monitor fixture with DMA-backed firmware.
pub type Model<'a, D> = scm_model::endpoint::Endpoint<'a, D, Firmware>;

/// One approved synthetic image. No application contents are needed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Image {
    /// Physical location of the authorized test descriptor.
    pub base: u64,
    /// Length of the complete package.
    pub bytes: u32,
    /// Length of the metadata prefix.
    pub metadata: u32,
    /// Firmware-provided application name.
    pub name: Vec<u8>,
    /// Firmware-provided application identifier.
    pub id: u32,
}
/// Decoded application command.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Command {
    /// Live application ID.
    pub id: u32,
    /// Complete request including opcode and any padding.
    pub request: Vec<u8>,
    /// Maximum response bytes.
    pub capacity: u32,
    /// Grant-table location on newer firmware.
    pub table: Option<BusAddr>,
}
/// A completed listener handoff.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Answer {
    /// Listener number.
    pub id: u32,
    /// Complete registered output with any padding. Absent on a rejection.
    pub bytes: Option<Vec<u8>>,
    /// Listener grant table, when present.
    pub table: Option<BusAddr>,
}
/// Script a step after receiving a non-probe operation or continuation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Step {
    /// Normal operation. Application data is echoed up to output capacity.
    Automatic,
    /// Succeed and produce the supplied application response.
    Output(Vec<u8>),
    /// Suspend for a listener.
    Listener(Listener, Vec<u8>),
    /// Return a specific terminal response without applying the operation.
    Return(Reply),
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Area {
    base: BusAddr,
    bytes: u32,
}
impl Area {
    fn read(self, bus: &Bus) -> Vec<u8> {
        let mut bytes = vec![0; self.bytes as usize];
        bus.read(self.base, &mut bytes);
        bytes
    }
    fn put(self, bus: &mut Bus, data: &[u8]) {
        assert!(data.len() <= self.bytes as usize);
        let mut bytes = vec![0; self.bytes as usize];
        bytes[..data.len()].copy_from_slice(data);
        bus.write(self.base, &bytes);
    }
}
#[derive(Debug, Clone)]
enum Active {
    Lookup(Vec<u8>),
    Authenticate(u32, u32, u64),
    Register(u32, Area),
    Deregister(u32),
    Send(usize, Area),
    Shutdown(u32),
    Object,
}
/// Secure-world application and listener registry.
#[derive(Debug)]
pub struct Firmware {
    /// Reported OS and allowlist feature versions.
    pub features: Features,
    /// Support the session registration and continuation services.
    pub sessions: bool,
    /// Live and preloaded applications.
    pub apps: BTreeMap<Vec<u8>, u32>,
    /// Permitted synthetic image descriptors.
    pub images: Vec<Image>,
    /// Decoded application sends.
    pub commands: Vec<Command>,
    /// Accepted listener replies.
    pub answers: Vec<Answer>,
    /// Issued lookups.
    pub lookups: Vec<Vec<u8>>,
    /// Authenticated application identifiers.
    pub authenticated: Vec<u32>,
    /// Completed application shutdowns.
    pub shutdowns: Vec<u32>,
    /// Overriding steps. Defaults to automatic if empty.
    pub script: VecDeque<Step>,
    /// Reject this many attempts with QSEE busy before doing any work.
    pub busy: usize,
    /// Override the next feature or availability query.
    pub probe: Option<Reply>,
    listeners: BTreeMap<u32, Area>,
    waiting: Option<(Listener, Active)>,
}
impl Default for Firmware {
    fn default() -> Self {
        Self {
            features: Features {
                os: 0x0100_0000,
                allowlist: 0x0040_0000,
            },
            sessions: true,
            apps: BTreeMap::new(),
            images: vec![],
            commands: vec![],
            answers: vec![],
            lookups: vec![],
            authenticated: vec![],
            shutdowns: vec![],
            script: VecDeque::new(),
            busy: 0,
            probe: None,
            listeners: BTreeMap::new(),
            waiting: None,
        }
    }
}
const ABSENT: Reply = Reply([0xffff_ffff, 0, 0]);
const OK: Reply = Reply([0, 0, 0]);
impl Firmware {
    /// Whether firmware holds a listener buffer.
    pub fn registered(&self, id: u32) -> bool {
        self.listeners.contains_key(&id)
    }
    /// Whether an outstanding listener transaction is suspended.
    pub fn waiting(&self) -> bool {
        self.waiting.is_some()
    }
    fn suspend(&mut self, bus: &mut Bus, active: Active, l: Listener, bytes: &[u8]) -> Reply {
        assert!(self.waiting.is_none());
        if l.blocked {
            assert_eq!(bytes, &[] as &[u8]);
        } else if let Some(area) = self.listeners.get(&l.id) {
            area.put(bus, bytes);
        }
        self.waiting = Some((l, active));
        Reply([
            1 + u64::from(l.blocked),
            u64::from(l.context),
            u64::from(l.id),
        ])
    }
    /// Insert a handoff originating from the object service.
    pub fn from_object(&mut self, bus: &mut Bus, l: Listener, data: &[u8]) {
        self.suspend(bus, Active::Object, l, data);
    }
    fn complete(&mut self, bus: &mut Bus, active: Active, output: Option<&[u8]>) -> Reply {
        if output.is_some() {
            assert!(matches!(active, Active::Send(..)));
        }
        match active {
            Active::Lookup(name) => self
                .apps
                .get(&name)
                .map_or(ABSENT, |&id| Reply([0, 0xee01, u64::from(id)])),
            Active::Authenticate(metadata, bytes, base) => {
                let Some(img) = self
                    .images
                    .iter()
                    .find(|i| i.metadata == metadata && i.bytes == bytes && i.base == base)
                else {
                    return ABSENT;
                };
                if self.apps.contains_key(&img.name) || self.apps.values().any(|&v| v == img.id) {
                    return ABSENT;
                }
                self.apps.insert(img.name.clone(), img.id);
                self.authenticated.push(img.id);
                Reply([0, 0, u64::from(img.id)])
            }
            Active::Shutdown(id) => {
                if !self.apps.values().any(|&v| v == id) {
                    return ABSENT;
                }
                self.apps.retain(|_, v| *v != id);
                self.shutdowns.push(id);
                OK
            }
            Active::Register(id, area) => {
                assert!(self.listeners.insert(id, area).is_none());
                OK
            }
            Active::Deregister(id) => {
                assert!(self.listeners.remove(&id).is_some());
                OK
            }
            Active::Send(index, region) => {
                let cmd = &self.commands[index];
                let data =
                    output.unwrap_or(&cmd.request[..cmd.request.len().min(region.bytes as usize)]);
                region.put(bus, data);
                OK
            }
            Active::Object => OK,
        }
    }
    /// Model one command on the device-visible DMA bus. Returns `None`
    /// for operations belonging to a different monitor service.
    pub fn reply(&mut self, bus: &mut Bus, r: &Request) -> Option<Reply> {
        let cmd = r.command.id();
        if !matches!(cmd,0x0200_0601|0x0200_0603|0x3200_0101..=0x3200_0103|0x3200_0201..=0x3200_0207|0x3000_0001|0x3000_0006)
        {
            return None;
        }
        if self.busy != 0 {
            self.busy -= 1;
            return Some(Reply([(-315i64).cast_unsigned(), 0, 0]));
        }
        if cmd == 0x0200_0603 || cmd == 0x0200_0601 {
            assert_eq!(r.arginfo(), 1);
            let word = match (cmd, r.words()[0]) {
                (0x0200_0603, 10) => self.features.os,
                (0x0200_0603, 15) => self.features.allowlist,
                (0x0200_0601, 0x3200_0206) => u32::from(self.sessions),
                _ => return None,
            };
            return Some(self.probe.take().unwrap_or(Reply([u64::from(word), 0, 0])));
        }
        let active = self.decode(bus, r);
        Some(match self.script.pop_front().unwrap_or(Step::Automatic) {
            Step::Automatic => self.complete(bus, active, None),
            Step::Return(r) => r,
            Step::Output(data) => self.complete(bus, active, Some(&data)),
            Step::Listener(l, data) => self.suspend(bus, active, l, &data),
        })
    }
}
impl scm_model::endpoint::Service for Firmware {
    fn reply(&mut self, bus: &mut Bus, r: &Request) -> Option<Reply> {
        Self::reply(self, bus, r)
    }
}
