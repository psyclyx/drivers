//! Charger firmware behind the PMIC GLINK channels. [`Firmware`] answers
//! single messages, so it serves both the direct [`Model`] channel and a
//! simulated GLINK peer.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::Kind;
use ipc::Packet;
use qcom_pmic_glink::{
    Property, Set,
    events::code,
    wire::{Frame, HEADER, Header, LOG, MAX_MESSAGE, kind, op, owner, word},
};
use sim::Presence;
use std::collections::{HashMap, VecDeque};

/// Construction parameters.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Type-C firmware.
    pub ucsi: ucsi_model::ModelConfig,
    /// UFCS output modes of the adapter.
    pub ufcs: Vec<u64>,
    /// Power objects of the adapter.
    pub pdos: Vec<u32>,
    /// Charger log text.
    pub log: Vec<u8>,
    /// Pending messages in each direction.
    pub depth: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            ucsi: ucsi_model::ModelConfig::default(),
            // 5 to 11 V in 10 mV steps, 0.1 to 9.1 A in 50 mA steps.
            ufcs: vec![(1 << 60) | (4 << 57) | (1100 << 40) | (500 << 24) | (910 << 8) | 0xa],
            // Fixed 5 V 3 A, then 3.3 to 11 V at 5 A.
            pdos: vec![0x0001_912c, 0xc0dc_2164],
            log: b"charger ready".to_vec(),
            depth: 32,
        }
    }
}
/// Firmware misbehaviour. One-shot unless noted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Do not answer the next access of this property.
    Silent(Property),
    /// Answer the next access of this property with this result code.
    Status(Property, u32),
    /// Accept writes of this property without effect. Permanent.
    Stuck(Property),
    /// Do not answer the next message with this opcode.
    Mute(u32),
    /// Drop the last byte of the next response with this opcode.
    Short(u32),
    /// Fail the next transport access.
    Transport(Kind),
    /// Execute the next access of this property at once, but hold the reply
    /// until [`Model::release`].
    LateReply(Property),
    /// Hold the next write of this property and execute it on
    /// [`Model::release`].
    LateWrite(Property),
    /// Hold the reply to the next access of this property and send it in
    /// front of the next reply about the same property.
    Overtake(Property),
    /// Never report a UFCS handshake. Permanent.
    NoHandshake,
}
/// Property store and services.
#[derive(Clone, Debug)]
pub struct Firmware {
    cfg: ModelConfig,
    values: HashMap<(u32, u32), u32>,
    faults: Vec<Fault>,
    /// Type-C policy manager.
    pub ucsi: ucsi_model::Model,
    /// Notifications were requested.
    pub subscribed: bool,
    /// Property writes in order.
    pub writes: Vec<(Property, u32)>,
    /// Alternate mode commands in order.
    pub altmode: Vec<[u32; 2]>,
    /// Log category and level.
    pub log_level: Option<(u64, u32)>,
    /// Property reads in order.
    pub reads: Vec<Property>,
    held: Vec<Vec<u8>>,
    queued: Vec<Vec<u8>>,
    overtaken: Option<(Property, Vec<Vec<u8>>)>,
}
impl Firmware {
    /// Healthy battery at 25 degrees with USB attached.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut f = Self {
            ucsi: ucsi_model::Model::new(cfg.ucsi.clone()),
            cfg,
            values: HashMap::new(),
            faults: Vec::new(),
            subscribed: false,
            writes: Vec::new(),
            altmode: Vec::new(),
            log_level: None,
            reads: Vec::new(),
            held: Vec::new(),
            queued: Vec::new(),
            overtaken: None,
        };
        f.set(Property::VOLTAGE, 4_000_000);
        f.set(Property::CURRENT, 1_000_000);
        f.set(Property::TEMPERATURE, 2500);
        f.set(Property::USB_PRESENT, 1);
        f.output(5000, 0);
        f
    }
    /// Current value of a property.
    #[must_use]
    pub fn get(&self, p: Property) -> u32 {
        self.values.get(&(p.set.get(), p.id)).copied().unwrap_or(0)
    }
    /// Change a property from the firmware side.
    pub fn set(&mut self, p: Property, v: u32) {
        self.values.insert((p.set.get(), p.id), v);
    }
    /// Set the adapter reading of both protocols.
    pub fn output(&mut self, mv: u32, ma: u32) {
        self.set(Property::PPS_STATUS, (mv / 20) | ((ma / 50) << 16));
        self.set(Property::UFCS_SOURCE_LOW, ((mv / 10) << 16) | (ma / 10));
        // Converter and connector at 30 degrees.
        self.set(Property::UFCS_SOURCE_HIGH, 0x5050);
    }
    /// Add a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    fn hit(&mut self, f: Fault) -> bool {
        let at = self.faults.iter().position(|x| *x == f);
        at.map(|i| self.faults.remove(i)).is_some()
    }
    /// Battery manager notification.
    #[must_use]
    pub fn notice(n: u8) -> Vec<u8> {
        let h = Header {
            owner: owner::BATTERY,
            kind: kind::NOTIFY,
            opcode: op::NOTIFY,
        };
        Frame::<16>::words(h, &[u32::from(n)]).bytes().to_vec()
    }
    /// Alternate mode notification.
    #[must_use]
    pub fn alt_notice(svid: u16, payload: [u8; 16]) -> Vec<u8> {
        let mut f = Frame::<32>::new(Header {
            owner: owner::ALTMODE,
            kind: kind::NOTIFY,
            opcode: u32::from(svid) << 16 | op::ALTMODE_NOTIFY,
        });
        f.put(HEADER, &payload);
        f.bytes().to_vec()
    }
    fn ucsi_notice(&mut self) -> Option<Vec<u8>> {
        self.ucsi.take().then(|| {
            Frame::<24>::new(Header {
                owner: owner::UCSI,
                kind: kind::NOTIFY,
                opcode: op::UCSI_NOTIFY,
            })
            .bytes()
            .to_vec()
        })
    }
    /// Change a connector and return its notification.
    pub fn connector(&mut self, n: u8, status: [u8; 19]) -> Option<Vec<u8>> {
        self.ucsi.event(n, status);
        self.ucsi_notice()
    }
    fn effect(&mut self, p: Property, v: u32) -> Vec<Vec<u8>> {
        self.writes.push((p, v));
        if self.faults.contains(&Fault::Stuck(p)) {
            return Vec::new();
        }
        self.set(p, v);
        let (volt, current) = (Property::UFCS_VOLTAGE, Property::UFCS_CURRENT);
        match p {
            Property::PPS_CURRENT => self.output(self.get(Property::PPS_VOLTAGE), v),
            Property::UFCS_CURRENT => {
                self.output(self.get(volt), self.get(current));
                return vec![Self::notice(code::UFCS_READY)];
            }
            Property::UFCS_START if !self.faults.contains(&Fault::NoHandshake) => {
                self.set(Property::UFCS_RUNNING, 1);
                return [code::UFCS_HANDSHAKE, code::UFCS_OFFERS, code::UFCS_READY]
                    .map(Self::notice)
                    .to_vec();
            }
            Property::UFCS_EXIT => {
                self.set(Property::UFCS_RUNNING, 0);
                self.output(5000, 0);
            }
            Property::FIXED_PDO => self.output(v, 0),
            _ => (),
        }
        Vec::new()
    }
    fn property(&mut self, head: Header, body: &[u8]) -> Vec<Vec<u8>> {
        let (Some(id), Some(v)) = (word(body, 1), word(body, 2)) else {
            return Vec::new();
        };
        let (set, write) = match head.opcode {
            0x30 | 0x31 => (Set::Battery, head.opcode & 1 != 0),
            0x32 | 0x33 => (Set::Usb, head.opcode & 1 != 0),
            0x34 | 0x35 => (Set::Wireless, head.opcode & 1 != 0),
            n => (Set::Oplus, n == 0x300),
        };
        let p = Property { set, id };
        if self.hit(Fault::Silent(p)) {
            return Vec::new();
        }
        if write && self.hit(Fault::LateWrite(p)) {
            self.queued
                .push(Frame::<24>::words(head, &[0, id, v]).bytes().to_vec());
            return Vec::new();
        }
        let late = self.hit(Fault::LateReply(p));
        let overtake = self.hit(Fault::Overtake(p));
        let earlier = match self.overtaken.take() {
            Some((q, held)) if q == p => held,
            other => {
                self.overtaken = other;
                Vec::new()
            }
        };
        if !write {
            self.reads.push(p);
        }
        let out: Vec<_> = earlier
            .into_iter()
            .chain(self.reply(head, p, write, v))
            .collect();
        if late {
            self.held.extend(out);
            return Vec::new();
        }
        if overtake {
            self.overtaken = Some((p, out));
            return Vec::new();
        }
        out
    }
    fn reply(&mut self, h: Header, p: Property, write: bool, v: u32) -> Vec<Vec<u8>> {
        let id = p.id;
        let failed = self.faults.iter().find_map(|f| match f {
            Fault::Status(q, code) if *q == p => Some(*code),
            _ => None,
        });
        if let Some(code) = failed {
            self.hit(Fault::Status(p, code));
            return vec![Frame::<24>::words(h, &[id, 0, code]).bytes().to_vec()];
        }
        let events = if write { self.effect(p, v) } else { Vec::new() };
        let mut out = vec![
            Frame::<24>::words(h, &[id, self.get(p), 0])
                .bytes()
                .to_vec(),
        ];
        out.extend(events);
        out
    }
    fn mailbox(&mut self, h: Header, body: &[u8]) -> Vec<Vec<u8>> {
        let size = self.cfg.ucsi.version.mailbox();
        if h.opcode == op::UCSI_READ {
            let mut f = Frame::<MAX_MESSAGE>::new(h);
            f.put(HEADER, self.ucsi.memory());
            return vec![f.bytes()[..HEADER + size + 4].to_vec()];
        }
        let status = u32::from(body.len() != size + 4);
        let mut out = vec![Frame::<16>::words(h, &[status]).bytes().to_vec()];
        if status == 0 {
            let low = u64::from(word(body, 2).unwrap_or(0));
            let high = u64::from(word(body, 3).unwrap_or(0));
            self.ucsi.execute(low | high << 32);
            out.extend(self.ucsi_notice());
        }
        out
    }
    fn answer(&mut self, h: Header, body: &[u8]) -> Vec<Vec<u8>> {
        let echo = || vec![Frame::<HEADER>::new(h).bytes().to_vec()];
        match (h.owner, h.opcode) {
            (owner::BATTERY, 0x30..=0x35 | 0x300 | 0x301) => self.property(h, body),
            (owner::BATTERY, op::SET_NOTIFY) => {
                self.subscribed = true;
                echo()
            }
            (owner::BATTERY, op::SHUTDOWN) => echo(),
            (owner::BATTERY, op::OEM_BUFFER) => {
                let mut w = [0; 129];
                w[0] = 253;
                w[1] = self.get(Property::CURRENT);
                w[2] = self.get(Property::VOLTAGE);
                w[3] = 5600;
                w[128] = 512;
                vec![Frame::<528>::words(h, &w).bytes().to_vec()]
            }
            (owner::BATTERY, op::PPS_BUFFER) => {
                let mut w = [0; 129];
                w[2..2 + self.cfg.pdos.len()].copy_from_slice(&self.cfg.pdos);
                w[128] = 512;
                vec![Frame::<528>::words(h, &w).bytes().to_vec()]
            }
            (owner::BATTERY, op::UFCS_BUFFER) => {
                let mut f = Frame::<152>::new(h);
                for (i, v) in self.cfg.ufcs.iter().enumerate() {
                    f.put(16 + i * 8, &v.to_le_bytes());
                }
                f.put(144, &128u32.to_le_bytes());
                vec![f.bytes().to_vec()]
            }
            (owner::BATTERY, op::LOG_GET | op::LOG_INIT) => {
                let mut b = Frame::<HEADER>::new(h).bytes().to_vec();
                b.extend(core::mem::take(&mut self.cfg.log));
                b.resize(HEADER + LOG, 0);
                vec![b]
            }
            (owner::BATTERY, op::LOG_SET) => {
                let w = |i| u64::from(word(body, i).unwrap_or(0));
                self.log_level = Some((w(1) | w(2) << 32, w(3) as u32));
                echo()
            }
            (owner::UCSI, op::UCSI_READ | op::UCSI_WRITE) => self.mailbox(h, body),
            (owner::ALTMODE, op::ALTMODE_WRITE) => {
                self.altmode
                    .push([word(body, 0).unwrap_or(0), word(body, 1).unwrap_or(0)]);
                echo()
            }
            (owner::ADC, op::ADC) => {
                let w = |i| word(body, i).unwrap_or(0);
                let status = if w(2) > 3 { 0x202 } else { 0 };
                let words = [w(0), w(1), w(2), 77, 1234, status];
                vec![Frame::<36>::words(h, &words).bytes().to_vec()]
            }
            _ => Vec::new(),
        }
    }
    /// Execute one message and return the response and notifications.
    pub fn handle(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        let Some((h, body)) = Header::parse(bytes) else {
            return Vec::new();
        };
        let mut out = self.answer(h, body);
        if self.hit(Fault::Mute(h.opcode)) {
            return Vec::new();
        }
        if self.hit(Fault::Short(h.opcode))
            && let Some(first) = out.first_mut()
        {
            first.pop();
        }
        out
    }
}
/// Direct packet channel to one firmware.
#[derive(Clone, Debug)]
pub struct Model {
    /// Services.
    pub firmware: Firmware,
    incoming: VecDeque<Vec<u8>>,
    presence: Presence,
    remove: Option<u64>,
    accesses: u64,
    boot: u64,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Open channel.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            firmware: Firmware::new(cfg),
            incoming: VecDeque::new(),
            presence: Presence::new(0),
            remove: None,
            accesses: 0,
            boot: 1,
        }
    }
    /// Construction parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.firmware.cfg
    }
    /// Add a fault.
    pub fn inject(&mut self, f: Fault) {
        self.firmware.inject(f);
    }
    /// Queue a raw message for the host.
    pub fn post(&mut self, bytes: Vec<u8>) {
        self.incoming.push_back(bytes);
    }
    /// Deliver held replies, then execute held writes and answer them.
    pub fn release(&mut self) {
        let held = core::mem::take(&mut self.firmware.held);
        self.incoming.extend(held);
        for m in core::mem::take(&mut self.firmware.queued) {
            let out = self.firmware.handle(&m);
            self.incoming.extend(out);
        }
    }
    /// Queue a battery manager notification.
    pub fn notify(&mut self, n: u8) {
        self.post(Firmware::notice(n));
    }
    /// Remove now.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Remove at a one-based access.
    pub fn vanish_at(&mut self, n: u64) {
        self.remove = Some(n);
    }
    /// Restart the remote processor under the same channel object.
    pub fn reboot(&mut self) {
        self.boot += 1;
        self.incoming.clear();
        self.firmware = Firmware::new(self.firmware.cfg.clone());
    }
    /// Channel accesses so far.
    #[must_use]
    pub const fn accesses(&self) -> u64 {
        self.accesses
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.remove == Some(self.accesses) {
            self.vanish();
        }
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        let failed = self.firmware.faults.iter().find_map(|f| match f {
            Fault::Transport(k) => Some(*k),
            _ => None,
        });
        match failed {
            Some(k) => {
                self.firmware.hit(Fault::Transport(k));
                Err(k)
            }
            None => Ok(()),
        }
    }
}
impl Packet for Model {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        Some(self.boot)
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.incoming.len() >= self.firmware.cfg.depth {
            return Ok(false);
        }
        self.incoming.extend(self.firmware.handle(bytes));
        Ok(true)
    }
    fn try_recv(&mut self, out: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let Some(m) = self.incoming.front() else {
            return Ok(None);
        };
        let n = m.len();
        out.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(m);
        self.incoming.pop_front();
        Ok(Some(n))
    }
}
