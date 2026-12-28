//! Firmware with software delegated exceptions, Arm DEN0054. It keeps the
//! state of each event on each CPU and records which handlers it calls.
#![forbid(unsafe_code)]
use smccc::{Monitor, Registers};
use std::collections::BTreeMap;

/// NOT_SUPPORTED.
pub const NOT_SUPPORTED: i64 = -1;
/// INVALID_PARAMETERS.
pub const INVALID: i64 = -2;
/// DENIED.
pub const DENIED: i64 = -3;
/// PENDING.
pub const PENDING: i64 = -5;

/// State of an event.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Slot {
    /// Entry point and argument.
    pub handler: Option<(u64, u64)>,
    /// It can come.
    pub enabled: bool,
    /// Its handler runs.
    pub running: bool,
    /// Remove it when the handler ends.
    pub leaving: bool,
}
/// The firmware.
#[derive(Debug)]
pub struct Firmware {
    /// CPU that makes the next call.
    pub cpu: u8,
    /// Result of the version call.
    pub version: i64,
    /// Events that exist: shared and critical.
    pub events: BTreeMap<u32, (bool, bool)>,
    /// Their states, by CPU for private events.
    pub slots: BTreeMap<(u32, u8), Slot>,
    /// Mask of the CPUs that take events.
    pub open: u64,
    /// Handlers that ran: CPU, event, entry point and argument.
    pub calls: Vec<(u8, u32, u64, u64)>,
    /// Signals that wait for their CPU to open.
    pub waiting: Vec<u8>,
    /// Refuse the next call of a function.
    pub refuse: Option<(u64, i64)>,
    /// Calls until the conduit fails.
    pub calls_left: Option<usize>,
    /// Calls so far.
    pub count: usize,
}
impl Default for Firmware {
    fn default() -> Self {
        Self {
            cpu: 0,
            version: 1 << 48,
            // The software event, the watchdog of Qualcomm and a private
            // critical one.
            events: BTreeMap::from([
                (0, (false, false)),
                (0x4000_0000, (true, false)),
                (0x10, (false, true)),
            ]),
            slots: BTreeMap::new(),
            open: 0,
            calls: vec![],
            waiting: vec![],
            refuse: None,
            calls_left: None,
            count: 0,
        }
    }
}
impl Firmware {
    // A shared event has one state for all CPUs.
    fn key(&self, id: u32) -> Option<(u32, u8)> {
        let (shared, _) = self.events.get(&id)?;
        Some((id, if *shared { 0 } else { self.cpu }))
    }
    /// The state of an event on the current CPU.
    pub fn slot(&self, id: u32) -> Slot {
        let key = self.key(id).expect("no such event");
        self.slots.get(&key).copied().unwrap_or_default()
    }
    /// Raise an event on the current CPU. Returns whether its handler runs
    /// now.
    pub fn raise(&mut self, id: u32) -> bool {
        let slot = self.slot(id);
        let Some((entry, argument)) = slot.handler else {
            return false;
        };
        if !slot.enabled || slot.running || self.open >> self.cpu & 1 == 0 {
            return false;
        }
        let key = self.key(id).unwrap();
        self.slots.get_mut(&key).unwrap().running = true;
        self.calls.push((self.cpu, id, entry, argument));
        true
    }
    /// The handler of an event ends.
    pub fn finish(&mut self, id: u32) {
        let key = self.key(id).unwrap();
        let slot = self.slots.get_mut(&key).unwrap();
        assert!(slot.running);
        slot.running = false;
        if slot.leaving {
            *slot = Slot::default();
        }
    }
    fn change(&mut self, function: u64, id: u32, a: u64, b: u64) -> i64 {
        let Some(key) = self.key(id) else {
            return INVALID;
        };
        let slot = self.slots.entry(key).or_default();
        match (function, slot.handler) {
            (1, None) => {
                slot.handler = Some((a, b));
                0
            }
            (2 | 3, Some(_)) if !slot.leaving => {
                slot.enabled = function == 2;
                0
            }
            (7, Some(_)) if slot.running => {
                slot.leaving = true;
                slot.enabled = false;
                PENDING
            }
            (7, Some(_)) => {
                *slot = Slot::default();
                0
            }
            _ => DENIED,
        }
    }
    fn reset(&mut self, shared: bool) -> i64 {
        let (events, cpu) = (&self.events, self.cpu);
        self.slots
            .retain(|(id, c), _| events[id].0 != shared || !shared && *c != cpu);
        0
    }
    fn serve(&mut self, function: u64, r: &Registers) -> i64 {
        let id = r[1] as u32;
        match function {
            0 => self.version,
            1 | 2 | 3 | 7 => self.change(function, id, r[2], r[3]),
            // Registers of the interrupted code count up from 0x100.
            4 => (0x100 + r[1]).cast_signed(),
            9 => match (self.events.get(&id), r[2]) {
                (Some(e), 0) => i64::from(e.0),
                (Some(e), 2) => i64::from(e.1),
                _ => INVALID,
            },
            11 => {
                self.open &= !(1 << self.cpu);
                0
            }
            12 => {
                self.open |= 1 << self.cpu;
                if self.waiting.contains(&self.cpu) {
                    let cpu = self.cpu;
                    self.waiting.retain(|c| *c != cpu);
                    self.raise(0);
                }
                0
            }
            15 if r[1] == 0 && r[2] < 64 => {
                let caller = core::mem::replace(&mut self.cpu, r[2] as u8);
                if !self.raise(0) {
                    self.waiting.push(self.cpu);
                }
                self.cpu = caller;
                0
            }
            15 => INVALID,
            17 | 18 => self.reset(function == 18),
            _ => NOT_SUPPORTED,
        }
    }
}
impl Monitor for Firmware {
    type Error = hw::Kind;
    fn invoke(&mut self, r: Registers) -> Result<Registers, hw::Kind> {
        if self.calls_left == Some(0) {
            return Err(hw::Kind::Gone);
        }
        self.calls_left = self.calls_left.map(|n| n - 1);
        self.count += 1;
        let function = r[0].wrapping_sub(0xc400_0020);
        let status = match self.refuse.take_if(|(f, _)| *f == function) {
            Some((_, status)) => status,
            None => self.serve(function, &r),
        };
        Ok([status.cast_unsigned(), 0, 0, 0, 0, 0, 0, 0])
    }
}
