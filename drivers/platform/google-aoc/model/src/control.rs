//! Firmware end of the control service. Drives the real IPC slot
//! headers, queue indices, backpressure and delayed responses.
use crate::Service;
use aoc_command::control::{Core, Query, Region, Request, Source, Transition};

/// Sensor clock readings, in Hz.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Oscillator reading.
    pub oscillator: u32,
    /// Display clock reading.
    pub display: u32,
}
/// Control service faults.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Fault {
    /// Hold a generated reply until the fault clears.
    Delay,
    /// Reject the command without changing state.
    Refuse(i16),
    /// Corrupt an echoed map identity.
    Mismatch,
    /// Lose a reply after committing the command.
    Drop,
}
/// Simulated remote. Removal and reset are handled by the enclosing
/// controller, shared memory and doorbell.
pub struct Model {
    cfg: ModelConfig,
    fault: Option<Fault>,
    queued: Option<Vec<u8>>,
    /// Successfully mapped regions.
    pub regions: Vec<Region>,
    /// Received commands, including their independent counters.
    pub log: Vec<(Request, u8)>,
    /// Deep sleep notification.
    pub sleeping: bool,
    /// Clock-down notification.
    pub sicd: bool,
    /// Most recent sensor clock selection.
    pub source: Source,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// A new peer with empty allocation tables.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            queued: None,
            regions: Vec::new(),
            log: Vec::new(),
            sleeping: false,
            sicd: false,
            source: Source::None,
        }
    }
    /// Current peripheral inputs.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Change fault mode.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Consume at most one command or flush its delayed reply.
    /// Pass the IPC subwindow and service from the published layout.
    pub fn tick(&mut self, b: &mut [u8], service: &Service) -> bool {
        if self.queued.is_some() {
            return self.flush(b, service);
        }
        let Some(mut bytes) = service.down.recv(b) else {
            return false;
        };
        let (req, counter) = Request::parse(&bytes).expect("malformed control request");
        self.log.push((req, counter));
        let status = match self.fault {
            Some(Fault::Refuse(n)) if req.waits() && n != 0 => n,
            _ => self.apply(req, &mut bytes),
        };
        if req.waits() && self.fault != Some(Fault::Drop) {
            bytes[6..8].copy_from_slice(&status.to_le_bytes());
            if self.fault == Some(Fault::Mismatch) && matches!(req, Request::Map { .. }) {
                bytes[12] ^= 1;
            }
            self.queued = Some(bytes);
            self.flush(b, service);
        }
        true
    }
    fn flush(&mut self, b: &mut [u8], s: &Service) -> bool {
        if self.fault == Some(Fault::Delay) {
            return false;
        }
        if self
            .queued
            .as_ref()
            .is_some_and(|bytes| s.up.send(b, bytes))
        {
            self.queued = None;
            return true;
        }
        false
    }
    fn apply(&mut self, r: Request, b: &mut [u8]) -> i16 {
        match r {
            Request::Map {
                region,
                mapped: true,
            } => {
                let end = |r: Region| u64::from(r.base) + u64::from(r.size);
                if self.regions.iter().any(|a| {
                    a.handle == region.handle
                        || (u64::from(a.base) < end(region) && u64::from(region.base) < end(*a))
                }) {
                    return -16;
                }
                self.regions.push(region);
            }
            Request::Map {
                region,
                mapped: false,
            } => {
                let Some(i) = self.regions.iter().position(|a| *a == region) else {
                    return -2;
                };
                self.regions.swap_remove(i);
            }
            Request::Transition(t) => match t {
                Transition::Sleep => self.sleeping = true,
                Transition::Wake => self.sleeping = false,
                Transition::EnterSicd => self.sicd = true,
                Transition::ExitSicd => self.sicd = false,
            },
            Request::Select(s) => self.source = s,
            Request::Query(Query::Frequency(src)) => {
                let hz = match src {
                    Source::None => 0,
                    Source::Oscillator => self.cfg.oscillator,
                    Source::Display => self.cfg.display,
                };
                b[8..12].copy_from_slice(&hz.to_le_bytes());
            }
            Request::Query(Query::Version(core)) => {
                b[12..15].copy_from_slice(match core {
                    Core::A32 => b"A32",
                    Core::F1 => b"F1\0",
                    Core::Hf => b"HF\0",
                });
                b[76..81].copy_from_slice(b"model");
            }
            Request::Query(Query::Total) => b[12] = 2,
            Request::Query(Query::Info(i @ 0..=1)) => {
                b[16..23].copy_from_slice(if i == 0 { b"timed\0\0" } else { b"packets" });
                b[23] = i;
            }
            Request::Query(Query::Timed(0) | Query::Transfer(1)) => {
                for (i, v) in b[16..48].as_chunks_mut::<8>().0.iter_mut().enumerate() {
                    *v = ((1u64 << 60) + i as u64).to_le_bytes();
                }
            }
            Request::Query(_) => return -22,
        }
        0
    }
}
