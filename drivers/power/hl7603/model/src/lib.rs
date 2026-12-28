//! I²C target with HL7603 test mode and setpoint registers.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hl7603::wire;
use hw::Instant;
use i2c_model::{Indexed, Registers, Target};
use sim::Presence;

/// Power-on register values.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Identity.
    pub id: u8,
    /// Boost control. Uncorrected parts have bit 6 set.
    pub boost: u8,
    /// Switching configuration.
    pub config: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: 0xb3,
            boost: 0x55,
            config: 0x20,
        }
    }
}
/// Injected condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Accept the next `u8` writes to a register without storing them.
    Discard(u8, u8),
    /// Refuse the next write to a register.
    Reject(u8),
    /// Report this status.
    Status(u8),
    /// Test mode never closes.
    Stuck,
}
struct File {
    regs: [u8; 256],
    fault: Option<Fault>,
    writes: Vec<(u8, u8)>,
}
impl Registers<1> for File {
    fn read(&mut self, at: u8) -> [u8; 1] {
        [self.regs[usize::from(at)]]
    }
    fn write(&mut self, at: u8, [v]: [u8; 1]) -> bool {
        match self.fault {
            Some(Fault::Reject(r)) if r == at => {
                self.fault = None;
                return false;
            }
            Some(Fault::Discard(r, n)) if r == at => {
                self.fault = (n > 1).then_some(Fault::Discard(r, n - 1));
                return true;
            }
            _ => {}
        }
        self.writes.push((at, v));
        let open = self.regs[usize::from(wire::TEST_MODE)] != 0;
        let stored = match (at, v) {
            (wire::TEST_MODE, wire::OPEN) => 1,
            (wire::TEST_MODE, wire::CLOSE) if self.fault != Some(Fault::Stuck) => 0,
            (wire::BOOST_CONTROL, _) if open => v,
            (wire::VOUT, _) => v & 0x1f,
            (wire::ILIM | wire::CONFIG_1, _) => v,
            _ => return true,
        };
        self.regs[usize::from(at)] = stored;
        true
    }
}
/// Converter with volatile registers.
pub struct Model {
    regs: Indexed<File>,
    presence: Presence,
}
impl Model {
    /// Powered chip.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 256];
        regs[usize::from(wire::ID)] = cfg.id;
        regs[usize::from(wire::CONFIG_1)] = cfg.config;
        regs[usize::from(wire::BOOST_CONTROL)] = cfg.boost;
        Self {
            regs: Indexed::new(File {
                regs,
                fault: None,
                writes: Vec::new(),
            }),
            presence: Presence::new(0),
        }
    }
    /// Register value.
    #[must_use]
    pub const fn reg(&self, at: u8) -> u8 {
        self.regs.device.regs[at as usize]
    }
    /// Stored writes in bus order.
    #[must_use]
    pub fn writes(&self) -> &[(u8, u8)] {
        &self.regs.device.writes
    }
    /// Arm a condition.
    pub fn inject(&mut self, f: Fault) {
        if let Fault::Status(v) = f {
            self.regs.device.regs[usize::from(wire::STATUS)] = v;
        } else {
            self.regs.device.fault = Some(f);
        }
    }
    /// Stop answering.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Target for Model {
    fn start(&mut self, read: bool) -> bool {
        self.presence.is_present() && self.regs.start(read)
    }
    fn read(&mut self) -> u8 {
        self.regs.read()
    }
    fn write(&mut self, v: u8) -> bool {
        self.regs.write(v)
    }
    fn stop(&mut self) {
        self.regs.stop();
    }
    fn tick(&mut self, _: Instant) -> Option<Instant> {
        None
    }
}
