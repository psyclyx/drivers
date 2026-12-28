//! PSCI firmware in OS initiated mode for the clusters of a chip. It
//! refuses a domain state while another CPU of the domain is awake.
//! Arm DEN0022E, 4.2 and 5.1.
#![forbid(unsafe_code)]
use psci_domain::Topology;
use smccc::{Monitor, Registers};

/// SUCCESS.
pub const SUCCESS: u64 = 0;
/// NOT_SUPPORTED.
pub const NOT_SUPPORTED: u64 = u64::MAX;
/// INVALID_PARAMETERS.
pub const INVALID: u64 = (-2i64).cast_unsigned();
/// DENIED.
pub const DENIED: u64 = (-3i64).cast_unsigned();

/// The firmware of up to 64 CPUs.
pub struct Firmware {
    topology: Topology,
    /// CPU that makes the next call.
    pub cpu: usize,
    /// Mask of the CPUs that run.
    pub awake: u64,
    /// OS initiated mode.
    pub shared: bool,
    /// Whether the OS can choose that mode.
    pub modes: bool,
    /// Accepted states with their CPU.
    pub accepted: Vec<(usize, u32)>,
    /// Refused states with their CPU.
    pub refused: Vec<(usize, u32)>,
    /// Calls until the conduit fails.
    pub calls_left: Option<usize>,
    /// Calls so far.
    pub calls: usize,
}
impl Firmware {
    /// All of the CPUs in `awake` run.
    pub fn new(topology: Topology, awake: u64) -> Self {
        Self {
            topology,
            cpu: 0,
            awake,
            shared: false,
            modes: true,
            accepted: vec![],
            refused: vec![],
            calls_left: None,
            calls: 0,
        }
    }
    /// An interrupt wakes the CPU.
    pub fn wake(&mut self, cpu: usize) {
        self.awake |= 1 << cpu;
    }
    /// Domains with no CPU awake.
    pub fn dark(&self) -> u8 {
        let mut mask = 0;
        for (i, d) in self.topology.domains.iter().enumerate() {
            mask |= u8::from(d.cpus & self.awake == 0) << i;
        }
        mask
    }
    fn suspend(&mut self, param: u32) -> u64 {
        let bit = 1u64 << self.cpu;
        let own = self.topology.cpus[self.cpu];
        let domain = self.topology.domains.iter().find(|d| {
            d.cpus & bit != 0 && self.shared && d.states.iter().any(|s| s.param == param)
        });
        let status = match domain {
            _ if own.iter().any(|s| s.param == param) => SUCCESS,
            Some(d) if d.cpus & self.awake & !bit == 0 => SUCCESS,
            Some(_) => DENIED,
            None => INVALID,
        };
        if status == SUCCESS {
            self.awake &= !bit;
            self.accepted.push((self.cpu, param));
        } else {
            self.refused.push((self.cpu, param));
        }
        status
    }
}
impl Monitor for Firmware {
    type Error = hw::Kind;
    fn invoke(&mut self, r: Registers) -> Result<Registers, hw::Kind> {
        if self.calls_left == Some(0) {
            return Err(hw::Kind::Gone);
        }
        self.calls_left = self.calls_left.map(|n| n - 1);
        self.calls += 1;
        let status = match r[0] {
            // PSCI_VERSION, 1.1.
            0x8400_0000 => 0x1_0001,
            // PSCI_FEATURES of CPU_SUSPEND: extended format, OS initiated.
            0x8400_000a if r[1] == 0xc400_0001 => 2 | u64::from(self.modes),
            // SET_SUSPEND_MODE.
            0x8400_000a if r[1] == 0x8400_000f && self.modes => SUCCESS,
            0x8400_000f if self.modes && r[1] < 2 => {
                self.shared = r[1] == 1;
                SUCCESS
            }
            0xc400_0001 => self.suspend(r[1] as u32),
            _ => NOT_SUPPORTED,
        };
        Ok([status, 0, 0, 0, 0, 0, 0, 0])
    }
}
