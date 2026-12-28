//! Counters of the CPU subsystem that CPUCP keeps in shared memory, among
//! them the sleep statistics. linux: cpuss_telemetry.c,
//! qcom_cpuss_sleep_stats_v4.c.
//!
//! Ask [`Vendor::telemetry`] for the address, map 48 bytes there, read the
//! [`Shape`], then map the names and values that it points to.
use crate::{
    Error, Fault, Invalid, Result, Vendor, Wait, regs,
    vendor::{Algorithm, Param},
};
use hw::{
    Barrier, Bound, Diag, Fence, Mmio, Sleep,
    time::{ms, us},
    wait,
};
use scmi::Name;

/// `ELEMETRY`, as the firmware has it. linux: `SCMI_TELEMETRY_ALGO_STR`.
pub const TELEMETRY: Algorithm = Algorithm(0x454c_454d_4554_5259);

impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// Physical address of the counters.
    /// linux: `scmi_cpuss_telemetry_probe()`.
    pub async fn telemetry<H: Sleep + Diag>(&mut self, hal: &H) -> Result<u64> {
        let [low, high] = self.get(hal, &Param::new(TELEMETRY, 0, [])).await?;
        match u64::from(low) | u64::from(high) << 32 {
            0 => Err(Fault::Reply.into()),
            address => Ok(address),
        }
    }
    /// Bring the counters up to date now. linux: `set_req_update()`.
    pub async fn update_telemetry<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.set(hal, &Param::new(TELEMETRY, 1, [1, 0])).await
    }
}
/// What the memory holds. linux: struct `telemetry_global_param_t`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shape {
    /// Layout revision.
    pub revision: u16,
    /// Most CPUs.
    pub cores: u16,
    /// Most clusters.
    pub clusters: u16,
    /// Counters.
    pub counters: u32,
    /// Physical address of the names, 16 bytes each.
    pub names: u64,
    /// Physical address of the values, 8 bytes each.
    pub values: u64,
}
impl Shape {
    /// Read it from the start of the memory.
    pub fn read<M: Mmio>(head: &M) -> Result<Self> {
        let signature = head.read(regs::SIGNATURE);
        let shape = Self {
            revision: head.read(regs::REVISION) as u16,
            cores: head.read(regs::UNITS) as u16,
            clusters: (head.read(regs::UNITS) >> 16) as u16,
            counters: head.read(regs::COUNTERS),
            names: head.read(regs::NAMES),
            values: head.read(regs::VALUES),
        };
        // An address is never all ones. Linux does not check the signature
        // and does not say what it is.
        if shape.values == u64::MAX {
            return Err(Error::Gone);
        }
        if signature == 0 || shape.names == 0 || shape.values == 0 {
            return Err(Fault::Reply.into());
        }
        Ok(shape)
    }
}
/// The counters, with a window on their values.
#[derive(Debug)]
pub struct Counters<M, V> {
    head: M,
    values: V,
    count: u32,
    bound: Bound,
}
impl<M: Mmio, V: Mmio> Counters<M, V> {
    /// linux: `get_telemetry_counter_value()`, which spins without a limit.
    pub const LINUX: Bound = Bound::new(ms(10), us(5));
    /// `head` is the start of the memory, `values` the window that `shape`
    /// points to.
    pub const fn new(head: M, values: V, shape: &Shape, bound: Bound) -> Self {
        Self {
            head,
            values,
            count: shape.counters,
            bound,
        }
    }
    /// A counter by its number, or `None` if this chip does not have it.
    /// Waits while the firmware changes the counters.
    pub async fn get<H: Sleep + Diag + Barrier>(&self, hal: &H, id: u32) -> Result<Option<u64>> {
        if !self.bound.is_paced() {
            return Err(Invalid::Timing.into());
        }
        if id >= self.count {
            return Err(Invalid::Counter(id).into());
        }
        let look = || {
            let before = self.head.read(regs::SEQUENCE);
            if !before.is_multiple_of(2) {
                // All ones is odd too.
                let gone = before == u64::MAX && self.head.read(regs::VALUES) == u64::MAX;
                return gone.then_some(Err(Error::Gone));
            }
            hal.fence(Fence::DmaRead);
            let value = self.values.read(regs::VALUE.at(id as usize, 8));
            hal.fence(Fence::DmaRead);
            (self.head.read(regs::SEQUENCE) == before).then_some(Ok(value))
        };
        let value = wait::until(hal, Wait::Counters, self.bound, look).await??;
        Ok((value != u64::MAX).then_some(value))
    }
}
/// Name of a counter, such as `c2ent_20`, from the window of the names.
/// The part after the underscore says what it belongs to: `0` the whole
/// chip, `1` and a cluster number, or `2` and a CPU number.
pub fn name<M: Mmio>(names: &M, id: u32) -> Name {
    Name::from_words([0, 1, 2, 3].map(|i| names.read(regs::NAME.at(id as usize * 4 + i, 4))))
}
/// A sleep state that CPUCP counts, on the SM8850.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slept {
    /// Clock off, of a CPU.
    C2(u8),
    /// Retention, of a CPU.
    C4(u8),
    /// The cluster and its clock.
    Cl5(u8),
    /// The whole CPU subsystem.
    Ss3,
}
impl Slept {
    /// Numbers of two counters: how often, and for how long. `None` for a
    /// CPU above 7 or a cluster above 1. The unit of the time is not in the
    /// sources. linux: `qcom_create_count_file()`, compatible
    /// `qcom,cpuss-sleep-stats-v6`.
    pub const fn counters(self) -> Option<(u32, u32)> {
        let (first, unit) = match self {
            Self::C2(cpu) if cpu < 8 => (16, cpu),
            Self::C4(cpu) if cpu < 8 => (32, cpu),
            Self::Cl5(cluster) if cluster < 2 => (52, cluster),
            Self::Ss3 => (60, 0),
            _ => return None,
        };
        let count = first + unit as u32 * 2;
        Some((count, count + 1))
    }
}
