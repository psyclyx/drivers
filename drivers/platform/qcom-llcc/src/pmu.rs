//! Reads from the cache per CPU, `qcom,llcc-pmu-ver3`.
//! linux: drivers/perf/qcom_llcc_pmu.c.
use crate::{
    Error, Invalid, Result,
    regs::lagg::{MON_CFG, MON_CNT},
};
use hw::Mmio;

/// Counter of each physical CPU on Canoe. linux: `qcom,idx-tbl`.
pub const CANOE_CPUS: [u8; 8] = [2, 3, 4, 5, 6, 7, 0, 1];
/// Bytes of one count of the hardware. linux: `SCALING_FACTOR`. The
/// driver gives no unit, only the shift.
pub const SCALE: u64 = 8;
const ENABLE: u32 = 1;
const CLEAR: u32 = 1 << 4;

/// The counters. Each one has 24 bits and no interrupt, so somebody has to
/// sample before it wraps.
pub struct Pmu<M> {
    m: M,
    counter: [u8; 8],
    total: [u64; 8],
}
impl<M: Mmio> Pmu<M> {
    /// The `lagg-base` window and the counter of each CPU.
    pub const fn new(m: M, counter: [u8; 8]) -> Self {
        Self {
            m,
            counter,
            total: [0; 8],
        }
    }
    fn index(&self, cpu: u8) -> Result<usize> {
        match self.counter.get(usize::from(cpu)) {
            Some(&n) if n < 8 => Ok(usize::from(n)),
            _ => Err(Invalid::Cpu(cpu).into()),
        }
    }
    fn set(&self, n: usize, clear: u32, set: u32) -> Result<()> {
        let r = MON_CFG.at(n, 4);
        match self.m.read(r) {
            u32::MAX => Err(Error::Gone),
            v => {
                self.m.write(r, (v & !clear) | set);
                Ok(())
            }
        }
    }
    /// Count the reads of a CPU. linux: mon_enable.
    pub fn enable(&mut self, cpu: u8) -> Result<()> {
        self.set(self.index(cpu)?, 0, ENABLE)
    }
    /// Stop. The total stays. linux: mon_disable.
    pub fn disable(&mut self, cpu: u8) -> Result<()> {
        self.sample(cpu)?;
        self.set(self.index(cpu)?, ENABLE, 0)
    }
    /// Add what was counted since the last sample, and restart from zero.
    /// Returns the total. linux: qcom_llcc_event_read.
    pub fn sample(&mut self, cpu: u8) -> Result<u64> {
        let n = self.index(cpu)?;
        self.set(n, ENABLE, 0)?;
        let raw = self.m.read(MON_CNT.at(n, 4));
        self.set(n, 0, CLEAR)?;
        self.set(n, CLEAR, 0)?;
        self.set(n, 0, ENABLE)?;
        // Only now: every access after the count was answered.
        let total = &mut self.total[usize::from(cpu)];
        *total = total.wrapping_add(scaled(raw));
        Ok(*total)
    }
}
/// 24 valid bits, scaled.
#[must_use]
pub const fn scaled(raw: u32) -> u64 {
    (raw & 0xff_ffff) as u64 * SCALE
}
