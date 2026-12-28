//! The memory latency governor. CPUCP counts the cache misses of each CPU
//! and raises memory clocks. The CPUs only configure it.
//! linux: dcvs/memlat.c, `cpucp_memlat_init()`.
use super::{Algorithm, Param, Vendor};
use crate::{Invalid, Result};
use hw::{Diag, Mmio, Sleep};

/// `MEMLAT`.
pub const ALGORITHM: Algorithm = Algorithm(0x4d45_4d4c_4154);
/// Rows of a frequency map.
pub const MAP_ROWS: usize = 14;

const SET_GROUP: u32 = 16;
const SET_MONITOR: u32 = 17;
const SET_COMMON_EVENTS: u32 = 18;
const SET_GROUP_EVENTS: u32 = 19;
const GET_ADAPTIVE_FREQUENCY: u32 = 22;
const SAMPLE_MS: u32 = 31;
const MONITOR_MAP: u32 = 32;
const GET_FREQUENCY: u32 = 35;
const START_TIMER: u32 = 36;
const STOP_TIMER: u32 = 37;

/// A memory whose clock the governor scales.
/// linux: enum `dcvs_hw_type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Memory {
    /// DRAM.
    Ddr = 0,
    /// Last level cache.
    Llcc = 1,
    /// L3 cache.
    L3 = 2,
    /// Latency mode of the DRAM controller. Its frequencies are 0 and 1.
    DdrQos = 3,
}
/// A number of one monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Tunable {
    /// Instructions per miss below which the CPU waits for memory.
    IpmCeiling = 23,
    /// Least percent of cycles that the front end stalls.
    FrontStallFloor = 24,
    /// Least percent of cycles that the back end stalls.
    BackStallFloor = 25,
    /// Percent of write-backs.
    WritebackPercent = 26,
    /// Instructions per miss for the write-back rule.
    WritebackFilter = 27,
    /// Percent to scale the CPU frequency with.
    ScalePercent = 28,
    /// MHz at which that scaling ends.
    ScaleCeilingMhz = 29,
    /// MHz at which it starts.
    ScaleFloorMhz = 30,
    /// Lowest vote.
    MinFrequency = 33,
    /// Highest vote.
    MaxFrequency = 34,
}
/// CPUs that vote together, with their map.
#[derive(Clone, Copy, Debug)]
pub struct Monitor<'a> {
    /// Physical CPUs, one bit each.
    pub cpus: u32,
    /// Name in the logs of the processor, at most 19 bytes.
    pub name: &'a str,
    /// Votes by CPU frequency alone.
    pub compute: bool,
    /// CPU MHz and the memory clock from there on: MHz, or the mode for
    /// [`Memory::DdrQos`].
    pub map: &'a [(u16, u16)],
}
/// A memory with its monitors.
#[derive(Clone, Copy, Debug)]
pub struct Group<'a> {
    /// Memory.
    pub memory: Memory,
    /// Counter with the misses, a CPUCP event number.
    pub misses: u8,
    /// Lowest vote.
    pub min: u32,
    /// Highest vote.
    pub max: u32,
    /// Monitors.
    pub monitors: &'a [Monitor<'a>],
}
/// The whole configuration.
#[derive(Clone, Copy, Debug)]
pub struct Governor<'a> {
    /// All CPUs, one bit each.
    pub cpus: u32,
    /// Event number of the instructions.
    pub instructions: u8,
    /// Event number of the cycles.
    pub cycles: u8,
    /// Milliseconds between samples. Linux takes 8.
    pub sample_ms: u32,
    /// Groups.
    pub groups: &'a [Group<'a>],
}

/// Values of a new monitor. linux: `memlat_mon_probe()`.
pub const DEFAULTS: [(Tunable, u32); 8] = [
    (Tunable::IpmCeiling, 400),
    (Tunable::FrontStallFloor, 0),
    (Tunable::BackStallFloor, 0),
    (Tunable::WritebackPercent, 100),
    (Tunable::WritebackFilter, 25_000),
    (Tunable::ScalePercent, 0),
    (Tunable::ScaleCeilingMhz, 5000),
    (Tunable::ScaleFloorMhz, 5000),
];

const fn param<const N: usize>(id: u32, value: [u32; N]) -> Param {
    Param::new(ALGORITHM, id, value)
}
/// Events that a map does not have.
const NONE: u8 = 0xff;
fn events(id: u32, memory: u32, count: u32, events: [u8; 4]) -> Param {
    param(id, [count, memory, u32::from_le_bytes(events)])
}
fn node(id: u32, cpus: u32, memory: Memory, kind: u32, index: u32, name: &str) -> Param {
    let mut bytes = [0; 20];
    for (to, from) in bytes[..19].iter_mut().zip(name.bytes()) {
        *to = from;
    }
    let mut words = [0; 9];
    words[..4].copy_from_slice(&[cpus, memory as u32, kind, index]);
    for (to, from) in words[4..].iter_mut().zip(bytes.as_chunks::<4>().0) {
        *to = u32::from_le_bytes(*from);
    }
    param(id, words)
}
/// A tunable of the monitor `index` of a memory.
pub fn tunable(memory: Memory, index: u32, what: Tunable, value: u32) -> Param {
    param(what as u32, [memory as u32, index, value])
}
fn map(memory: Memory, index: u32, rows: &[(u16, u16)]) -> Result<Param> {
    if rows.is_empty() || rows.len() > MAP_ROWS {
        return Err(Invalid::Map(rows.len()).into());
    }
    let mut words = [0; 3 + MAP_ROWS];
    words[0] = memory as u32;
    words[1] = index;
    words[2] = rows.len() as u32;
    for (to, (cpu, mem)) in words[3..].iter_mut().zip(rows) {
        *to = u32::from(*cpu) | u32::from(*mem) << 16;
    }
    Ok(param(MONITOR_MAP, words))
}

impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// Configure all monitors and start sampling. After an error the
    /// governor does not run and the call can be repeated.
    pub async fn memlat<H: Sleep + Diag>(&mut self, hal: &H, g: &Governor<'_>) -> Result<()> {
        let common = [g.instructions, g.cycles, NONE, NONE];
        let p = events(SET_COMMON_EVENTS, u32::from(NONE), 4, common);
        self.set(hal, &p).await?;
        for group in g.groups {
            let memory = group.memory;
            let p = node(SET_GROUP, g.cpus, memory, 0, 0, "");
            self.set(hal, &p).await?;
            let own = [group.misses, NONE, NONE, NONE];
            let p = events(SET_GROUP_EVENTS, memory as u32, 3, own);
            self.set(hal, &p).await?;
            for (i, m) in (0..).zip(group.monitors) {
                self.monitor(hal, group, i, m).await?;
            }
        }
        self.set(hal, &param(SAMPLE_MS, [g.sample_ms])).await?;
        if g.groups.iter().all(|g| g.monitors.is_empty()) {
            return Ok(());
        }
        self.start(hal, &param(START_TIMER, [])).await
    }
    // linux: configure_cpucp_mon().
    async fn monitor<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        group: &Group<'_>,
        i: u32,
        m: &Monitor<'_>,
    ) -> Result<()> {
        let memory = group.memory;
        let rows = map(memory, i, m.map)?;
        let kind = u32::from(m.compute);
        let p = node(SET_MONITOR, m.cpus, memory, kind, i, m.name);
        self.set(hal, &p).await?;
        for (what, value) in DEFAULTS {
            self.set(hal, &tunable(memory, i, what, value)).await?;
        }
        self.set(hal, &rows).await?;
        for (what, value) in [
            (Tunable::MinFrequency, group.min),
            (Tunable::MaxFrequency, group.max),
        ] {
            self.set(hal, &tunable(memory, i, what, value)).await?;
        }
        Ok(())
    }
    /// Stop sampling.
    pub async fn memlat_stop<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.stop(hal, &param(STOP_TIMER, [])).await
    }
    /// The present vote of a monitor. linux: `show_cur_freq()`.
    pub async fn memlat_vote<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        memory: Memory,
        index: u32,
    ) -> Result<u32> {
        let p = param(GET_FREQUENCY, [memory as u32, index, 0]);
        let [v] = self.get(hal, &p).await?;
        Ok(v)
    }
    /// The present vote for a memory after the adaptive rule.
    /// linux: `show_adaptive_cur_freq()`.
    pub async fn memlat_adaptive<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        memory: Memory,
    ) -> Result<u32> {
        let p = param(GET_ADAPTIVE_FREQUENCY, [memory as u32, 0, 0]);
        let [v] = self.get(hal, &p).await?;
        Ok(v)
    }
}
