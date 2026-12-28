//! The smaller algorithms: counter map, cache heuristics, CPU trip
//! temperature, thread migration hints and logs.
use super::{Algorithm, Param, Vendor};
use crate::{Fault, Result, Unsupported};
use hw::{Diag, Mmio, Sleep};
use scmi::Name;

/// `PMUMAP`: which hardware counter has which event. linux:
/// dcvs/pmu_lib.c.
pub const COUNTERS: Algorithm = Algorithm(0x504d_554d_4150);
/// `HEURSCID`: the cache slice that CPUCP switches by CPU frequency.
/// linux: llcc_heuristics.c.
pub const SLICE: Algorithm = Algorithm(0x4845_5552_5343_4944);
/// `dyntj`, first letter in the lowest byte. linux:
/// drivers/thermal/qcom/qti_dynamic_hw_trip.c.
pub const TRIP: Algorithm = Algorithm(0x6a_746e_7964);
/// `FAST`. linux: cpucp_fast.c.
pub const FAST: Algorithm = Algorithm(0x4641_5354);
/// `CPUCPCTL`. linux: cpucp_log.c.
pub const CONTROL: Algorithm = Algorithm(0x4350_5543_5043_544c);

/// Events that CPUCP knows. linux: enum `cpucp_ev_idx`.
pub const EVENTS: usize = 9;
/// No counter for an event.
pub const NO_COUNTER: u8 = 0xff;
/// The counter index of each event on each CPU, by physical CPU number.
/// Events from the activity monitors stay [`NO_COUNTER`].
pub fn counters(map: &[[u8; EVENTS]; 8]) -> Param {
    let mut words = [0; 18];
    let bytes = map.as_flattened();
    for (to, b) in words.iter_mut().zip(bytes.as_chunks::<4>().0) {
        *to = u32::from_le_bytes(*b);
    }
    Param::new(COUNTERS, 11, words)
}
/// Let CPUCP read the counters that the CPUs save before they sleep.
pub const fn counter_cache(on: bool) -> Param {
    Param::new(COUNTERS, 13, [on as u32])
}

/// When CPUCP switches a cache slice, for eight CPU clock domains.
/// linux: struct `scid_heuristics_params_v2`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SliceRule {
    /// Slice id.
    pub slice: u32,
    /// CPU frequency in kHz.
    pub khz: [u32; 8],
    /// Time above it. The unit is up to the firmware.
    pub residency: [u32; 8],
}
impl SliceRule {
    /// SM8850, from its device tree.
    pub const CANOE: Self = Self {
        slice: 28,
        khz: [
            1_065_600, 1_065_600, 1_065_600, 1_065_600, 1_065_600, 1_065_600, 1_255_680, 1_255_680,
        ],
        residency: [1500; 8],
    };
    /// The parameter that starts it.
    pub fn param(&self) -> Param {
        let mut words = [0; 18];
        words[0] = self.slice;
        words[1..9].copy_from_slice(&self.khz);
        words[9..17].copy_from_slice(&self.residency);
        words[17] = 1;
        Param::new(SLICE, 0, words)
    }
    /// The parameter that ends it.
    pub const fn off() -> Param {
        Param::new(SLICE, 1, [0; 18])
    }
}

/// The CPU of a hint from the channel of [`FAST`]. The processor found that
/// one thread should move between CPUs. `None` in the inner value is no
/// CPU in particular. linux: `qcom_cpucp_fast_rx()`.
pub const fn hint(command: u64) -> Option<u8> {
    let cpu = command as u8;
    if cpu == 0xff { None } else { Some(cpu) }
}

impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// Set the temperature in millidegrees at which the hardware slows the
    /// cluster down. linux: `qcom_scmi_vp_set_trip_temp()`.
    pub async fn set_trip<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        cluster: u32,
        millidegrees: i32,
    ) -> Result<()> {
        let p = Param::new(TRIP, 1, [cluster, millidegrees.cast_unsigned()]);
        self.set(hal, &p).await
    }
    /// Read it. linux: `qcom_scmi_vp_get_trip_temp()`.
    pub async fn trip<H: Sleep + Diag>(&mut self, hal: &H, cluster: u32) -> Result<i32> {
        let [t] = self.get(hal, &Param::new(TRIP, 1, [cluster])).await?;
        Ok(t.cast_signed())
    }
    /// Start the hints for thread migration, with the values of the
    /// firmware. linux: `qcom_fast_scmi_discovery()`.
    pub async fn start_hints<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let [version] = self.get(hal, &Param::new(FAST, 1, [])).await?;
        if version < 0x1_0000 {
            return Err(Unsupported::Version(version).into());
        }
        let [policies] = self.get(hal, &Param::new(FAST, 3, [])).await?;
        if policies != 3 {
            return Err(Fault::Reply.into());
        }
        self.start(hal, &Param::new(FAST, 1, [1, 0])).await
    }
    /// Stop the hints.
    pub async fn stop_hints<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.stop(hal, &Param::new(FAST, 1, [0, 0])).await
    }
    /// Log level of the whole firmware. linux: `set_log_level()`.
    pub async fn set_log_level<H: Sleep + Diag>(&mut self, hal: &H, level: u64) -> Result<()> {
        let words = [level as u32, (level >> 32) as u32];
        self.set(hal, &Param::new(CONTROL, 1, words)).await
    }
    /// Log level of one module. linux: `set_module_log_level()`.
    pub async fn set_module_log_level<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        module: u32,
        level: u32,
    ) -> Result<()> {
        let p = Param::new(CONTROL, 5, [module, level]);
        self.set(hal, &p).await
    }
    /// Name of a module, 16 of up to 32 bytes, and how many modules come
    /// after it. linux: `get_module_ids()`.
    pub async fn log_module<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        module: u32,
    ) -> Result<(Name, u32)> {
        let p = Param::new(CONTROL, 5, [module]);
        let r: [u32; 10] = self.get(hal, &p).await?;
        Ok((Name::from_words([r[1], r[2], r[3], r[4]]), r[9]))
    }
    /// Write the log to DRAM and ring now. linux: `flush_cpucp_log()`.
    pub async fn flush_log<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.set(hal, &Param::new(CONTROL, 3, [1, 0])).await
    }
}
