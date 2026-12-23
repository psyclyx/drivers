//! Board data and tuning.

use crate::wire::timer::Source;
use core::time::Duration;
use hw::Bound;
use hw::time::{ms, us};

/// How long the device may take. linux: panthor, and kbase where noted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Each kind of reset. kbase: `RESET_TIMEOUT`, 500 ms. panthor has 100.
    pub reset: Bound,
    /// L2 on or off. linux: `panthor_gpu_l2_power_on()`
    pub l2: Bound,
    /// A cache flush. linux: `panthor_gpu_flush_caches()`
    pub flush: Bound,
    /// One address space command. linux: `mmu_hw_wait_ready()`
    pub as_command: Bound,
    /// Core power transitions. kbase: `wait_cores_power_trans_complete()`
    pub cores: Bound,
    /// Firmware boot. linux: `panthor_fw_start()`
    pub boot: Bound,
    /// Any global request. linux: `panthor_fw_glb_wait_acks()`
    pub global: Bound,
    /// `HALT`. linux: `panthor_fw_wait_mcu_halted()`
    pub halt: Bound,
    /// `MCU_CONTROL` off. linux: `panthor_fw_stop()`
    pub mcu_off: Bound,
    /// A group request. linux: `csgs_upd_ctx_apply_locked()`. For a suspend
    /// it comes on top of [`Config::eviction`].
    pub group: Bound,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(500), us(100)),
        l2: Bound::new(ms(20), us(100)),
        flush: Bound::new(ms(100), us(10)),
        as_command: Bound::new(ms(100), us(10)),
        cores: Bound::new(ms(50), us(10)),
        boot: Bound::new(ms(1000), ms(1)),
        global: Bound::new(ms(100), us(100)),
        halt: Bound::new(ms(1000), us(100)),
        mcu_off: Bound::new(ms(100), us(10)),
        group: Bound::new(ms(100), us(100)),
    };
}

/// Everything the registers cannot tell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// How addresses spread over the L2 slices. It must match the system
    /// interconnect: the vendor treats it as required board data.
    /// kbase: device tree `l2-hash-values`
    pub asn_hash: [u32; 3],
    /// What drives the firmware's timers, and how fast.
    pub timer: Source,
    /// How long a shader core stays on without work.
    pub core_off: Duration,
    /// How long everything must be idle before the firmware says so.
    pub idle: Duration,
    /// GPU cycles a group may go without progress, in units of 1024.
    pub progress: u32,
    /// How long work may hold up a suspend before the firmware kills it. The
    /// job fails with [`gpu::Cause::Hang`] and the group is saved after all.
    /// The driver waits this long and [`Timeouts::group`] more, so that it is
    /// never the first to lose patience, which would mean a reset. kbase
    /// takes 200 ms to 60 s.
    pub eviction: Duration,
    /// How long groups of one class run before they take turns.
    pub period: Duration,
    /// How often to check that the firmware is alive.
    pub ping: Duration,
    /// Bounds for every wait.
    pub timeouts: Timeouts,
}

impl Config {
    /// How long a group may take to leave its slot with its state saved.
    ///
    /// linux: kbase `CSG_SUSPEND_TIMEOUT_MS`, the firmware's time and
    /// `CSG_SUSPEND_TIMEOUT_HOST_ADDED_MS`
    pub(crate) const fn suspend(&self) -> Bound {
        let more = self.timeouts.group;
        more.with_limit(self.eviction.saturating_add(more.limit))
    }

    /// Zuma Pro (Pixel 9 family). `timer` is the generic timer's rate.
    #[must_use]
    pub const fn zuma_pro(timer: Source) -> Self {
        Self {
            asn_hash: [0x36_db6d, 0x5b_6db6, 0],
            timer,
            // linux: PWROFF_HYSTERESIS_US, IDLE_HYSTERESIS_US,
            // PROGRESS_TIMEOUT_CYCLES, PING_INTERVAL_MS (panthor_fw.c)
            core_off: ms(10),
            idle: us(800),
            progress: 5 * 500 * 1024,
            // linux: kbase CSG_SUSPEND_TIMEOUT_FIRMWARE_MS. panthor leaves
            // the firmware's timer alone and gives up after 100 ms.
            eviction: ms(4000),
            // linux: panthor_sched_init()
            period: ms(10),
            ping: ms(12_000),
            timeouts: Timeouts::LINUX,
        }
    }
}
