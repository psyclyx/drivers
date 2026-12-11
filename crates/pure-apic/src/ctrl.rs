//! Configuration: the quirk set, the vectors and priorities Linux
//! programs, the board facts `setup_local_APIC` consults, and the bounds
//! on every wait and fixed delay.

use core::time::Duration;

use crate::quirks::{Quirks, quirks_for};
use crate::regs::{APIC_LVR, Lvr};
use crate::transport::Transport;
use crate::wire::cpuid::{CpuId, Features};
use crate::wire::vector::{ERROR_APIC_VECTOR, LOCAL_TIMER_VECTOR, SPURIOUS_APIC_VECTOR};

/// Every bounded wait and fixed delay, with Linux's values. A bound `x`
/// is polled every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `APIC_ICR_BUSY` to clear before the next IPI
    /// (`apic_mem_wait_icr_idle_timeout`: 1000 polls 100 µs apart).
    pub icr_idle: Duration,
    /// Poll interval for the above.
    pub icr_idle_poll: Duration,
    /// How long INIT stays asserted (`init_udelay`: 0 on modern CPUs,
    /// `UDELAY_10MS_LEGACY` otherwise).
    pub init_assert: Duration,
    /// After each STARTUP IPI, before checking it was sent
    /// (`udelay(300)`, or `udelay(10)` when `init_udelay` is 0).
    pub sipi_send: Duration,
    /// After the send check, before reading `APIC_ESR` (`udelay(200)`, or
    /// `udelay(10)`).
    pub sipi_accept: Duration,
    /// The timer calibration window (`LAPIC_CAL_LOOPS` = `HZ / 10`
    /// jiffies).
    pub calibration: Duration,
}

impl Timeouts {
    /// Linux's values on a modern CPU (`init_udelay == 0`).
    pub const LINUX: Self = Self {
        icr_idle: Duration::from_millis(100),
        icr_idle_poll: Duration::from_micros(100),
        init_assert: Duration::ZERO,
        sipi_send: Duration::from_micros(10),
        sipi_accept: Duration::from_micros(10),
        calibration: Duration::from_millis(100),
    };
    /// Linux's values on a CPU that needs the MP-specification delays
    /// ([`Quirks::INIT_DELAY_10MS`]).
    pub const LINUX_LEGACY: Self = Self {
        init_assert: Duration::from_millis(10),
        sipi_send: Duration::from_micros(300),
        sipi_accept: Duration::from_micros(200),
        ..Self::LINUX
    };

    /// The set for `quirks`.
    #[must_use]
    pub const fn for_quirks(quirks: Quirks) -> Self {
        if quirks.contains(Quirks::INIT_DELAY_10MS) {
            Self::LINUX_LEGACY
        } else {
            Self::LINUX
        }
    }
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Which CPUs get LINT1 as an unmasked NMI (`apic_extnmi=`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtNmi {
    /// `APIC_EXTNMI_BSP` (the default): the boot CPU only.
    Bsp,
    /// `APIC_EXTNMI_ALL`.
    All,
    /// `APIC_EXTNMI_NONE`.
    None,
}

/// Caller-supplied configuration: what Linux decides from the CPU, the
/// command line and the firmware tables for one local APIC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Workarounds in effect.
    pub quirks: Quirks,
    /// The CPU's APIC-related features.
    pub features: Features,
    /// `SPURIOUS_APIC_VECTOR`, programmed into `APIC_SPIV`.
    pub spurious_vector: u8,
    /// `ERROR_APIC_VECTOR`, programmed into `APIC_LVTERR`.
    pub error_vector: u8,
    /// `LOCAL_TIMER_VECTOR`, programmed into `APIC_LVTT`.
    pub timer_vector: u8,
    /// The task priority `setup_local_APIC` sets: `0x10`, "accept all
    /// except vectors 0-31".
    pub task_priority: u8,
    /// This is the boot CPU (`!cpu` in `setup_local_APIC`): it takes
    /// LINT0's ExtINT when the 8259 is in use and LINT1's NMI.
    pub bsp: bool,
    /// `pic_mode`: the MP table says the board starts in PIC mode.
    pub pic_mode: bool,
    /// `ioapic_is_disabled` (`noapic`): legacy interrupts arrive through
    /// LINT0.
    pub ioapic_disabled: bool,
    /// `apic_extnmi`.
    pub extnmi: ExtNmi,
    /// The timer's input clock when known without calibration (CPUID leaf
    /// 0x15, a hypervisor leaf: `lapic_timer_period` preset), in Hz.
    pub timer_hz: Option<u64>,
    /// Use the TSC-deadline timer (`X86_FEATURE_TSC_DEADLINE_TIMER` after
    /// `apic_validate_deadline_timer`).
    pub tsc_deadline: bool,
    /// Bounds on waits and the fixed delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for the boot CPU of a modern machine with no
    /// TSC-deadline timer.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        features: Features {
            apic: true,
            x2apic: false,
            tsc_deadline: false,
            hypervisor: false,
            arat: false,
        },
        spurious_vector: SPURIOUS_APIC_VECTOR,
        error_vector: ERROR_APIC_VECTOR,
        timer_vector: LOCAL_TIMER_VECTOR,
        task_priority: 0x10,
        bsp: true,
        pic_mode: false,
        ioapic_disabled: false,
        extnmi: ExtNmi::Bsp,
        timer_hz: None,
        tsc_deadline: false,
        timeouts: Timeouts::LINUX,
    };

    /// Linux's defaults for `cpu` with `features` and an `APIC_LVR`
    /// version of `lvr_version`: the quirk set ([`quirks_for`]), the
    /// TSC-deadline decision, the INIT/SIPI delays. `bsp` marks the boot
    /// CPU. The CPU identity is the key of Linux's tables, as a PCI id is
    /// for a PCI driver.
    #[must_use]
    pub fn for_cpu(cpu: &CpuId, features: Features, bsp: bool, lvr_version: u8) -> Self {
        let quirks = quirks_for(cpu, &features, lvr_version);
        Self {
            quirks,
            features,
            bsp,
            tsc_deadline: features.tsc_deadline && !quirks.contains(Quirks::TSC_DEADLINE_ERRATUM),
            timeouts: Timeouts::for_quirks(quirks),
            ..Self::LINUX
        }
    }

    /// [`for_cpu`](Self::for_cpu) with the version read from `APIC_LVR`.
    #[must_use]
    pub fn for_regs(regs: &impl Transport, cpu: &CpuId, features: Features, bsp: bool) -> Self {
        let lvr = Lvr(regs.read32(APIC_LVR.offset));
        Self::for_cpu(cpu, features, bsp, lvr.get(Lvr::VERSION) as u8)
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::XApic;
    use crate::wire::cpuid::Vendor;
    use pure_hw::ArrayMmio;

    #[test]
    fn defaults_follow_linux() {
        let c = Config::default();
        assert_eq!(c.task_priority, 0x10);
        assert_eq!(
            (c.spurious_vector, c.error_vector, c.timer_vector),
            (0xff, 0xfe, 0xec)
        );
        assert_eq!(c.timeouts.icr_idle, Duration::from_millis(100));
        let skl = CpuId {
            vendor: Vendor::Intel,
            family: 6,
            model: 0x5e,
            stepping: 3,
            microcode: 0xc6,
        };
        let f = Features {
            apic: true,
            x2apic: true,
            tsc_deadline: true,
            hypervisor: false,
            arat: true,
        };
        let c = Config::for_cpu(&skl, f, false, 0x15);
        assert!(c.tsc_deadline && !c.bsp && c.quirks.is_empty());
        let old = CpuId {
            microcode: 0x10,
            ..skl
        };
        assert!(!Config::for_cpu(&old, f, true, 0x15).tsc_deadline);
        let m = ArrayMmio::<256>::new();
        m.set_word(0x30, 0x0005_0011);
        let c = Config::for_regs(&XApic(&m), &skl, f, true);
        assert!(c.quirks.contains(Quirks::LEGACY_APIC));
        let p5 = CpuId { family: 5, ..skl };
        assert_eq!(
            Config::for_cpu(&p5, Features::default(), true, 0x11).timeouts,
            Timeouts::LINUX_LEGACY
        );
    }
}
