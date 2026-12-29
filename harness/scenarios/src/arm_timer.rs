//! The Arm generic timer through `halos-arm-timer`, on this PE's own system
//! registers (QEMU `-cpu cortex-a57`, EL1, no EL2: Linux would pick the
//! virtual timer, `arch_timer_select_ppi`).
//!
//! * `arm_timer_oneshot`: attach (read `CNTFRQ_EL0`), Linux's per-CPU set-up
//!   (`arch_timer_shutdown`, `arch_counter_set_user_access`), program a
//!   1 ms one-shot, poll `ISTATUS` and check it fired no earlier than asked
//!   and that the handler masks it; reject a delta beyond `max_delta`;
//!   switch the event stream on and off again.
//!
//! Interrupt delivery through the GIC is the `gic` scenario's.

use core::arch::asm;
use core::time::Duration;
use halos::pure::drivers::{arm_timer, hw};

use halos::pure::drivers::arm_timer::{
    ArchTimer, Cntkctl, Config, Ctl, Error, Invalid, SysReg, Timer,
};
use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::wait::{self, Bound};

use crate::ctx::Ctx;
use crate::runner::Result;
use crate::{ensure, fail, println};

/// `CNTx_*_EL0` and `CNTKCTL_EL1` of the PE running this code, with the
/// `isb`s `arch/arm64/include/asm/arch_timer.h` issues.
pub struct El1Timer;

// SAFETY (for every block below): reading or writing the EL1/EL0 generic
// timer registers is permitted at EL1, touches no memory, and only changes
// timer state this harness owns.
impl SysReg for El1Timer {
    fn cntfrq(&self) -> u32 {
        let v: u64;
        // SAFETY: see the impl comment.
        unsafe { asm!("mrs {}, cntfrq_el0", out(reg) v, options(nomem, nostack, preserves_flags)) };
        v as u32
    }
    fn counter(&self, timer: Timer) -> u64 {
        let v: u64;
        match timer {
            // SAFETY: see the impl comment.
            Timer::Virt => unsafe {
                asm!("isb", "mrs {}, cntvct_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
            // SAFETY: see the impl comment.
            Timer::Phys => unsafe {
                asm!("isb", "mrs {}, cntpct_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
        }
        v
    }
    fn ctl(&self, timer: Timer) -> Ctl {
        let v: u64;
        match timer {
            // SAFETY: see the impl comment.
            Timer::Virt => unsafe {
                asm!("mrs {}, cntv_ctl_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
            // SAFETY: see the impl comment.
            Timer::Phys => unsafe {
                asm!("mrs {}, cntp_ctl_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
        }
        Ctl(v as u32)
    }
    fn set_ctl(&self, timer: Timer, v: Ctl) {
        let v = u64::from(v.0);
        match timer {
            // SAFETY: see the impl comment.
            Timer::Virt => unsafe {
                asm!("msr cntv_ctl_el0, {}", "isb", in(reg) v, options(nomem, nostack, preserves_flags));
            },
            // SAFETY: see the impl comment.
            Timer::Phys => unsafe {
                asm!("msr cntp_ctl_el0, {}", "isb", in(reg) v, options(nomem, nostack, preserves_flags));
            },
        }
    }
    fn cval(&self, timer: Timer) -> u64 {
        let v: u64;
        match timer {
            // SAFETY: see the impl comment.
            Timer::Virt => unsafe {
                asm!("mrs {}, cntv_cval_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
            // SAFETY: see the impl comment.
            Timer::Phys => unsafe {
                asm!("mrs {}, cntp_cval_el0", out(reg) v, options(nomem, nostack, preserves_flags));
            },
        }
        v
    }
    fn set_cval(&self, timer: Timer, v: u64) {
        match timer {
            // SAFETY: see the impl comment.
            Timer::Virt => unsafe {
                asm!("msr cntv_cval_el0, {}", in(reg) v, options(nomem, nostack, preserves_flags));
            },
            // SAFETY: see the impl comment.
            Timer::Phys => unsafe {
                asm!("msr cntp_cval_el0, {}", in(reg) v, options(nomem, nostack, preserves_flags));
            },
        }
    }
    fn cntkctl(&self) -> Cntkctl {
        let v: u64;
        // SAFETY: see the impl comment.
        unsafe {
            asm!("mrs {}, cntkctl_el1", out(reg) v, options(nomem, nostack, preserves_flags));
        }
        Cntkctl(v as u32)
    }
    fn set_cntkctl(&self, v: Cntkctl) {
        // SAFETY: see the impl comment.
        unsafe {
            asm!("msr cntkctl_el1, {}", "isb", in(reg) u64::from(v.0), options(nomem, nostack, preserves_flags));
        }
    }
}

/// `MIDR_EL1`, for the broken-`CVAL` list.
pub fn midr() -> u32 {
    let v: u64;
    // SAFETY: reading MIDR_EL1 has no side effects.
    unsafe { asm!("mrs {}, midr_el1", out(reg) v, options(nomem, nostack, preserves_flags)) };
    v as u32
}

/// The virtual timer of this PE, attached and set up the way Linux's
/// `__arch_timer_setup` leaves it.
pub fn attach() -> core::result::Result<ArchTimer<El1Timer>, Error> {
    let timer = ArchTimer::new(El1Timer, Config::for_cpu(Timer::Virt, Some(midr())))?;
    timer.shutdown();
    timer.set_user_access();
    Ok(timer)
}

/// Program a one-shot and watch it fire.
pub fn oneshot(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let timer = match attach() {
        Ok(t) => t,
        Err(e) => fail!("attach: {e}"),
    };
    println!(
        "  CNTFRQ {} Hz, {}-bit counter, max delta {} ticks, MIDR {:#010x}",
        timer.rate(),
        timer.counter_width(),
        timer.max_delta(),
        midr()
    );
    ensure!(!timer.is_enabled(), "shutdown left the timer enabled");
    let k = El1Timer.cntkctl();
    ensure!(
        k.is_set(Cntkctl::EL0VCTEN) && !k.is_set(Cntkctl::EVNTEN),
        "CNTKCTL {k:?}"
    );

    let t0 = hal.now();
    let c0 = timer.counter();
    if let Err(e) = timer.set_next_event_ns(1_000_000) {
        fail!("set_next_event: {e}");
    }
    let cval = El1Timer.cval(Timer::Virt);
    ensure!(
        cval == c0 + timer.ticks_for_ns(1_000_000) || cval > c0,
        "CVAL {cval} vs counter {c0}"
    );
    let bound = Bound::new(Duration::from_millis(100), Duration::from_micros(10));
    let fired = block_on(
        wait::until(hal, TimerPending, bound, || {
            timer.is_pending().then_some(())
        }),
        || {},
    );
    let elapsed = hal.now() - t0;
    if fired.is_err() {
        fail!(
            "timer did not fire within 100 ms (CTL {:?})",
            El1Timer.ctl(Timer::Virt)
        );
    }
    println!(
        "  fired after {elapsed:?}; counter {} >= CVAL {cval}",
        timer.counter()
    );
    ensure!(
        elapsed >= Duration::from_millis(1),
        "fired early: {elapsed:?}"
    );
    ensure!(timer.counter() >= cval, "ISTATUS before CVAL");
    ensure!(timer.take_irq(), "handler did not claim it");
    ensure!(
        El1Timer.ctl(Timer::Virt).is_set(Ctl::IMASK),
        "handler did not mask"
    );
    timer.shutdown();
    ensure!(!timer.is_enabled(), "still enabled");

    match timer.set_next_event(timer.max_delta() + 1) {
        Err(Error::Invalid(Invalid::DeltaTooLarge { .. })) => {}
        r => fail!("oversized delta: {r:?}"),
    }
    let div = timer.configure_evtstream();
    let k = El1Timer.cntkctl();
    println!("  event stream divider {div}: CNTKCTL {k:?}");
    ensure!(k.is_set(Cntkctl::EVNTEN), "event stream not enabled");
    timer.set_user_access();
    ensure!(
        !El1Timer.cntkctl().is_set(Cntkctl::EVNTEN),
        "event stream left on"
    );
    Ok(())
}

/// What the scenario waits for (the driver itself never waits).
#[derive(Clone, Copy)]
struct TimerPending;
impl hw::Label for TimerPending {
    const DEVICE: &'static str = arm_timer::DEVICE;
    fn name(&self) -> &'static str {
        "TimerPending"
    }
}
