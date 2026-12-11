//! `probe`'s audits over the driver on a memory-mapped frame: the fence
//! and sync auditors over setup and the clock-event path, and a
//! surprise-removal sweep that takes the frame away after every access of
//! attach, setup and the first one-shot.

mod common;

use arm_timer::{ArchTimer, Config, Error, MemFrame, Result, Timer};
use arm_timer_model::{ModelConfig, TimerModel};
use common::*;
use hw::error::Kind;
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim};

#[test]
fn setup_and_oneshots_pass_the_fence_and_sync_audits() {
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    timer.configure_evtstream();
    timer.set_next_event_ns(1_000_000).unwrap();
    sim.advance(ms(1));
    assert!(timer.take_irq());
    let cval = timer.counter() + 1000;
    timer.set_deadline(cval).unwrap();
    timer.shutdown();
    let t = sim.records();
    let map = arm_timer::regs::frame::CNTBASE;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

/// What attach decided.
type Up = (u32, u32, u64);

/// Attach, `__arch_timer_setup`'s register side and a first one-shot.
fn up<M: hw::Mmio>(regs: M) -> Result<Up> {
    let timer = ArchTimer::new(
        MemFrame::new(regs),
        Config::for_cpu(Timer::Virt, Some(0x411f_d071)),
    )?;
    bring_up_on(&timer);
    timer.set_next_event_ns(1_000_000)?;
    Ok((timer.rate(), timer.counter_width(), timer.max_delta()))
}

fn bring_up_on<S: arm_timer::SysReg>(timer: &ArchTimer<S>) {
    timer.shutdown();
    timer.set_user_access();
}

fn faulty(plan: impl Plan) -> (Sim<TimerModel>, Faulty<sim::SimMmio<TimerModel>, impl Plan>) {
    let sim = Sim::new(TimerModel::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

/// The frame leaves after `k` accesses, for every `k` of attach, setup
/// and the first one-shot: the first fallible step fails with `Gone`
/// (never a one-shot programmed from an all-ones counter), or, when only
/// the final writes were lost, the result is what the intact frame gave.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let (_sim, m) = faulty(());
    let clean = up(&m).unwrap();
    let n = m.accesses();
    assert_eq!(n, 9, "frq, CTL rmw, CNTEL0ACR rmw, CTL, CNTVCT, CVAL, CTL");
    for k in 0..=n {
        let (_sim, m) = faulty(GoneAfter { accesses: k });
        match up(&m) {
            Ok(v) => {
                assert_eq!(v, clean, "k = {k}");
                // Only the one-shot's two writes can be lost unnoticed.
                assert!(k >= n - 2, "k = {k}: a lost read went unnoticed");
            }
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
    }
}

#[test]
fn a_gone_frame_is_not_a_firing_timer() {
    // Fault sweep finding: an all-ones `CTL` has ISTATUS set, so
    // `take_irq` reported a vanished frame as this timer's interrupt and
    // `set_next_event` programmed it from an all-ones counter.
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    sim.with_device(|m, _| m.vanish());
    assert!(!timer.take_irq());
    assert_eq!(timer.set_next_event(100), Err(Error::Gone));
    assert_eq!(timer.set_deadline(5), Err(Error::Gone), "not Invalid");
}
