//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and the interrupt paths, and a surprise-removal sweep that
//! takes the register page away after every access of bring-up.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use apic::{Config, Dest, IoApic, Ipi, LocalApic, NoMsr, Polarity, Result, Timer, Trigger, XApic};
use apic_model::{ApicModel, IOAPIC_BASE, ModelConfig};
use common::*;
use hw::error::Kind;
use hw::time::ms;
use hw::{Mmio, Window};
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim, SimMmio};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the device gone would spin here.
fn run_within<F: Future>(sim: &S, limit: Duration, fut: F) -> F::Output {
    let t0 = sim.now();
    let mut fut = pin!(fut);
    sim.run(core::future::poll_fn(|cx| {
        assert!(
            sim.now().since(t0) <= limit,
            "still pending after {limit:?}"
        );
        fut.as_mut().poll(cx)
    }))
}

/// Two CPUs, no TSC-deadline timer (so calibration programs `TMICT`), an
/// I/O APIC with 8 pins to keep the sweep short.
fn model() -> ModelConfig {
    ModelConfig {
        cpus: 2,
        tsc_deadline: false,
        ioapic_entries: 8,
        ..ModelConfig::default()
    }
}

fn cfg() -> Config {
    Config {
        timeouts: fast(),
        ..config(&model())
    }
}

/// What bring-up returns: the APIC's ID and version, whether the stale
/// ISR cleared, the I/O APIC's ID and pin count, the routed pin, and the
/// calibrated timer clock.
type Up = (u32, u8, bool, u8, u8, u8, u64);

/// `setup_local_APIC`, `clear_IO_APIC`, a GSI routed and unmasked, an IPI
/// sent, an AP started, the timer calibrated and made periodic: over any
/// register block holding both the local APIC page and the I/O APIC.
fn up<M: Mmio>(sim: &S, m: &M) -> Result<Up> {
    let cfg = cfg();
    let apic = LocalApic::new(XApic(m), cfg)?;
    let clean = apic.setup(sim)?;
    let io = IoApic::new(Window::new(m, IOAPIC_BASE), 0, false)?;
    io.clear_all(sim)?;
    let pin = io.route_gsi(5, 0x41, apic.id(), Trigger::Level, Polarity::Low)?;
    io.unmask(pin)?;
    run_within(
        sim,
        ms(100),
        apic.send(sim, Ipi::to(Dest::Physical(1), 0x40)),
    )?;
    run_within(sim, ms(100), apic.start_ap(sim, 1, 0x08))?;
    let mut t = Timer::new(apic.regs(), NoMsr, &cfg, apic.is_integrated());
    let hz = run_within(sim, ms(100), t.calibrate(sim, ms(10)))?;
    t.set_state_periodic(sim, 1_000_000)?;
    Ok((
        apic.id(),
        apic.version(),
        clean,
        io.id(),
        io.entries(),
        pin,
        hz,
    ))
}

fn faulty<P: Plan>(plan: P) -> (S, Faulty<SimMmio<ApicModel>, P>) {
    let sim = Sim::new(ApicModel::new(model()), DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

#[test]
fn bring_up_and_interrupt_paths_pass_the_fence_and_sync_audits() {
    let (sim, m) = faulty(());
    up(&sim, &m).unwrap();
    let apic = LocalApic::new(XApic(&m), cfg()).unwrap();
    apic.try_send(&sim, Ipi::to(Dest::SelfOnly, 0x50)).unwrap();
    accept(&sim, 0);
    apic.eoi();
    let t = sim.records();
    for map in [apic::regs::LAPIC, apic::regs::IOAPIC] {
        assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
    }
}

/// The page leaves after `k` accesses, for every `k` bring-up makes:
/// bring-up fails with `Gone` (never a timeout, a delivery fault, a stuck
/// remote IRR, a panic or a decoded all-ones register) or, when only
/// trailing writes were lost, returns what the intact APICs returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let (sim, m) = faulty(());
    let clean = up(&sim, &m).unwrap();
    let n = m.accesses();
    assert!(n > 100, "{n}");
    // After calibration's last TMCCT read: shutdown (LVTT read and
    // write, TMICT) and set_state_periodic (LVTT, TDCR read-modify-write,
    // TMICT), whose all-ones TDCR read only feeds a write.
    let last_read = n - 7;
    for k in 0..=n {
        let (sim, m) = faulty(GoneAfter { accesses: k });
        let r = up(&sim, &m);
        match r {
            Ok(v) => assert_eq!(v, clean, "k = {k}: Ok with a different result"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
        if k < last_read {
            assert!(r.is_err(), "k = {k}: a lost read went unnoticed");
        }
    }
}
