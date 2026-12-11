//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and the data path, and a surprise-removal sweep that takes the
//! UART away after every access of attach, startup, line setup, a write
//! and the drain, for each vendor layout the model emulates.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::AmbaId;
use hw::error::Kind;
use pl011::{Config, LineControl, Port, Result};
use pl011_model::{ModelConfig, Pl011Model, Variant};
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

/// Attach, `pl011_startup`, 115200 8N1, two bytes out, the drain: what a
/// console does, over any register block. Returns the baud set.
fn up<M: hw::Mmio>(sim: &S, regs: M, cfg: Config) -> Result<u32> {
    let mut port = Port::new(regs, cfg)?;
    port.startup();
    let baud = port.set_line(115_200, LineControl::N8_1, false)?;
    for b in *b"ok" {
        while !port.put(b) {
            run_within(sim, ms(100), port.flush(sim))?;
        }
    }
    run_within(sim, ms(100), port.flush(sim))?;
    Ok(baud)
}

fn model(variant: Variant) -> (S, Config) {
    let m = ModelConfig {
        variant,
        ..ModelConfig::default()
    };
    (Sim::new(Pl011Model::new(m), DMA_BASE), config_for(m))
}

fn faulty<P: Plan>(sim: &S, plan: P) -> Faulty<SimMmio<Pl011Model>, P> {
    Faulty::new(sim.mmio(), plan)
}

const VARIANTS: [Variant; 3] = [
    Variant::Arm { rev: 1 },
    Variant::Arm { rev: 3 },
    Variant::St,
];

#[test]
fn bring_up_and_data_path_pass_the_fence_and_sync_audits() {
    for v in VARIANTS {
        let (sim, mut port) = world(v);
        bring_up(&mut port);
        port.set_mctrl(pl011::Mctrl {
            loopback: true,
            ..pl011::Mctrl::default()
        });
        for b in *b"abc" {
            assert!(port.put(b));
        }
        sim.advance(ms(1));
        while port.get().is_some() {}
        let irq = port.take_irq();
        let _ = irq;
        sim.run(port.flush(&sim)).unwrap();
        port.shutdown();
        let t = sim.records();
        let map = pl011::regs::PL011;
        assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
    }
}

/// The UART leaves after `k` accesses, for every `k` bring-up makes:
/// bring-up fails with `Gone` (never a timeout or a panic) or, when only
/// trailing writes were lost, returns what the intact UART returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    for v in VARIANTS {
        let (sim, cfg) = model(v);
        let m = faulty(&sim, ());
        let clean = up(&sim, &m, cfg).unwrap();
        let n = m.accesses();
        assert!(n > 10, "{v:?}: {n}");
        for k in 0..=n {
            let (sim, cfg) = model(v);
            let m = faulty(&sim, GoneAfter { accesses: k });
            match up(&sim, &m, cfg) {
                Ok(b) => assert_eq!(b, clean, "{v:?} k = {k}"),
                Err(e) => assert_eq!(e.kind(), Kind::Gone, "{v:?} k = {k}: {e:?}"),
            }
        }
    }
}

/// The id read Linux's AMBA bus does before binding: a cell that leaves
/// during it never yields an id (`AmbaId::read_from` checks the cell id,
/// read last), so `Config::for_amba` is never fed garbage.
#[test]
fn gone_during_the_id_read_yields_no_id() {
    for v in VARIANTS {
        let (sim, _) = model(v);
        let clean = AmbaId::read_from(&sim.mmio()).unwrap();
        for k in 0..8 {
            let (sim, _) = model(v);
            let m = faulty(&sim, GoneAfter { accesses: k });
            assert_eq!(AmbaId::read_from(&m), None, "{v:?} k = {k}");
        }
        let (sim, _) = model(v);
        assert_eq!(
            AmbaId::read_from(&faulty(&sim, GoneAfter { accesses: 8 })),
            Some(clean)
        );
    }
}
