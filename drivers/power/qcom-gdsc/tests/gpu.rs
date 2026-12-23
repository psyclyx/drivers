//! The graphics domains: core resets and isolation, the shared bus domain
//! and what an interrupted transition leaves behind.
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use hw::time::{ms, us};
use probe::{Faulty, Removal, audit};
use qcom_gdsc::{
    Config, Controller, Error, Fault, Invalid, State, Wait,
    regs::{COMPANION, GDSC},
};
use qcom_gdsc_model::gpu::{Domain, Fault as Inject, Model, ModelConfig, Violation};
use sim::{DMA_BASE, Sim, SimMmio};

type World = Sim<Model>;
type Switch = Controller<SimMmio<Model>>;
const GX: usize = 0x100c;
const CX: usize = 0x106c;

fn world(cfg: ModelConfig) -> (World, Switch, Switch) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let cx = Controller::new(s.mmio(), Config::HOLI_GPU_CX).unwrap();
    let gx = Controller::new(s.mmio(), Config::HOLI_GPU_GX).unwrap();
    (s, cx, gx)
}
fn started(cfg: ModelConfig) -> (World, Switch, Switch) {
    let (s, mut cx, mut gx) = world(cfg);
    s.run(gx.start(&s)).unwrap();
    s.run(cx.start(&s)).unwrap();
    (s, cx, gx)
}
fn off() -> (World, Switch, Switch) {
    started(ModelConfig::default())
}
fn clean(s: &World) {
    s.with_device(|m, _| assert_eq!(m.violations, []));
}
fn usable(s: &World, d: Domain) -> bool {
    let now = s.now();
    s.with_device(|m, _| m.usable(d, now))
}
/// Writes with the read-only power bit, which is written back, removed.
fn written(m: &Model) -> Vec<(usize, u32)> {
    m.writes.iter().map(|w| (w.0, w.1 & 0x7fff_ffff)).collect()
}
fn isolated(s: &World) {
    s.with_device(|m, _| {
        assert!(!m.powered(Domain::Gx));
        assert_eq!(m.word(GX) & 1, 1);
        // The ACD reset stays held and the memory stays clamped.
        assert_eq!(
            [0x1008, 0x1160, 0x8004, 0x1508].map(|o| m.word(o)),
            [0, 0, 1, 1]
        );
    });
}
async fn cut<F: Future>(k: usize, f: F) -> Option<F::Output> {
    let mut f = pin!(f);
    let mut left = k;
    poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left == 0 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    })
    .await
}

#[test]
fn the_core_sequence_is_the_vendors() {
    let (s, mut cx, mut gx) = off();
    s.run(cx.acquire(&s)).unwrap();
    s.with_device(|m, _| m.writes.clear());
    let begin = s.now();
    s.run(gx.acquire(&s)).unwrap();
    assert!(usable(&s, Domain::Gx));
    assert!(s.now().since(begin) >= us(100 + 1 + 1 + 2));
    s.with_device(|m, _| {
        // Firmware's unrelated bit and wait count survive.
        assert_eq!(
            written(m),
            [
                (0x1008, 1),
                (0x1160, 1),
                (0x1008, 0),
                (0x1160, 0),
                (0x8004, 0),
                (0x1508, 0x11),
                (0x1508, 0x01),
                (0x1508, 0x00),
                (GX, 0x2080),
            ]
        );
        m.writes.clear();
    });
    s.run(gx.release(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(written(m), [(0x8004, 1), (GX, 0x2081), (0x1508, 1)]);
    });
    isolated(&s);
    clean(&s);
    for _ in 0..3 {
        s.run(gx.acquire(&s)).unwrap();
        assert!(usable(&s, Domain::Gx));
        s.run(gx.release(&s)).unwrap();
        isolated(&s);
    }
    s.run(cx.release(&s)).unwrap();
    s.run(cx.collapsed(&s)).unwrap();
    clean(&s);
}

#[test]
fn firmware_leaves_the_core_running() {
    let (s, mut cx, mut gx) = world(ModelConfig {
        on: true,
        ..ModelConfig::default()
    });
    s.run(cx.start(&s)).unwrap();
    s.run(gx.start(&s)).unwrap();
    assert!(gx.inherited() && cx.inherited());
    // Adopted without a glitch: no reset, no isolation, no collapse.
    s.with_device(|m, _| {
        assert!(m.powered(Domain::Gx) && m.powered(Domain::Cx));
        assert_eq!(written(m), [(CX, 0x8080), (GX, 0x2080)]);
    });
    s.run(gx.sync(&s)).unwrap();
    isolated(&s);
    s.run(cx.sync(&s)).unwrap();
    s.run(cx.collapsed(&s)).unwrap();
    clean(&s);
}

#[test]
fn bus_domain_reports_through_its_own_status_word() {
    let (s, mut cx, _) = off();
    let begin = s.now();
    s.run(cx.acquire(&s)).unwrap();
    // The control word already reads powered after 4 us.
    assert!(s.now().since(begin) >= us(7 + 2));
    assert!(cx.status().unwrap().powered && usable(&s, Domain::Cx));
    assert_eq!(cx.status().unwrap().clock_wait, 8);
    assert_eq!(s.run(cx.collapsed(&s)), Err(Invalid::InUse.into()));
    // Another master keeps it up. Release still succeeds, and waiting for
    // the collapse says who is to blame without failing the controller.
    s.with_device(|m, _| m.other_vote = true);
    s.run(cx.release(&s)).unwrap();
    let begin = s.now();
    let r = s.run(cx.collapsed(&s));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Collapse,
            ..
        })
    ));
    let waited = s.now().since(begin);
    assert!(waited >= ms(200) && waited < ms(201));
    assert_eq!(cx.state(), State::Idle);
    s.run(cx.acquire(&s)).unwrap();
    s.with_device(|m, _| m.other_vote = false);
    s.run(cx.release(&s)).unwrap();
    s.run(cx.collapsed(&s)).unwrap();
    // At once on again: release already waited out the 100 us.
    s.run(cx.acquire(&s)).unwrap();
    assert!(usable(&s, Domain::Cx));
    s.run(cx.release(&s)).unwrap();
    s.run(cx.stop(&s)).unwrap();
    s.run(cx.collapsed(&s)).unwrap();
    clean(&s);
}

#[test]
fn a_slow_bus_domain_gets_the_second_poll() {
    let (s, mut cx, _) = started(ModelConfig {
        latency: us(700),
        ..ModelConfig::default()
    });
    s.run(cx.acquire(&s)).unwrap();
    assert!(usable(&s, Domain::Cx));
    clean(&s);
}

#[test]
fn cancellation_at_every_wait_recovers_both_ways() {
    let mut points = 0;
    for up in [true, false] {
        for bus in [true, false] {
            for k in 0.. {
                let mut finished = false;
                for retry in [false, true] {
                    let (s, mut cx, mut gx) = off();
                    if !(bus && up) {
                        s.run(cx.acquire(&s)).unwrap();
                    }
                    if !bus && !up {
                        s.run(gx.acquire(&s)).unwrap();
                    }
                    let d = if bus { &mut cx } else { &mut gx };
                    let done = if up {
                        s.run(cut(k, d.acquire(&s)))
                    } else {
                        s.run(cut(k, d.release(&s)))
                    };
                    if let Some(r) = done {
                        r.unwrap();
                        finished = true;
                        continue;
                    }
                    points += 1;
                    assert_eq!(d.state(), State::Changing);
                    assert_eq!(d.users(), u16::from(!up));
                    s.run(d.restore(&s)).unwrap();
                    assert_eq!(d.users(), u16::from(!up));
                    if retry {
                        if up {
                            s.run(d.acquire(&s)).unwrap();
                        } else {
                            s.run(d.release(&s)).unwrap();
                        }
                    }
                    let on = up == retry;
                    let which = if bus { Domain::Cx } else { Domain::Gx };
                    if on {
                        assert!(usable(&s, which), "up {up} bus {bus} k {k}");
                        let d = if bus { &mut cx } else { &mut gx };
                        s.run(d.release(&s)).unwrap();
                    }
                    if !bus {
                        s.run(cx.release(&s)).unwrap();
                    }
                    s.run(cx.collapsed(&s)).unwrap();
                    isolated(&s);
                    clean(&s);
                }
                if finished {
                    break;
                }
            }
        }
    }
    println!("{points} cancelled transitions recovered");
    assert!(points >= 40, "{points}");
}

#[test]
fn faults_are_named_and_recoverable() {
    let (s, mut cx, mut gx) = off();
    s.run(cx.acquire(&s)).unwrap();
    s.with_device(|m, _| m.inject(Some(Inject::Stuck(Domain::Gx))));
    assert!(matches!(
        s.run(gx.acquire(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::On,
            ..
        })
    ));
    s.with_device(|m, _| m.inject(None));
    s.run(gx.restore(&s)).unwrap();
    isolated(&s);
    s.run(gx.acquire(&s)).unwrap();
    s.with_device(|m, _| m.inject(Some(Inject::Stuck(Domain::Gx))));
    assert!(matches!(
        s.run(gx.release(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Off,
            ..
        })
    ));
    // Isolated all the same, as Linux leaves it.
    s.with_device(|m, _| {
        assert_eq!(m.word(0x1508), 1);
        m.inject(None);
    });
    // A full cycle, since the core sat in reset behind its clamp.
    s.run(gx.restore(&s)).unwrap();
    assert_eq!(gx.users(), 1);
    assert!(usable(&s, Domain::Gx));
    s.with_device(|m, _| m.inject(Some(Inject::Locked(Domain::Gx))));
    assert!(matches!(
        s.run(gx.release(&s)),
        Err(Error::Device(Fault::Readback(_)))
    ));
    s.with_device(|m, _| m.inject(None));
    s.run(gx.restore(&s)).unwrap();
    s.run(gx.release(&s)).unwrap();
    isolated(&s);
    clean(&s);
}

#[test]
fn one_owner_of_the_retention_bit() {
    let (s, mut cx, mut gx) = world(ModelConfig::default());
    assert_eq!(gx.retain(true), Err(Invalid::State.into()));
    s.run(gx.start(&s)).unwrap();
    s.run(cx.start(&s)).unwrap();
    s.run(cx.acquire(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    assert!(!gx.status().unwrap().retained);
    gx.retain(true).unwrap();
    let n = s.with_device(|m, _| m.writes.len());
    gx.retain(true).unwrap();
    s.with_device(|m, _| assert_eq!(written(m)[n - 1..], [(GX, 0x2880)]));
    // It survives a collapse, and a register that lost it.
    s.run(gx.release(&s)).unwrap();
    assert!(gx.status().unwrap().retained);
    let m = s.mmio();
    hw::Mmio::write(&m, GDSC_GX, 0x2081);
    s.run(gx.acquire(&s)).unwrap();
    assert!(gx.status().unwrap().retained);
    gx.retain(false).unwrap();
    assert!(!gx.status().unwrap().retained);
    s.run(gx.release(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    assert!(!gx.status().unwrap().retained);
    clean(&s);
}
const GDSC_GX: hw::Reg<u32> = qcom_gdsc::regs::GDSCR.at(GX, 1);

#[test]
fn unimplemented_optional_bits_are_not_failures() {
    let (s, mut cx, mut gx) = world(ModelConfig::default());
    s.with_device(|m, _| {
        // Wait count, retained flip-flops and override in both control
        // words, and every companion bit but the clamp's.
        for o in [GX, CX] {
            m.absent.insert(o, 0xf804);
        }
    });
    s.run(gx.start(&s)).unwrap();
    s.run(cx.start(&s)).unwrap();
    s.run(cx.acquire(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    gx.retain(true).unwrap();
    assert!(!gx.status().unwrap().retained);
    s.run(gx.release(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    assert!(usable(&s, Domain::Gx));
    assert_eq!(cx.status().unwrap().clock_wait, 0);
    s.run(gx.release(&s)).unwrap();
    s.run(cx.release(&s)).unwrap();
    s.run(cx.collapsed(&s)).unwrap();
    clean(&s);
    // Reset words that read back zero, like a write-only pulse.
    let (s, mut cx, mut gx) = world(ModelConfig::default());
    s.with_device(|m, _| {
        for o in [0x1008, 0x1160, 0x8004] {
            m.absent.insert(o, u32::MAX);
        }
        m.absent.insert(0x1508, 0x10);
    });
    s.run(gx.start(&s)).unwrap();
    s.run(cx.start(&s)).unwrap();
    s.run(cx.acquire(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    assert!(usable(&s, Domain::Gx));
}

#[test]
fn the_model_objects_to_wrong_orders() {
    // An ordinary controller on the core's control word: no resets, no
    // isolation.
    let plain = Config {
        layout: qcom_gdsc::Layout {
            graphics: None,
            ..Config::HOLI_GPU_GX.layout
        },
        ..Config::HOLI_GPU_GX
    };
    let (s, ..) = off();
    let mut gx = Controller::new(s.mmio(), plain).unwrap();
    s.run(gx.start(&s)).unwrap();
    s.with_device(|m, _| m.violations.clear());
    s.run(gx.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.violations,
            [
                Violation::NoCx,
                Violation::NoReset(0x1008),
                Violation::NoReset(0x1160),
                Violation::NoReset(0x8004),
                Violation::Held(0x8004),
                Violation::NoMemoryReset,
                Violation::Held(0x1508),
            ]
        );
        m.violations.clear();
    });
    assert!(!usable(&s, Domain::Gx));
    // Bus domain first.
    let (s, mut bus, mut gx) = off();
    s.run(bus.acquire(&s)).unwrap();
    s.run(gx.acquire(&s)).unwrap();
    s.run(bus.release(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations, [Violation::GxLeftBehind]));
    // Parent supply gone, clock still running.
    let (s, mut bus, mut gx) = off();
    s.run(bus.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        m.parent = Some(0);
        m.core_clock = true;
    });
    s.run(gx.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.violations,
            [Violation::ClockRunning, Violation::Parent(0)]
        );
    });
    // Too short a pulse, and no pause before the bus returns.
    let mut hasty = Config::HOLI_GPU_GX;
    hasty.timeouts.block_reset = us(99);
    let mut rushed = Config::HOLI_GPU_CX;
    rushed.timeouts.vote_release = us(90);
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut gx = Controller::new(s.mmio(), hasty).unwrap();
    let mut bus = Controller::new(s.mmio(), rushed).unwrap();
    s.run(gx.start(&s)).unwrap();
    s.run(bus.start(&s)).unwrap();
    s.run(bus.acquire(&s)).unwrap();
    s.run(bus.release(&s)).unwrap();
    s.run(bus.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.violations, [Violation::Rushed]);
        m.violations.clear();
    });
    s.run(gx.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        // The third was held since start.
        assert_eq!(
            m.violations,
            [Violation::NoReset(0x1008), Violation::NoReset(0x1160)]
        );
    });
}

fn run(plan: &Removal) -> (World, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(1000), async {
            let mut cx = Controller::new(&m, Config::HOLI_GPU_CX)?;
            let mut gx = Controller::new(&m, Config::HOLI_GPU_GX)?;
            gx.start(&s).await?;
            cx.start(&s).await?;
            cx.acquire(&s).await?;
            gx.acquire(&s).await?;
            gx.retain(true)?;
            gx.release(&s).await?;
            gx.stop(&s).await?;
            cx.release(&s).await?;
            cx.collapsed(&s).await?;
            cx.stop(&s).await
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    clean(&s);
    let trace = s.records();
    for map in [GDSC, COMPANION] {
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    println!("graphics {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
    let h = hw::NopHal::new();
    let mut d = Controller::new(hw::testing::ZeroMmio, Config::HOLI_GPU_GX).unwrap();
    hw::testing::assert_send(&d.acquire(&h));
    hw::testing::assert_send(&d.collapsed(&h));
    println!("graphics acquire {}", size_of_val(&d.acquire(&h)));
    println!("collapsed {}", size_of_val(&d.collapsed(&h)));
}
