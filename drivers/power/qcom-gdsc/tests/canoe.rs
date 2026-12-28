//! The canoe domains: separate vote words, transition flags, domains that
//! stay on, the one firmware runs, and what a dropped transition leaves.
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use hw::time::us;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_gdsc::{
    Config, Control, Controller, Error, Fault, Invalid, State, Wait,
    canoe::{CAMCC, DISPCC, Domain, EVACC, GCC, GPUCC, GXCLKCTL, VIDEOCC},
    regs::{COMPANION, CONFIG, GDSC, ramp},
};
use qcom_gdsc_model::canoe::{Bank, Fault as Inject, ModelConfig, Violation};
use sim::{DMA_BASE, Sim, SimMmio};

const LISTS: [&[Domain]; 7] = [&GCC, &DISPCC, &GPUCC, &GXCLKCTL, &VIDEOCC, &CAMCC, &EVACC];
type World = Sim<Bank>;
fn world(list: &[Domain], cfg: ModelConfig) -> World {
    let s = Sim::new(Bank::new(list, cfg), DMA_BASE);
    s.with_device(|m, _| assert_eq!(m.config(), cfg));
    s
}
fn attach(s: &World, d: &Domain) -> Controller<SimMmio<Bank>> {
    Controller::new(s.mmio(), d.config).unwrap()
}
fn clean(s: &World) {
    s.with_device(|m, _| assert_eq!(m.violations, []));
}
fn up(s: &World, i: usize) -> bool {
    s.with_device(|m, _| m.powered(i))
}
fn word(s: &World, o: usize) -> u32 {
    s.with_device(|m, _| m.word(o))
}
fn writes(s: &World) -> usize {
    s.with_device(|m, _| m.writes.len())
}
/// Drop a future at its wait number `k`.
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
fn rows() {
    assert_eq!(LISTS.map(<[Domain]>::len), [6, 2, 1, 1, 5, 6, 2]);
    for list in LISTS {
        for (i, d) in list.iter().enumerate() {
            let c = d.config;
            assert!(c.retain && c.ramp == Some([2, 2]), "{}", d.name);
            assert_eq!(
                c.voted,
                c.layout.vote.is_some() || c.layout.status.is_some()
            );
            if let Some(p) = d.parent {
                assert!(usize::from(p) != i && list[usize::from(p)].parent.is_none());
            }
            for other in &list[i + 1..] {
                assert_ne!(c.layout.gdscr, other.config.layout.gdscr);
                assert_ne!(d.name, other.name);
            }
        }
    }
}
/// Each domain powers up under its parent and goes down before it.
#[test]
fn every_domain_cycles() {
    for list in LISTS {
        let s = world(list, ModelConfig::default());
        let mut all: Vec<_> = list.iter().map(|d| attach(&s, d)).collect();
        for d in &mut all {
            s.run(d.start(&s)).unwrap();
            assert_eq!(d.state(), State::Idle);
        }
        for (i, row) in list.iter().enumerate() {
            let firmware = row.config.control == Control::Firmware;
            for _ in 0..2 {
                if let Some(p) = row.parent {
                    s.run(all[usize::from(p)].acquire(&s)).unwrap();
                }
                s.run(all[i].acquire(&s)).unwrap();
                assert_eq!(up(&s, i), !firmware, "{}", row.name);
                let status = all[i].status().unwrap();
                assert_eq!(status.powered, !firmware);
                assert_eq!(Some(status.clock_wait), row.config.clock_wait);
                assert_eq!(status.retained, !firmware);
                if row.config.trigger {
                    s.with_device(|m, _| m.idle(i, true));
                    s.run(all[i].hardware(&s, true)).unwrap();
                    s.run(hw::wait::delay(&s, us(10)));
                    assert!(!up(&s, i));
                    s.run(all[i].hardware(&s, false)).unwrap();
                    assert!(up(&s, i));
                } else {
                    let e = s.run(all[i].hardware(&s, true));
                    assert_eq!(e, Err(Invalid::Trigger.into()));
                }
                s.run(all[i].release(&s)).unwrap();
                s.run(hw::wait::delay(&s, us(10)));
                let sticky = row.config.control == Control::Sticky;
                assert_eq!(up(&s, i), sticky, "{}", row.name);
                if let Some(p) = row.parent {
                    s.run(all[usize::from(p)].release(&s)).unwrap();
                }
            }
            s.run(all[i].stop(&s)).unwrap();
        }
        clean(&s);
    }
}
#[test]
fn firmware_domains_are_kept_until_sync() {
    let on = ModelConfig {
        on: true,
        ..ModelConfig::default()
    };
    for list in LISTS {
        let s = world(list, on);
        for (i, row) in list.iter().enumerate() {
            let mut d = attach(&s, row);
            s.run(d.start(&s)).unwrap();
            assert!(d.inherited() && up(&s, i), "{}", row.name);
            // Retention is on before the first collapse can come.
            assert!(d.status().unwrap().retained);
        }
        clean(&s);
    }
    // Parent and child, released in order.
    let s = world(&EVACC, on);
    let [mut child, mut parent] = [&EVACC[0], &EVACC[1]].map(|r| attach(&s, r));
    for d in [&mut child, &mut parent] {
        s.run(d.start(&s)).unwrap();
    }
    for d in [&mut child, &mut parent] {
        s.run(d.sync(&s)).unwrap();
    }
    assert!(!up(&s, 0) && !up(&s, 1));
    clean(&s);
}
/// A domain some other master holds is taken over with a vote of our own.
#[test]
fn shared_domains() {
    for (list, i) in [(&GCC[..], 0), (&GCC[..], 1), (&GPUCC[..], 0)] {
        let s = world(list, ModelConfig::default());
        s.with_device(|m, _| m.hold(i, true));
        let mut d = attach(&s, &list[i]);
        assert!(!d.status().unwrap().requested);
        s.run(d.start(&s)).unwrap();
        assert!(d.inherited() && d.status().unwrap().requested);
        let before = s.now();
        s.run(d.sync(&s)).unwrap();
        assert!(s.now().since(before) >= us(500));
        let status = d.status().unwrap();
        assert!(status.powered && !status.requested);
        // The other vote in the same word is not touched.
        if list.len() > 1 {
            assert_eq!(word(&s, 0x5_214c), 0b101);
        }
        clean(&s);
    }
}
/// Dropping a release does not shorten the quiet time of a shared vote.
#[test]
fn a_withdrawn_vote_rests() {
    for elapsed in [2, 40, 499] {
        let s = world(&GCC, ModelConfig::default());
        let mut d = attach(&s, &GCC[0]);
        s.run(d.start(&s)).unwrap();
        s.run(d.acquire(&s)).unwrap();
        assert_eq!(s.run_within(us(elapsed), d.release(&s)), None);
        s.run(d.restore(&s)).unwrap();
        assert!(up(&s, 0) && d.users() == 1);
        s.run(d.release(&s)).unwrap();
        s.run(d.acquire(&s)).unwrap();
        clean(&s);
    }
    // The model would have noticed.
    let s = world(&GCC, ModelConfig::default());
    let mut cfg = GCC[0].config;
    cfg.timeouts.vote_release = us(100);
    let mut d = Controller::new(s.mmio(), cfg).unwrap();
    s.run(d.start(&s)).unwrap();
    s.run(d.acquire(&s)).unwrap();
    s.run(d.release(&s)).unwrap();
    s.run(d.acquire(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations, [Violation::Hasty(0)]));
}
#[test]
fn the_display_stays_on() {
    let s = world(&DISPCC, ModelConfig::default());
    let mut d = attach(&s, &DISPCC[0]);
    s.run(d.start(&s)).unwrap();
    assert!(!up(&s, 0));
    s.run(d.acquire(&s)).unwrap();
    s.run(d.hardware(&s, true)).unwrap();
    let n = writes(&s);
    s.run(d.release(&s)).unwrap();
    s.run(d.stop(&s)).unwrap();
    // Not a write: the trigger stays armed too.
    assert_eq!(writes(&s), n);
    assert!(up(&s, 0) && d.status().unwrap().hardware);
    s.run(d.start(&s)).unwrap();
    assert!(d.inherited() && up(&s, 0));
    clean(&s);
}
#[test]
fn the_graphics_core_is_only_ever_switched_off() {
    let s = world(&GXCLKCTL, ModelConfig::default());
    let mut d = attach(&s, &GXCLKCTL[0]);
    s.run(d.start(&s)).unwrap();
    let n = writes(&s);
    s.run(d.acquire(&s)).unwrap();
    assert_eq!(writes(&s), n);
    // The management unit powers it, crashes and leaves it on.
    s.with_device(|m, _| {
        m.firmware(0);
    });
    assert!(d.status().unwrap().powered);
    s.run(d.release(&s)).unwrap();
    assert!(!up(&s, 0));
    clean(&s);
}
#[test]
fn stuck_switches_are_named_and_recoverable() {
    for list in LISTS {
        for (i, row) in list.iter().enumerate() {
            if row.parent.is_some() || row.config.control != Control::Software {
                continue;
            }
            let s = world(list, ModelConfig::default());
            let mut d = attach(&s, row);
            s.run(d.start(&s)).unwrap();
            s.with_device(|m, _| m.inject(Some(Inject::Stuck)));
            let e = s.run(d.acquire(&s));
            assert!(
                matches!(
                    e,
                    Err(Error::Timeout {
                        waiting_for: Wait::On,
                        ..
                    })
                ),
                "{e:?}"
            );
            assert_eq!((d.state(), d.users()), (State::Failed, 0));
            s.with_device(|m, _| m.inject(None));
            s.run(d.restore(&s)).unwrap();
            s.run(d.acquire(&s)).unwrap();
            assert!(up(&s, i));
            s.with_device(|m, _| m.inject(Some(Inject::Locked)));
            let e = s.run(d.release(&s));
            assert!(matches!(e, Err(Error::Device(Fault::Readback(_)))), "{e:?}");
            s.with_device(|m, _| m.inject(None));
            s.run(d.restore(&s)).unwrap();
            assert!(up(&s, i));
            s.run(d.release(&s)).unwrap();
            // A shared domain says when it is really down.
            s.run(d.collapsed(&s)).unwrap();
            clean(&s);
        }
    }
    for ramp in [[16, 0], [0, 16]] {
        let cfg = Config {
            ramp: Some(ramp),
            ..Config::DIRECT
        };
        let s = world(&EVACC, ModelConfig::default());
        assert!(Controller::new(s.mmio(), cfg).is_err());
    }
}
#[test]
fn cancellation_at_every_wait() {
    let mut cuts = 0;
    for list in LISTS {
        for (i, row) in list.iter().enumerate() {
            if row.parent.is_some() || row.config.control == Control::Firmware {
                continue;
            }
            for down in [false, true] {
                for k in 0.. {
                    let s = world(list, ModelConfig::default());
                    let mut d = attach(&s, row);
                    s.run(d.start(&s)).unwrap();
                    if down {
                        s.run(d.acquire(&s)).unwrap();
                        if s.run(cut(k, d.release(&s))).is_some() {
                            break;
                        }
                    } else if s.run(cut(k, d.acquire(&s))).is_some() {
                        break;
                    }
                    cuts += 1;
                    assert_eq!(d.state(), State::Changing);
                    let _ = s.run(cut(k, d.restore(&s)));
                    s.run(d.restore(&s)).unwrap();
                    assert_eq!(d.users(), u16::from(down));
                    if !down {
                        s.run(d.acquire(&s)).unwrap();
                    }
                    assert!(up(&s, i));
                    if !down {
                        // Nobody had been handed the domain yet, so its
                        // flip-flops held nothing.
                        s.with_device(|m, _| m.violations.retain(|v| *v != Violation::Dropped(i)));
                    }
                    clean(&s);
                }
            }
        }
    }
    println!("{cuts} cuts");
    assert!(cuts > 50);
}
fn run(row: &'static Domain, plan: &Removal) -> (World, Result<(), Error>) {
    let list = core::slice::from_ref(row);
    // Alone in its window: a parent would be somebody else's.
    let alone = [Domain {
        parent: None,
        ..list[0]
    }];
    let s = world(&alone, ModelConfig::default());
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(100), async {
            let mut d = Controller::new(&m, row.config)?;
            d.start(&s).await?;
            d.acquire(&s).await?;
            if row.config.trigger {
                d.hardware(&s, true).await?;
            }
            d.release(&s).await?;
            d.stop(&s).await
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let mut total = 0;
    for row in LISTS.into_iter().flatten() {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(row, &plan);
        r.unwrap();
        let trace = s.records();
        for map in [GDSC, CONFIG, COMPANION] {
            assert_eq!(audit::fences(&trace, map).count(), 0);
            assert_eq!(audit::sync(&trace, map).count(), 0);
        }
        total += plan.accesses();
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(row, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "{} k={k}", row.name),
                Err(e) => assert_eq!(e, Error::Gone, "{} k={k}", row.name),
            }
        }
    }
    println!("{total} accesses");
}
proptest! {
    #[test]
    fn ramp_fields(raw in any::<u32>(), rest in any::<u8>(), few in any::<u8>()) {
        let v = ramp(raw, [rest, few]);
        prop_assert_eq!(v.is_some(), rest < 16 && few < 16);
        if let Some(v) = v {
            prop_assert_eq!((v ^ raw) & !0x00ff_0000, 0);
            prop_assert_eq!(v >> 16 & 0xff, u32::from(rest) << 4 | u32::from(few));
        }
    }
}
