//! The graphics clock block: re-locking PLL0 under a parked generator,
//! three rails, and recovery from every point at which a change can stop.
use clock::Demand;
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
    time::Duration,
};
use hw::{Mmio, time::us};
use qcom_cc::{
    Block, Config, Controller, Error, Inputs, Invalid, Power, Rail, Retention, State, Timeouts,
    Wait,
    gpucc::{
        GPU_CC_AHB_CLK as AHB, GPU_CC_CX_GMU_CLK as CX_GMU, GPU_CC_CXO_CLK as CXO,
        GPU_CC_GMU_CLK_SRC as GMU, GPU_CC_GX_CXO_CLK as GX_CXO, GPU_CC_GX_GFX3D_CLK as CORE,
        GPU_CC_GX_GMU_CLK as GX_GMU, GPU_CC_PLL0 as PLL0, GPU_CC_PLL1 as PLL1,
        reset::GPU_CC_FREQUENCY_LIMITER_IRQ_CLEAR as LIMITER,
    },
    regs::{BRANCH, CFG_RCGR, CMD_RCGR, FABIA, PLL_FRAC, PLL_L_VAL, PLL_MODE, PLL_UPDATE, UPDATE},
};
use qcom_cc_model::{
    Model, Stall, Supplies, Wired,
    gpu::{GFX3D, Hazard},
};
use sim::{DMA_BASE, Sim, SimMmio, trace};

const INPUTS: Inputs = Inputs {
    sleep: 32_764,
    test: 0,
    gcc_disp: 0,
    dsi: 0,
    byte: 0,
    gpu_gpll0: 600_000_000,
    gpu_gpll0_div: 300_000_000,
    ..Inputs::NONE
};
const MHZ: [u64; 7] = [253, 355, 430, 565, 650, 800, 875];
const CORNER: [u16; 7] = [64, 128, 192, 256, 320, 384, 416];
/// Corner of the doubled PLL frequency on the memory rail.
const VCO: [u16; 7] = [48, 128, 128, 192, 192, 192, 256];
const OFF: Demand = Demand::Off;
const fn at(i: usize) -> Demand {
    Demand::Rate(MHZ[i] * 1_000_000)
}

type World = Sim<Model>;
type Cc = Controller<SimMmio<Model>>;
fn world(latency: Duration) -> World {
    let s = Sim::new(Model::new(Block::Gpucc), DMA_BASE);
    s.with_device(|m, _| m.latency(latency));
    s
}
fn rails(s: &World, ramp: Duration) -> Wired<impl FnMut(Rail, u16) + '_> {
    for r in [Rail::Cx, Rail::Mx, Rail::Gx] {
        s.with_device(|m, _| m.supply(r, 0));
    }
    Wired {
        votes: Supplies {
            delay: ramp,
            ..Supplies::default()
        },
        apply: move |r, l| s.with_device(|m, _| m.supply(r, l)),
    }
}
fn running(s: &World, p: &mut impl Power) -> Cc {
    let mut cc = Controller::new(s.mmio(), Config::new(Block::Gpucc, INPUTS));
    s.run(cc.start(p, s)).unwrap();
    s.run(cc.sync(p, s)).unwrap();
    cc
}
fn clean(s: &World) {
    s.with_device(|m, _| assert_eq!(m.hazards(), []));
}
fn core(s: &World) -> u64 {
    s.with_device(|m, _| m.core_hz())
}
fn near(hz: u64, mhz: u64) -> bool {
    hz.abs_diff(mhz * 1_000_000) <= 1_000
}
/// Drop `f` the `k`th time it waits. `None` means it was dropped.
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
/// Everything quiet: only the critical gates, no PLL, no supply vote.
fn quiet(s: &World, p: &Supplies) {
    assert_eq!((p.levels, p.gx), ([0, 0], 0));
    s.with_device(|m, _| {
        for d in Block::Gpucc.clocks() {
            match d.kind {
                qcom_cc::tree::Kind::Branch(g) => {
                    assert_eq!(m.word(g.offset) & 1 != 0, g.critical, "{}", d.name);
                }
                qcom_cc::tree::Kind::Pll(p) => {
                    // Neither output nor a leftover load request.
                    assert_eq!(m.word(p.base) & (1 | PLL_UPDATE), 0);
                    assert_eq!(m.word(p.base + 0x2c), 0);
                }
                qcom_cc::tree::Kind::Root(r) => {
                    assert_eq!(m.word(r.cmd) & 3, 0, "{}", d.name);
                    assert_eq!(m.word(r.cmd + 4) >> 8 & 7, 0, "{}", d.name);
                }
                _ => (),
            }
        }
    });
}

#[test]
fn every_rate_change_is_glitch_free_and_supplied() {
    let mut changes = 0;
    for latency in [us(0), us(3)] {
        let s = world(latency);
        let mut p = rails(&s, us(20));
        let mut cc = running(&s, &mut p);
        for from in 0..7 {
            for to in 0..7 {
                for i in [from, to] {
                    s.run(cc.set(&mut p, &s, CORE, at(i))).unwrap();
                    assert!(near(core(&s), MHZ[i]), "{} MHz: {}", MHZ[i], core(&s));
                    // The PLL runs at twice the core clock.
                    assert_eq!(cc.rate(PLL0).unwrap() / 1_000_000, 2 * MHZ[i] as u32);
                    assert_eq!(p.votes.levels, [0, CORNER[i].max(VCO[i])]);
                    assert_eq!(p.votes.gx, CORNER[i]);
                }
                changes += 1;
            }
        }
        clean(&s);
        // Nothing but the crystal and table rates ever reached the core.
        s.with_device(|m, _| {
            assert!(
                m.delivered()
                    .iter()
                    .all(|&hz| hz == 19_200_000 || MHZ.iter().any(|&f| near(hz, f))),
                "{:?}",
                m.delivered()
            );
        });
        s.run(cc.stop(&mut p, &s)).unwrap();
        quiet(&s, &p.votes);
        clean(&s);
    }
    assert_eq!(changes, 98);
}

#[test]
fn rails_rise_before_and_fall_after() {
    let s = world(us(2));
    let mut p = rails(&s, us(20));
    let mut cc = running(&s, &mut p);
    for (demand, votes) in [
        (at(0), vec![(Rail::Mx, 64), (Rail::Gx, 64)]),
        (at(6), vec![(Rail::Mx, 416), (Rail::Gx, 416)]),
        (at(1), vec![(Rail::Gx, 128), (Rail::Mx, 128)]),
        (OFF, vec![(Rail::Gx, 0), (Rail::Mx, 0)]),
    ] {
        p.votes.attempts.clear();
        s.run(cc.set(&mut p, &s, CORE, demand)).unwrap();
        assert_eq!(p.votes.attempts, votes, "{demand:?}");
    }
    // A refused rise leaves the clock where it was.
    s.run(cc.set(&mut p, &s, CORE, at(2))).unwrap();
    let writes = s.with_device(|m, _| m.writes.len());
    p.votes.fail = Some((p.votes.attempts.len() + 1, hw::Kind::Device));
    assert!(s.run(cc.set(&mut p, &s, CORE, at(5))).is_err());
    assert_eq!(s.with_device(|m, _| m.writes.len()), writes);
    assert!(near(core(&s), 430));
    s.run(cc.restore(&mut p, &s)).unwrap();
    assert!(near(core(&s), 430));
    assert_eq!((p.votes.levels[1], p.votes.gx), (192, 192));
    clean(&s);
}

#[test]
fn cancellation_at_every_wait_recovers_both_ways() {
    let mut points = 0;
    for (from, to) in [
        (OFF, at(0)),
        (OFF, at(6)),
        (at(0), at(6)),
        (at(6), at(0)),
        (at(3), at(4)),
        (at(6), OFF),
    ] {
        for k in 0.. {
            let mut finished = 0;
            // Then shut down, or retry the change. Slow status with fast
            // rails leaves the most in flight when recovery starts.
            for (retry, latency, ramp) in
                [(false, 2, 20), (true, 2, 20), (false, 9, 0), (true, 9, 0)]
            {
                let s = world(us(latency));
                let mut p = rails(&s, us(ramp));
                let mut cc = running(&s, &mut p);
                s.run(cc.set(&mut p, &s, CORE, from)).unwrap();
                let r = s.run(cut(k, cc.set(&mut p, &s, CORE, to)));
                if let Some(r) = r {
                    r.unwrap();
                    finished += 1;
                    continue;
                }
                points += 1;
                assert_eq!(cc.state(), State::Changing);

                s.run(cc.restore(&mut p, &s)).unwrap();
                clean(&s);
                assert_eq!(cc.requested(CORE), Ok(from));
                match from {
                    Demand::Rate(hz) => assert!(near(core(&s), hz / 1_000_000)),
                    _ => quiet(&s, &p.votes),
                }
                if retry {
                    s.run(cc.set(&mut p, &s, CORE, to)).unwrap();
                    match to {
                        Demand::Rate(hz) => assert!(near(core(&s), hz / 1_000_000)),
                        _ => quiet(&s, &p.votes),
                    }
                } else {
                    s.run(cc.stop(&mut p, &s)).unwrap();
                    quiet(&s, &p.votes);
                }
                clean(&s);
            }
            if finished == 4 {
                break;
            }
        }
    }
    println!("{points} cancelled changes recovered");
    assert!(points > 100, "{points}");
}

#[test]
fn cancelled_recovery_can_be_repeated() {
    let mut points = 0;
    for (from, to) in [(at(0), at(6)), (at(6), at(0)), (at(4), OFF)] {
        for k in (0..).step_by(3) {
            let mut pairs = 0;
            for j in 0.. {
                let s = world(us(2));
                let mut p = rails(&s, us(20));
                let mut cc = running(&s, &mut p);
                s.run(cc.set(&mut p, &s, CORE, from)).unwrap();
                if s.run(cut(k, cc.set(&mut p, &s, CORE, to))).is_some() {
                    break;
                }
                pairs += 1;
                let done = s.run(cut(j, cc.restore(&mut p, &s)));
                if done.is_none() {
                    s.run(cc.restore(&mut p, &s)).unwrap();
                }
                assert_eq!(cc.requested(CORE), Ok(from));
                s.run(cc.set(&mut p, &s, CORE, to)).unwrap();
                clean(&s);
                s.run(cc.stop(&mut p, &s)).unwrap();
                quiet(&s, &p.votes);
                clean(&s);
                if done.is_some() {
                    break;
                }
            }
            points += pairs;
            if pairs == 0 {
                break;
            }
        }
    }
    println!("{points} cancelled changes with a cancelled recovery");
    assert!(points > 100, "{points}");
}

#[test]
fn a_running_generator_left_on_the_pll_is_parked_before_a_relock() {
    // The previous owner selected PLL0 and left it running with every gate
    // closed. No node below the PLL is enabled, so only the live mux tells.
    for sync in [false, true] {
        let s = world(us(2));
        let mut p = rails(&s, us(20));
        let mut cc = running(&s, &mut p);
        s.run(cc.set(&mut p, &s, CORE, at(6))).unwrap();
        // Interrupt a shutdown after the gate closed, then lose the owner.
        assert!(s.run(cut(0, cc.set(&mut p, &s, CORE, OFF))).is_none());
        s.advance(us(10));
        s.with_device(|m, _| assert_eq!(m.word(0x1054) & 1, 0));
        // Its GX vote goes with it. The core no longer reaches GX.
        p.votes.gx = 0;
        (p.apply)(Rail::Gx, 0);
        let mut next = Controller::new(s.mmio(), Config::new(Block::Gpucc, INPUTS));
        s.run(next.start(&mut p, &s)).unwrap();
        assert_eq!(next.enabled(PLL0), Ok(true));
        if sync {
            s.run(next.sync(&mut p, &s)).unwrap();
            clean(&s);
            quiet(&s, &p.votes);
        }
        s.run(next.set(&mut p, &s, CORE, at(1))).unwrap();
        clean(&s);
        assert!(near(core(&s), 355));
    }
}

#[test]
fn a_stuck_signal_is_named_and_recoverable() {
    for (stall, wait) in [
        (Stall::Update, Wait::Update),
        (Stall::Latch, Wait::Latch),
        (Stall::Release, Wait::Release),
    ] {
        let s = world(us(2));
        let mut p = rails(&s, us(20));
        let mut cc = running(&s, &mut p);
        s.run(cc.set(&mut p, &s, CORE, at(0))).unwrap();
        s.with_device(|m, _| m.stall = Some(stall));
        let r = s.run(cc.set(&mut p, &s, CORE, at(6)));
        assert!(
            matches!(r, Err(Error::Timeout { waiting_for, .. }) if waiting_for == wait),
            "{stall:?} {r:?}"
        );
        assert_eq!(cc.state(), State::Failed);
        s.with_device(|m, _| m.stall = None);
        s.run(cc.restore(&mut p, &s)).unwrap();
        assert!(near(core(&s), 253), "{stall:?}");
        clean(&s);
    }
    // The rest matter only while turning on.
    for (stall, wait, id) in [
        (Stall::Root, Wait::Root, CORE),
        (Stall::Lock, Wait::PllLock, CORE),
        (Stall::Branch, Wait::BranchOn, CXO),
    ] {
        let s = world(us(2));
        let mut p = rails(&s, us(20));
        let mut cc = running(&s, &mut p);
        s.with_device(|m, _| m.stall = Some(stall));
        let demand = if id == CORE { at(6) } else { Demand::Gate };
        let r = s.run(cc.set(&mut p, &s, id, demand));
        assert!(
            matches!(r, Err(Error::Timeout { waiting_for, .. }) if waiting_for == wait),
            "{stall:?} {r:?}"
        );
        s.with_device(|m, _| m.stall = None);
        s.run(cc.restore(&mut p, &s)).unwrap();
        quiet(&s, &p.votes);
        clean(&s);
    }
}

#[test]
fn probe_state_gmu_and_critical_gates() {
    let s = world(us(2));
    let mut p = rails(&s, us(20));
    s.with_device(|m, _| m.poke(0x1538, 0xffff));
    let mut cc = Controller::new(s.mmio(), Config::new(Block::Gpucc, Inputs::default()));
    s.run(cc.start(&mut p, &s)).unwrap();
    s.with_device(|m, _| {
        // configure PLL0, PLL1, then clear 0x1538.
        let order: Vec<_> = m.writes.iter().map(|w| w.0).collect();
        let last_pll = order.iter().rposition(|&o| o < 0x200).unwrap();
        let word = order.iter().position(|&o| o == 0x1538).unwrap();
        assert!(last_pll < word);
        assert_eq!(m.word(0x1538), 0);
        for (base, alpha, cal) in [(0, 0x5aaa, 0x3f), (0x100, 0xc555, 0x3d)] {
            for (o, v) in [
                (0x04, 0x1a),
                (0x38, alpha),
                (0x08, cal),
                (0x14, 0x2048_5699),
                (0x18, 0x2067),
                (0x1c, 0x4000_0000),
                (0x20, 0x2),
                (0x0c, 0x1),
                (0x10, 0x4805),
                // Update bypass and out of reset.
                (0x00, 0x0080_0004),
            ] {
                assert_eq!(m.word(base + o), v, "{:#x}", base + o);
            }
        }
        assert_eq!(m.word(0x1078) & 1, 1);
        assert_eq!(m.word(0x1060) & 1, 1);
    });
    assert_eq!(cc.rate(PLL0), Ok(505_999_804));
    assert_eq!(cc.rate(PLL1), Ok(513_999_902));
    assert_eq!(cc.enabled(AHB), Ok(true));
    assert_eq!(cc.enabled(GX_CXO), Ok(true));
    // The GMU's only rate needs the divided GCC source.
    let hz = Demand::Rate(200_000_000);
    assert_eq!(
        s.run(cc.set(&mut p, &s, CX_GMU, hz)),
        Err(Error::Invalid(Invalid::Input))
    );
    cc.set_inputs(INPUTS).unwrap();
    for id in [CX_GMU, GX_GMU] {
        s.run(cc.set(&mut p, &s, id, hz)).unwrap();
        assert_eq!(cc.rate(GMU), Ok(200_000_000));
        assert_eq!(p.votes.levels, [64, 0]);
    }
    assert_eq!(
        s.with_device(|m, _| m.output_hz(qcom_cc_model::gpu::GMU)),
        200_000_000
    );
    // The reference cannot be pulled while it is in use.
    assert!(cc.set_inputs(Inputs::default()).is_err());
    s.run(cc.stop(&mut p, &s)).unwrap();
    quiet(&s, &p.votes);
    clean(&s);
}

#[test]
fn retention_settles_and_survives_cancellation() {
    let s = world(us(2));
    let mut p = rails(&s, us(20));
    let mut cc = running(&s, &mut p);
    s.run(cc.set(&mut p, &s, CORE, at(0))).unwrap();
    assert_eq!(cc.retention(CORE), Ok(Retention::OFF));
    s.clear_trace();
    let start = s.now();
    s.run(cc.set_retention(&s, CORE, Retention::ON)).unwrap();
    assert!(s.now().since(start) >= us(2));
    let word = |bits| (sim::Width::W32, bits);
    assert_eq!(
        trace::writes(&s.trace(), 0x1054),
        [word(0x8000_2001), word(0x8000_6001)]
    );
    assert_eq!(cc.retention(CORE), Ok(Retention::ON));
    assert!(near(core(&s), 253));
    // Rate changes keep it.
    s.run(cc.set(&mut p, &s, CORE, at(6))).unwrap();
    assert_eq!(cc.retention(CORE), Ok(Retention::ON));
    for k in 0..2 {
        assert!(
            s.run(cut(k, cc.set_retention(&s, CORE, Retention::OFF)))
                .is_none()
        );
        assert_eq!(cc.state(), State::Running);
        // The following change waits out the interrupted settle time.
        let (written, n) = (s.now(), s.records().len());
        s.run(cc.set(&mut p, &s, CORE, at(k))).unwrap();
        let next = s.records()[n..]
            .iter()
            .find(|r| matches!(r.record, probe::Record::Mmio(_)))
            .unwrap()
            .at;
        assert!(next.since(written) >= us(1));
        s.run(cc.set_retention(&s, CORE, Retention::OFF)).unwrap();
        assert_eq!(cc.retention(CORE), Ok(Retention::OFF));
        s.run(cc.set_retention(&s, CORE, Retention::ON)).unwrap();
    }
    assert!(s.run(cc.set_retention(&s, PLL0, Retention::ON)).is_err());
    clean(&s);
}

#[test]
fn unimplemented_optional_bits_are_not_failures() {
    let s = world(us(2));
    s.with_device(|m, _| {
        // Reads that no Linux code compares. Everything the driver needs
        // back is left alone.
        for base in [0, 0x100] {
            m.absent(base + 0x10, 0xffff_ff00);
            m.absent(base + 0x14, 0xf000_0000);
            m.absent(base + 0x18, 0xffff_f000);
            m.absent(base + 0x1c, u32::MAX);
            m.absent(base + 0x20, u32::MAX);
        }
        m.absent(0x1538, u32::MAX);
        // An interrupt clear that never reads back.
        m.absent(0x153c, u32::MAX);
        m.absent(0x1054, 1 << 13);
        m.absent(0x1064, 3 << 13);
    });
    let mut p = rails(&s, us(20));
    let mut cc = running(&s, &mut p);
    for i in [0, 6, 2] {
        s.run(cc.set(&mut p, &s, CORE, at(i))).unwrap();
        assert!(near(core(&s), MHZ[i]));
    }
    s.run(cc.set_retention(&s, CORE, Retention::ON)).unwrap();
    assert_eq!(
        cc.retention(CORE),
        Ok(Retention {
            periph: false,
            mem: true
        })
    );
    s.run(cc.set_retention(&s, GX_GMU, Retention::ON)).unwrap();
    assert_eq!(cc.retention(GX_GMU), Ok(Retention::OFF));
    cc.reset(LIMITER, true).unwrap();
    cc.reset(LIMITER, false).unwrap();
    let start = s.now();
    s.run(cc.pulse(&s, LIMITER)).unwrap();
    assert!(s.now().since(start) >= us(1));
    s.with_device(|m, _| {
        let pulses: Vec<_> = m.writes.iter().filter(|w| w.0 == 0x153c).collect();
        assert_eq!(pulses.iter().map(|w| w.1).collect::<Vec<_>>(), [1, 0, 1, 0]);
    });
    s.run(cc.stop(&mut p, &s)).unwrap();
    quiet(&s, &p.votes);
    clean(&s);
}

/// The model has to object to the orders the driver must never use, or the
/// tests above prove nothing.
#[test]
fn the_model_objects_to_wrong_orders() {
    let up = || {
        let s = world(us(0));
        let mut p = rails(&s, us(0));
        let mut cc = running(&s, &mut p);
        s.run(cc.set(&mut p, &s, CORE, at(6))).unwrap();
        clean(&s);
        drop(p);
        s
    };
    let hazards = |s: &World| s.with_device(|m, _| m.hazards().to_vec());
    let (l, frac, mode) = (PLL_L_VAL, PLL_FRAC, PLL_MODE);
    // What Linux does on a live rate change: reload PLL0 under the RCG.
    let s = up();
    let m = s.mmio();
    m.write(l, 26);
    m.write(frac, 0);
    assert_eq!(hazards(&s), []);
    m.write(mode, m.read(mode) | PLL_UPDATE);
    assert_eq!(hazards(&s), [Hazard::Relock(0)]);
    m.write(l, 27);
    assert_eq!(hazards(&s)[1..], [Hazard::Load(0)]);
    // Stop the PLL first.
    let s = up();
    let m = s.mmio();
    m.write(mode, m.read(mode) & !1);
    assert_eq!(hazards(&s), [Hazard::Stopped(0)]);
    assert_eq!(core(&s), 0);
    // Return before the PLL settles.
    let s = up();
    let m = s.mmio();
    let (cmd, cfg) = (CMD_RCGR.at(0x101c, 1), CFG_RCGR.at(0x101c, 1));
    m.write(cfg, 1);
    m.write(cmd, UPDATE);
    m.write(l, 30);
    m.write(mode, m.read(mode) | PLL_UPDATE);
    s.advance(us(9));
    m.write(cfg, 0x103);
    m.write(cmd, UPDATE);
    assert_eq!(hazards(&s), [Hazard::Unsettled(GFX3D)]);
    // Drop either rail early.
    for rail in [Rail::Mx, Rail::Gx] {
        let s = up();
        s.with_device(|m, _| m.supply(rail, 384));
        assert_eq!(
            hazards(&s),
            [Hazard::Undervolt {
                rail,
                have: 384,
                need: 416
            }]
        );
    }
}

#[test]
fn three_rails_share_a_transport() {
    use qcom_cc::GpuRails;
    use qcom_rpm_regulator::{Config as Policy, Controller as Supply, Key, Scope, Type};
    use rpm::{Resource, Set};
    let s = world(us(0));
    let rail = |r| {
        Supply::<2>::new(Policy {
            resource: Resource::new(r, 0),
            ty: Type::Smps,
            enable_time: us(0),
            slew_uv_per_us: 0,
        })
    };
    let (mut cx, mut mx, mut gx) = (rail(*b"rwcx"), rail(*b"rwmx"), rail(*b"rwgx"));
    let mut bus = rpm_model::Model::default();
    for r in [&mut cx, &mut mx, &mut gx] {
        s.run(r.start(&mut bus, &s)).unwrap();
    }
    let mut three = GpuRails {
        bus: &mut bus,
        cx: &mut cx.port(0, Scope::Active, false),
        mx: &mut mx.port(0, Scope::Active, false),
        gx: &mut gx.port(0, Scope::Active, false),
    };
    let mut cc = running(&s, &mut three);
    let edits = [(CORE, at(3)), (CX_GMU, Demand::Rate(200_000_000))]
        .map(|(id, demand)| qcom_cc::Edit { id, demand });
    s.run(cc.apply(&mut three, &s, &edits)).unwrap();
    for (rail, level) in [(&cx, 64), (&mx, 256), (&gx, 256)] {
        assert_eq!(rail.aggregate(Set::Active).get(Key::Level), Some(level));
    }
    // A pair cannot stand in for the three.
    let mut pair = qcom_cc::Rails {
        bus: &mut bus,
        cx: &mut cx.port(1, Scope::Active, false),
        mx: &mut mx.port(1, Scope::Active, false),
    };
    assert_eq!(
        s.run(pair.set(&s, Rail::Gx, 64)),
        Err(hw::Kind::Unsupported)
    );
}

#[test]
fn futures_and_register_map() {
    let h = hw::NopHal::new();
    let mut cc = Controller::new(
        hw::testing::ZeroMmio,
        Config::new(Block::Gpucc, Inputs::default()),
    );
    let f = cc.set_retention(&h, CORE, Retention::ON);
    hw::testing::assert_send(&f);
    println!("retention {}", size_of_val(&f));
    assert_eq!(Timeouts::LINUX.retain, us(1));
    assert!(BRANCH.iter().chain(FABIA).all(|r| !r.name.is_empty()));
}
