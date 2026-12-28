//! AUX, training, streams and failures against the board model.
#![allow(clippy::decimal_bitwise_operands)]
mod common;
use common::*;
use dp::dpcd as d;
use hw::{NopHal, time::us};
use qcom_dp::{
    AuxFault, Config, Controller, Drive, Error, Fault, Hotplug, Invalid, Lanes, Levels, Pin, Rate,
    Request, State, Status, Trouble, Unsupported, Wait,
    aux::outcome,
    exclusive, regs,
    training::{active, adjust},
    vco_div_khz,
};
use qcom_dp_model::{Fault as Bad, Held, Monitor, checksum, link, resources};

#[test]
fn picture_on_four_lanes() {
    let (s, mut c) = ready();
    let mut block = [0; 128];
    s.run(c.read_edid(&s, 0, &mut block)).unwrap();
    assert_eq!(block, qcom_dp_model::display());
    let t = s.run(c.train(&s, &mut resources(&s))).unwrap();
    assert_eq!((t.link, t.trials, t.drive), (BEST, 1, Drive::ZERO));
    s.run(c.start_video(&s, &mut resources(&s), video()))
        .unwrap();
    assert_eq!(c.state(), State::Running);
    s.with_device(|b, _| {
        assert_eq!(
            b.held,
            Held {
                power: true,
                rail: true,
                link: Some(Rate::Hbr3),
                pixel: Some(297_000),
            }
        );
        assert_eq!(b.requests[1], Request::Exclusive);
        assert_eq!(b.get(regs::DP_CONFIGURATION_CTRL), 0x4177);
        assert_eq!(b.get(regs::DP_MISC1_MISC0), 0x21);
        assert_eq!(b.get(regs::DP_TOTAL_HOR_VER), 2250 << 16 | 4400);
        assert_eq!(b.get(regs::DP_START_HOR_VER_FROM_SYNC), 82 << 16 | 384);
        assert_eq!(b.get(regs::DP_HSYNC_VSYNC_WIDTH_POLARITY), 10 << 16 | 88);
        assert_eq!(b.get(regs::DP_ACTIVE_HOR_VER), 2160 << 16 | 3840);
        assert_eq!(b.get(regs::MMSS_DP_INTF_CONFIG), 1 << 4);
        // Error correction runs.
        assert_eq!(b.monitor.get(d::FEC_STATUS), 1);
    });
    assert_eq!(c.trouble().unwrap(), Trouble::default());
    s.run(c.stop_video(&s, &mut resources(&s))).unwrap();
    assert_eq!(s.with_device(|b, _| b.held.pixel), None);
    s.run(c.sink_power(&s, false)).unwrap();
    clean(&s, &mut c);
    // The same owner starts again.
    s.run(c.start(&s, &mut resources(&s))).unwrap();
    s.run(c.probe(&s)).unwrap();
    s.run(c.train(&s, &mut resources(&s))).unwrap();
    clean(&s, &mut c);
}

/// Two lanes beside USB leave the common block alone.
#[test]
fn shared_connector() {
    for (flipped, power, mode) in [(false, 0x75, 0x5c), (true, 0x6d, 0x4c)] {
        let (s, mut c) = world(Monitor::new(BEST), config(Pin::D, flipped));
        s.run(c.start(&s, &mut resources(&s))).unwrap();
        s.run(c.probe(&s)).unwrap();
        let t = s.run(c.train(&s, &mut resources(&s))).unwrap();
        assert_eq!(t.link.lanes, Lanes::Two);
        s.with_device(|b, _| {
            assert!(!b.requests.contains(&Request::Exclusive));
            assert_eq!(b.phy(regs::DP_PHY_PD_CTL), power);
            assert_eq!(b.phy(regs::DP_PHY_MODE), mode);
            let used = usize::from(!flipped);
            let bias = |i| b.phy(regs::TXN_TRANSCEIVER_BIAS_EN.at(i, regs::PAIR));
            assert_eq!((bias(used), bias(1 - used)), (0x3f, 0x15));
        });
        // 4K at 60 Hz with 24 bits needs four lanes at 5.4 Gbit/s or two
        // at 8.1, which carry 12.7 Gbit/s with error correction.
        assert_eq!(
            s.run(c.start_video(&s, &mut resources(&s), video())),
            Err(Error::Invalid(Invalid::Bandwidth))
        );
        assert_eq!(c.state(), State::Trained);
        clean(&s, &mut c);
    }
}

#[test]
fn every_rate_and_lane_count() {
    for rate in [Rate::Rbr, Rate::Hbr, Rate::Hbr2, Rate::Hbr3] {
        for lanes in [Lanes::One, Lanes::Two, Lanes::Four] {
            let mut cfg = config(Pin::E, true);
            cfg.source = link(rate, lanes);
            let (s, mut c) = world(Monitor::new(BEST), cfg);
            s.run(c.start(&s, &mut resources(&s))).unwrap();
            s.run(c.probe(&s)).unwrap();
            let t = s.run(c.train(&s, &mut resources(&s))).unwrap();
            assert_eq!(t.link, cfg.source);
            let rail = s.with_device(|b, _| b.held.rail);
            assert_eq!(rail, rate == Rate::Hbr3);
            clean(&s, &mut c);
        }
    }
    assert_eq!(vco_div_khz(Rate::Hbr3), 1_350_000);
    assert_eq!(vco_div_khz(Rate::Rbr), 810_000);
}

/// The sink asks for more drive, a slower rate or fewer lanes.
#[test]
fn fallback() {
    let run = |edit: fn(&mut Monitor)| {
        let (s, mut c) = ready();
        s.with_device(|b, _| edit(&mut b.monitor));
        let r = s.run(c.train(&s, &mut resources(&s)));
        assert_eq!(
            c.state(),
            if r.is_ok() {
                State::Trained
            } else {
                State::Aux
            }
        );
        clean(&s, &mut c);
        r
    };
    let strong = Drive::new(2, 1).unwrap();
    let t = run(|m| m.limits.drive = Drive::new(2, 1).unwrap()).unwrap();
    assert_eq!((t.link, t.drive, t.trials), (BEST, strong, 1));
    let t = run(|m| m.limits.clock = Rate::Hbr).unwrap();
    assert_eq!((t.link, t.trials), (link(Rate::Hbr, Lanes::Four), 3));
    // An unusable eye halves the lanes, at the end of the lanes the rate
    // drops as well.
    let t = run(|m| m.limits.eye = Rate::Hbr2).unwrap();
    assert_eq!((t.link, t.trials), (link(Rate::Hbr2, Lanes::One), 4));
    // At the lowest rate the working lanes stay and the rate starts over.
    let t = run(|m| m.limits.lanes = 2).unwrap();
    assert_eq!((t.link, t.trials), (link(Rate::Hbr3, Lanes::Two), 5));
    let r = run(|m| m.limits.lanes = 0);
    assert_eq!(r, Err(Error::Device(Fault::Training)));
}

#[test]
fn drive_requests() {
    // Lane 0 wants swing 1 and lane 1 wants pre-emphasis 3.
    let status = Status([1, 0, 0, 0, 0xc1, 0]);
    let two = Lanes::Two;
    assert_eq!(adjust(status, two, 3), Drive::new(1, 2).unwrap());
    assert_eq!(adjust(status, Lanes::One, 3), Drive::new(1, 0).unwrap());
    let status = Status([1, 0, 0, 0, 3, 0]);
    assert_eq!(adjust(status, two, 2), Drive::new(2, 0).unwrap());
    assert_eq!(
        active(Status([0x11, 1, 0, 0, 0, 0]), Lanes::Four),
        Some(two)
    );
    assert_eq!(active(Status([0x10; 6]), Lanes::Four), None);
    assert_eq!(active(Status([0x11; 6]), Lanes::Four), Some(Lanes::Four));
    let low = Levels::CANOE_LOW;
    assert_eq!(low.codes(Drive::new(1, 1).unwrap()), Some((0x3e, 0x2e)));
}

#[test]
fn aux_errors() {
    let (s, mut c) = ready();
    let mut b = [0; 1];
    // Refused twice, then answered.
    s.with_device(|m, _| m.faults = vec![Bad::Reply(2, 1 << 12)]);
    s.run(c.dpcd_read(&s, d::REV, &mut b)).unwrap();
    assert_eq!(b, [0x14]);
    for (bits, fault) in [
        (1 << 12, AuxFault::Refused),
        (1 << 9, AuxFault::Silent),
        (1 << 6, AuxFault::Address),
        (1 << 27 | 1 << 3, AuxFault::Damaged),
    ] {
        s.with_device(|m, _| m.faults = vec![Bad::Reply(3, bits)]);
        assert_eq!(
            s.run(c.dpcd_read(&s, d::REV, &mut b)),
            Err(Error::Device(Fault::Aux(fault)))
        );
    }
    s.with_device(|m, _| m.faults = vec![Bad::Hang]);
    let r = s.run(c.dpcd_read(&s, d::REV, &mut b));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Aux,
            ..
        })
    ));
    s.with_device(|m, _| m.faults.clear());
    s.run(c.dpcd_read(&s, d::REV, &mut b)).unwrap();
    assert_eq!(outcome(0, true), None);
    assert_eq!(outcome(1 << 24, true), None);
    assert_eq!(outcome(1 << 3 | 1 << 18, true), Some(Ok(())));
    assert!(
        s.run(c.dpcd_write(&s, 0x10_0000, &b))
            .is_err_and(|e| e == Invalid::Message.into())
    );
    clean(&s, &mut c);
}

/// Blocks beyond the first two need the segment before every part.
#[test]
fn edid_segments() {
    let (s, mut c) = ready();
    let mut blocks = vec![qcom_dp_model::display()];
    for n in 1..4u8 {
        let mut b = [n; 128];
        b[0] = 2;
        checksum(&mut b);
        blocks.push(b);
    }
    blocks[2][127] ^= 1;
    s.with_device(|m, _| m.monitor.edid.clone_from(&blocks));
    let mut b = [0; 128];
    for n in [0u8, 1, 3] {
        s.run(c.read_edid(&s, n, &mut b)).unwrap();
        assert_eq!(b, blocks[usize::from(n)]);
    }
    assert_eq!(
        s.run(c.read_edid(&s, 2, &mut b)),
        Err(Error::Device(Fault::Edid(2)))
    );
    assert_eq!(
        s.run(c.read_edid(&s, 9, &mut b)),
        Err(Error::Device(Fault::Aux(AuxFault::Refused)))
    );
    clean(&s, &mut c);
}

/// A monitor that loses its lock is trained again under the picture.
#[test]
fn attention() {
    let (s, mut c) = ready();
    s.run(c.train(&s, &mut resources(&s))).unwrap();
    s.with_device(|b, _| {
        b.monitor.drop_link();
        b.faults = vec![Bad::Pattern];
    });
    s.run(c.start_video(&s, &mut resources(&s), video()))
        .unwrap();
    assert!(!s.run(c.maintain(&s)).unwrap());
    s.with_device(|b, _| b.monitor.drop_link());
    assert!(s.run(c.maintain(&s)).unwrap());
    assert_eq!(c.video(), Some(video()));
    s.with_device(|b, _| {
        b.set(regs::DP_DP_HPD_INT_STATUS, 0x4000_0002);
        b.set(regs::DP_INTR_STATUS2, 1 << 28);
        b.set(regs::DP_INTR_STATUS6, 0x101);
    });
    let hotplug = c.hotplug().unwrap();
    assert_eq!(
        hotplug,
        Hotplug {
            unplug: false,
            attention: true
        }
    );
    let trouble = c.trouble().unwrap();
    assert!(trouble.underflow && trouble.backpressure && trouble.late);
    s.with_device(|b, _| {
        b.monitor.drop_link();
        b.monitor.limits.lanes = 1;
    });
    assert_eq!(s.run(c.maintain(&s)), Err(Error::Device(Fault::Retrain)));
    assert_eq!(c.state(), State::Failed);
    clean(&s, &mut c);
}

#[test]
fn refused_requests() {
    for r in [
        Request::Power(true),
        Request::Exclusive,
        Request::Rail(true),
        Request::Link(Rate::Hbr3, true),
        Request::Pixel(297_000, true),
    ] {
        let (s, mut c) = world(Monitor::new(BEST), config(Pin::C, false));
        s.with_device(|b, _| b.faults = vec![Bad::Refuse(r)]);
        let got = s.run(async {
            let mut op = resources(&s);
            c.start(&s, &mut op).await?;
            c.probe(&s).await?;
            c.train(&s, &mut op).await?;
            c.start_video(&s, &mut op, video()).await
        });
        assert_eq!(got, Err(Error::Device(Fault::Provider(r))));
        clean(&s, &mut c);
    }
}

#[test]
fn stuck_hardware() {
    for (fault, what) in [
        (Bad::Lock, Some(Wait::Lock)),
        (Bad::Video, Some(Wait::Video)),
        (Bad::Idle, None),
    ] {
        let (s, mut c) = ready();
        s.with_device(|b, _| {
            b.faults = vec![fault];
            b.monitor.deaf = true;
        });
        let got = s.run(async {
            let mut op = resources(&s);
            c.train(&s, &mut op).await?;
            c.start_video(&s, &mut op, video()).await?;
            c.stop_video(&s, &mut op).await
        });
        match (got, what) {
            (Ok(()), None) => {}
            (
                Err(Error::Timeout {
                    waiting_for: got, ..
                }),
                Some(what),
            ) => assert_eq!(got, what),
            other => panic!("{other:?}"),
        }
        clean(&s, &mut c);
    }
}

#[test]
fn rejected_configurations() {
    let nop = || hw::testing::ZeroMmio;
    let good = config(Pin::D, false);
    let mut cfg = good;
    cfg.source.lanes = Lanes::Four;
    assert!(Controller::new(nop(), nop(), cfg).is_err());
    cfg = good;
    cfg.source.spread = true;
    assert!(Controller::new(nop(), nop(), cfg).is_err());
    cfg = good;
    cfg.timeouts.trials = 0;
    assert!(Controller::new(nop(), nop(), cfg).is_err());

    let (s, mut c) = world(Monitor::new(BEST), good);
    assert!(s.run(c.probe(&s)).is_err());
    assert!(s.run(c.train(&s, &mut resources(&s))).is_err());
    s.run(c.start(&s, &mut resources(&s))).unwrap();
    assert!(s.run(c.start(&s, &mut resources(&s))).is_err());
    // A dock without a monitor.
    s.with_device(|b, _| b.monitor.write(d::SINK_COUNT, &[0]));
    s.run(c.probe(&s)).unwrap();
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Error::Unsupported(Unsupported::Empty))
    );
    clean(&s, &mut c);

    let mut v = video();
    v.mode.interlace = true;
    assert_eq!(
        v.stream(BEST),
        Err(Error::Unsupported(Unsupported::Interlace))
    );
    v = video();
    v.mode.clock_khz = 675_001;
    assert_eq!(v.stream(BEST), Err(Error::Invalid(Invalid::Mode)));
}

/// An older PHY has other offsets.
#[test]
fn foreign_phy() {
    let (s, mut c) = world(Monitor::new(BEST), config(Pin::C, false));
    let r = s.run(c.start(&s, &mut async |r| {
        s.with_device(|b, cx| {
            let ok = b.resource(cx.now(), r);
            b.phy_set(regs::DP_PHY_REVISION_ID.at(3, 4), 0x50);
            ok
        })
    }));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::Phy(0x5000_0000))));
    clean(&s, &mut c);
}

/// Drop each operation at every await and shut down.
#[test]
fn cancellation() {
    let mut cut = 0;
    loop {
        let (s, mut c) = world(Monitor::new(BEST), config(Pin::C, false));
        let mut op = resources(&s);
        let limit = us(150) * cut;
        let done = s.run_within(limit, async {
            c.start(&s, &mut op).await?;
            c.probe(&s).await?;
            c.train(&s, &mut op).await?;
            c.start_video(&s, &mut op, video()).await?;
            c.stop_video(&s, &mut op).await
        });
        clean(&s, &mut c);
        if let Some(r) = done {
            r.unwrap();
            break;
        }
        cut += 1;
    }
    assert!(cut > 50);
}

#[test]
fn common_block() {
    let s = sim::Sim::new(sim::FlatRegs::new(64), sim::DMA_BASE);
    exclusive(&s.mmio(), true).unwrap();
    s.with_device(|r, _| {
        for (reg, v) in [
            (regs::USB3_DP_COM_PHY_MODE_CTRL, 2),
            (regs::USB3_DP_COM_TYPEC_CTRL, 3),
            (regs::USB3_DP_COM_SW_RESET, 0),
            (regs::USB3_DP_COM_POWER_DOWN_CTRL, 1),
            (regs::USB3_DP_COM_RESET_OVRD_CTRL, 0),
        ] {
            assert_eq!(r.bytes[reg.offset], v);
        }
    });
}

#[test]
fn futures_are_send() {
    let h = NopHal::new();
    let nop = hw::testing::ZeroMmio;
    let mut c = Controller::new(nop, nop, Config::canoe(Pin::C, false)).unwrap();
    macro_rules! size {
        ($name:literal, $f:expr) => {{
            let f = $f;
            hw::testing::assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        }};
    }
    let mut block = [0; 128];
    let mut op = async |_: Request| true;
    size!("start", c.start(&h, &mut op));
    size!("probe", c.probe(&h));
    size!("edid", c.read_edid(&h, 0, &mut block));
    size!("train", c.train(&h, &mut op));
    size!("video", c.start_video(&h, &mut op, video()));
    size!("maintain", c.maintain(&h));
    size!("stop", c.stop(&h, &mut op));
}
