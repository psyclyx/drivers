//! DDIC model lifecycle, command transitions and fault handling.
#[path = "controller/temperature.rs"]
mod temperature;
#[path = "controller/timing.rs"]
mod timing;
use dsi_model::{CHANNEL, TargetBus};
use gs_cm4::{
    Acl, Config, Controller, Error, Fault, Hbm, Idle, Insertion, Invalid, LaneRate, Mode,
    Operation, Rate, Resolution, Revision, Scan, Settings, State, Te, Te2,
    power::{Rail, Supplies},
};
use gs_cm4_model::{Glass, Power};
use hw::{Kind, NopHal, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};
const RESET: gpio::Line<()> = gpio::Line {
    pin: (),
    active_low: true,
};
const HIGH: Settings = Settings::new(Mode {
    resolution: Resolution::Wqhd,
    scan: Scan::Variable(Te::Hz240),
});
fn fixture() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
    c.prepared(&sim);
    (sim, Glass::bus(CHANNEL), c)
}
fn glass(b: &mut TargetBus) -> &mut Glass {
    b.target::<Glass>(CHANNEL).unwrap()
}
#[test]
fn startup_and_shutdown() {
    let (s, mut bus, mut c) = fixture();
    let mut power = Power::default();
    let mut rails = Supplies::OFF;
    let start = s.now();
    s.run(rails.prepare(&mut power, &s)).unwrap();
    s.run(c.reset(&mut power, RESET, &s)).unwrap();
    assert_eq!(power.levels, [true, false, true]);
    s.run(rails.post_enable(&mut power, &s)).unwrap();
    s.run(c.enable(&mut bus, &s, HIGH)).unwrap();
    assert_eq!(rails.enabled(), 3);
    assert_eq!(c.state(), State::Running);
    assert!(s.now().since(start) >= ms(139));
    assert_eq!(s.run(c.check(&mut bus, &s)), Ok(0x9c));
    assert_eq!(s.run(c.id(&mut bus, &s)), Ok([3, 5, 7, 11, 13]));
    assert_eq!(bus.log[0].data, [0x9d, 1]);
    assert_eq!(bus.log[1].kind, dsi::ty::PPS);
    assert_eq!(bus.log[2].data, [0x11]);
    assert_eq!(bus.log[3].data, [0x35]);
    assert_eq!(bus.log[4].data, [0x2a, 0, 0, 4, 255]);
    assert_eq!(bus.log[5].data, [0x2b, 0, 0, 11, 39]);
    let panel = glass(&mut bus);
    assert!(panel.panel.display && !panel.panel.sleeping && panel.panel.tearing && !panel.unlocked);
    assert_eq!(panel.panel.brightness, 1209);
    assert_eq!(panel.param(0xb9, 1), Some([0x51].as_slice()));
    assert_eq!(panel.param(0x60, 0), Some([7].as_slice()));
    assert_eq!(panel.param(0xbd, 0), Some([0x21, 0x41].as_slice()));
    assert_eq!(panel.param(0xc5, 0x36).unwrap().len(), 36);
    s.run(c.disable(&mut bus, &s)).unwrap();
    s.run(rails.pre_disable(&mut power, &s)).unwrap();
    RESET.write(&mut power, true).unwrap();
    s.run(rails.off(&mut power, &s)).unwrap();
    assert_eq!(
        power.votes,
        [
            (Rail::Vddi, true),
            (Rail::Vci, true),
            (Rail::Vddd, true),
            (Rail::Vddd, false),
            (Rail::Vci, false),
            (Rail::Vddi, false)
        ]
    );
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(rails.enabled(), 0);
    assert!(glass(&mut bus).panel.sleeping);
    assert!(s.now().since(start) >= ms(262));
}
#[test]
fn partial_power_and_reset_failure() {
    let (sim, _, mut ctrl) = fixture();
    let mut p = Power {
        fail: Some(1),
        reset_failure: true,
        ..Power::default()
    };
    let mut rails = Supplies::OFF;
    assert_eq!(
        sim.run(rails.prepare(&mut p, &sim)),
        Err(Error::Device(Fault::Power(Kind::Device)))
    );
    assert_eq!(rails.enabled(), 1);
    p.fail = None;
    sim.run(rails.off(&mut p, &sim)).unwrap();
    assert_eq!(p.votes, [(Rail::Vddi, true), (Rail::Vddi, false)]);
    assert_eq!(
        sim.run(ctrl.reset(&mut p, RESET, &sim)),
        Err(Error::Device(Fault::Gpio))
    );
    assert_eq!(ctrl.state(), State::Failed);
    p.reset_failure = false;
    sim.run(ctrl.reset(&mut p, RESET, &sim)).unwrap();
    assert_eq!(ctrl.state(), State::Prepared);
}
#[test]
fn variable_idle_and_manual_frames() {
    let (s, mut b, mut c) = fixture();
    s.run(c.enable(&mut b, &s, HIGH)).unwrap();
    s.run(c.idle(&mut b, &s, Some(Idle::Hz10))).unwrap();
    let p = glass(&mut b);
    assert_eq!(p.param(0xbd, 0x12), Some([0, 0, 0x16].as_slice()));
    assert_eq!(p.param(0xbd, 0xae), Some([0, 3, 0].as_slice()));
    assert_eq!(p.param(0xbd, 0), Some([0xa3].as_slice()));
    let mut next = HIGH;
    next.features.insertion = Insertion::Manual(Rate::Hz60);
    next.features.te2 = Te2::Changeable;
    s.run(c.update(&mut b, &s, next)).unwrap();
    s.run(c.insert_frame(&mut b, &s)).unwrap();
    let p = glass(&mut b);
    assert_eq!(p.inserted, 1);
    assert_eq!(p.param(0xbd, 0x10), Some([0x33].as_slice()));
    assert_eq!(p.param(0xb9, 1), Some([4].as_slice()));
    assert_eq!(p.param(0x60, 0), Some([1].as_slice()));
    let count = b.log.len();
    s.run(c.update(&mut b, &s, next)).unwrap();
    assert_eq!(b.log.len(), count);
    next.features.operation = Operation::Normal;
    assert_eq!(
        s.run(c.update(&mut b, &s, next)),
        Err(Error::Invalid(Invalid::Mode))
    );
    assert_eq!(b.log.len(), count);
    next.features.insertion = Insertion::Auto(Idle::Hz1);
    next.mode.scan = Scan::Fixed(Rate::Hz60);
    s.run(c.update(&mut b, &s, next)).unwrap();
    assert_eq!(
        glass(&mut b).param(0xbd, 0x12),
        Some([0, 0, 0xec].as_slice())
    );
    assert_eq!(
        s.run(c.insert_frame(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn ambient_and_scaler() {
    let (s, mut b, mut c) = fixture();
    s.run(c.enable(&mut b, &s, HIGH)).unwrap();
    s.run(c.brightness(&mut b, &s, 0)).unwrap();
    assert!(glass(&mut b).blank);
    let mut low = HIGH;
    low.mode = Mode {
        resolution: Resolution::Fhd,
        scan: Scan::LowPower,
    };
    low.features.insertion = Insertion::Auto(Idle::Hz10);
    low.brightness = 200;
    s.run(c.update(&mut b, &s, low)).unwrap();
    assert_eq!(c.state(), State::Ambient);
    let p = glass(&mut b);
    assert!(!p.blank);
    assert_eq!(p.panel.control, 0x24);
    assert_eq!(p.panel.brightness, 176);
    assert_eq!(p.param(0xc3, 0), Some([0x0d].as_slice()));
    assert_eq!(p.param(0xbd, 0x18), Some([4, 0, 8].as_slice()));
    s.run(c.brightness(&mut b, &s, 455)).unwrap();
    assert_eq!(glass(&mut b).panel.brightness, 365);
    s.run(c.brightness(&mut b, &s, 4095)).unwrap();
    assert_eq!(glass(&mut b).panel.brightness, 758);
    s.run(c.update(&mut b, &s, HIGH)).unwrap();
    let p = glass(&mut b);
    assert_eq!(p.panel.control, 0x20);
    assert_eq!(p.panel.brightness, HIGH.brightness);
    assert_eq!(p.param(0xc3, 0), Some([0xc].as_slice()));
    assert_eq!(c.state(), State::Running);
}
#[test]
fn compensation_hbm_acl_and_temperature() {
    let (s, mut b, mut c) = fixture();
    s.run(c.enable(&mut b, &s, HIGH)).unwrap();
    let mut high = HIGH;
    high.brightness = 3900;
    high.features.hbm = Hbm::FlatZ;
    high.features.dimming = true;
    high.features.acl = Acl::Enhanced;
    glass(&mut b).ratio = 875;
    s.run(c.update(&mut b, &s, high)).unwrap();
    let p = glass(&mut b);
    assert_eq!(p.panel.control, 0xe8);
    assert_eq!(p.acl, 2);
    assert_eq!(
        p.param(0x68, 0x2f3),
        Some([0x79, 0x78, 0x8a, 0xe2, 0xe1, 0xf4].as_slice())
    );
    p.ratio = 874;
    s.run(c.commit(&mut b, &s, Rate::Hz120, Some(35_500)))
        .unwrap();
    let p = glass(&mut b);
    assert_eq!(p.param(0x67, 3), Some([26].as_slice()));
    assert_eq!(p.param(0x69, 0x67), Some([0].as_slice()));
    assert_eq!(p.acl, 0);
    s.run(c.commit(&mut b, &s, Rate::Hz120, Some(35_500)))
        .unwrap();
    assert_eq!(glass(&mut b).param(0x69, 0x67), Some([1].as_slice()));
    assert_eq!(c.current_limit(), Acl::Off);
    s.run(c.update(&mut b, &s, HIGH)).unwrap();
    assert_eq!(glass(&mut b).panel.control, 0x20);
}
#[test]
fn ffc_handoff_and_interruption() {
    let (s, mut b, mut old) = fixture();
    let mut c = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
    assert_eq!(
        s.run(c.adopt(&mut b, &s, HIGH, LaneRate::Standard)),
        Err(Error::Device(Fault::Status(0x80)))
    );
    s.run(old.enable(&mut b, &s, HIGH)).unwrap();
    s.run(c.adopt(&mut b, &s, HIGH, LaneRate::Standard))
        .unwrap();
    s.run(c.pre_ffc(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.update(&mut b, &s, HIGH)),
        Err(Error::Invalid(Invalid::Pending))
    );
    s.run(c.post_ffc(&mut b, &s, LaneRate::Alternate)).unwrap();
    assert_eq!(c.lane_rate(), LaneRate::Alternate);
    let p = glass(&mut b);
    assert_eq!(p.param(0xc5, 0x36), Some([0x11].as_slice()));
    let table = p.param(0xc5, 0x37).unwrap();
    for lane in table[3..].as_chunks::<8>().0 {
        assert_eq!(*lane, [0x51, 0xfd, 64, 0, 64, 0, 64, 0]);
    }
    b.inject(1, Kind::Device);
    assert_eq!(
        s.run(c.id(&mut b, &s)),
        Err(Error::Device(Fault::Bus(Kind::Device)))
    );
    assert!(!glass(&mut b).unlocked);
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn removal_after_every_packet() {
    let (s, mut b, mut c) = fixture();
    s.run(c.enable(&mut b, &s, HIGH)).unwrap();
    assert!(b.log.len() > 40);
    for position in 0..b.log.len() {
        let (sim, mut bus, mut ctrl) = fixture();
        bus.inject(position, Kind::Gone);
        assert_eq!(sim.run(ctrl.enable(&mut bus, &sim, HIGH)), Err(Error::Gone));
        assert_eq!(ctrl.state(), State::Failed);
        assert_eq!(bus.log.len(), position);
        assert_eq!(ctrl.settings(), None);
    }
    println!("{} packet boundaries", b.log.len());
}
#[test]
fn futures() {
    let (_, mut b, mut c) = fixture();
    let h = NopHal::new();
    let mut power = Power::default();
    {
        let f = c.identify(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("identify {}", size_of_val(&f));
    }
    {
        let f = c.blank(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("blank {}", size_of_val(&f));
    }
    {
        let f = c.unblank(&mut b, &h, HIGH);
        hw::testing::assert_send(&f);
        println!("unblank {}", size_of_val(&f));
    }
    {
        let f = c.reset(&mut power, RESET, &h);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &h, HIGH);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.update(&mut b, &h, HIGH);
        hw::testing::assert_send(&f);
        println!("update {}", size_of_val(&f));
    }
    {
        let f = c.id(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("id {}", size_of_val(&f));
    }
    {
        let f = c.brightness(&mut b, &h, 10);
        hw::testing::assert_send(&f);
        println!("brightness {}", size_of_val(&f));
    }
    {
        let f = c.update_on_te(&mut b, &h, HIGH, || Ok(None));
        hw::testing::assert_send(&f);
        println!("update_on_te {}", size_of_val(&f));
    }
    {
        let f = c.brightness_at(
            &mut b,
            &h,
            10,
            gs_cm4::sync::Presentation {
                expected: hw::Instant::ZERO,
                interval_us: 0,
            },
        );
        hw::testing::assert_send(&f);
        println!("brightness_at {}", size_of_val(&f));
    }
    {
        let f = c.settle(&h, || Ok(None));
        hw::testing::assert_send(&f);
        println!("settle {}", size_of_val(&f));
    }
    {
        let f = c.commit(&mut b, &h, Rate::Hz60, None);
        hw::testing::assert_send(&f);
        println!("commit {}", size_of_val(&f));
    }
    {
        let f = c.pre_ffc(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("pre_ffc {}", size_of_val(&f));
    }
    {
        let f = c.post_ffc(&mut b, &h, LaneRate::Standard);
        hw::testing::assert_send(&f);
        println!("post_ffc {}", size_of_val(&f));
    }
    {
        let f = c.disable(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("disable {}", size_of_val(&f));
    }
}

#[test]
fn identification() {
    let (s, mut b, mut c) = fixture();
    glass(&mut b).extension = [0x0a, 0x04, 0xa4, 0x22];
    let id = s.run(c.identify(&mut b, &s)).unwrap();
    assert_eq!(id.serial, [3, 5, 7, 11, 13]);
    assert_eq!(id.revision(), Revision::Evt1);
    assert_eq!(c.revision(), Revision::Evt1);
    assert_eq!(b.log.len(), 7);
    for (pkt, reg) in b.log.iter().zip([0xda, 0xdb, 0xdc, 0xa1]) {
        assert_eq!(pkt.data, [reg]);
        assert_eq!(pkt.kind, dsi::ty::DCS_READ);
    }
    assert_eq!(b.log[6].data, [0xf0, 0xa5, 0xa5]);
    assert!(!glass(&mut b).unlocked);
    glass(&mut b).extension = [0; 4];
    b.inject(5, Kind::Device);
    assert_eq!(
        s.run(c.identify(&mut b, &s)),
        Err(Error::Device(Fault::Bus(Kind::Device)))
    );
    assert!(!glass(&mut b).unlocked);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.revision(), Revision::Evt1);
}

#[test]
fn partial_and_retained() {
    let (s, mut b, mut c) = fixture();
    s.run(c.enable(&mut b, &s, HIGH)).unwrap();
    let next = Settings::new(Mode {
        resolution: Resolution::Fhd,
        scan: Scan::Fixed(Rate::Hz60),
    });
    let length = b.log.len();
    let dirty = fb::Rect::new(2, 302, 640, 111);
    assert_eq!(
        s.run(c.window(&mut b, &s, dirty)),
        Err(Error::Invalid(Invalid::Region))
    );
    assert_eq!(b.log.len(), length);
    let area = Resolution::Wqhd.damage(dirty).unwrap();
    assert_eq!(area, fb::Rect::new(0, 294, 1280, 126));
    s.run(c.window(&mut b, &s, area)).unwrap();
    assert_eq!(glass(&mut b).panel.pages, Some([294, 419]));
    s.run(c.pre_ffc(&mut b, &s)).unwrap();
    s.run(c.post_ffc(&mut b, &s, LaneRate::Alternate)).unwrap();
    s.run(c.brightness(&mut b, &s, 0)).unwrap();
    assert!(glass(&mut b).blank);
    let t = s.now();
    s.run(c.blank(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(t), ms(20));
    assert_eq!(c.state(), State::Blank);
    assert_eq!(glass(&mut b).panel.power(), 0x98);
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 200)),
        Err(Error::Invalid(Invalid::State))
    );
    let start = b.log.len();
    s.run(c.unblank(&mut b, &s, next)).unwrap();
    assert_eq!(s.now().since(t), ms(20));
    assert!(b.log[start..].iter().all(|m| !matches!(
        m.data.as_slice(),
        [dsi::dcs::SLEEP_OUT | dsi::dcs::SLEEP_IN]
    )));
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.lane_rate(), LaneRate::Alternate);
    let dev = glass(&mut b);
    assert!(!dev.blank && dev.panel.display && !dev.panel.sleeping);
    assert_eq!(dev.panel.pages, Some([0, 2141]));
    assert_eq!(dev.panel.columns, Some([0, 959]));
    assert_eq!(dev.panel.brightness, next.brightness);
    let partial = Resolution::Fhd.damage(dirty).unwrap();
    s.run(c.window(&mut b, &s, partial)).unwrap();
    s.run(c.update(&mut b, &s, HIGH)).unwrap();
    assert_eq!(glass(&mut b).panel.pages, Some([0, 2855]));
    assert_eq!(glass(&mut b).panel.columns, Some([0, 1279]));
    s.run(c.blank(&mut b, &s)).unwrap();
    let t = s.now();
    s.run(c.disable(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(t), ms(100));
}

#[test]
fn ambient_blank() {
    let (s, mut b, mut c) = fixture();
    let mut ambient = HIGH;
    ambient.mode.scan = Scan::LowPower;
    s.run(c.enable(&mut b, &s, ambient)).unwrap();
    s.run(c.blank(&mut b, &s)).unwrap();
    s.run(c.unblank(&mut b, &s, HIGH)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.run(c.check(&mut b, &s)), Ok(0x9c));
    assert_eq!(glass(&mut b).panel.control, HIGH.features.control());
}

#[test]
fn retained_removal() {
    let run = |cut: Option<usize>| {
        let (sim, mut b, mut c) = fixture();
        if let Some(k) = cut {
            b.inject(k, Kind::Gone);
        }
        let r = sim
            .run_within(ms(500), async {
                c.identify(&mut b, &sim).await?;
                c.enable(&mut b, &sim, HIGH).await?;
                c.window(&mut b, &sim, fb::Rect::new(0, 0, 1280, 84))
                    .await?;
                c.blank(&mut b, &sim).await?;
                c.unblank(&mut b, &sim, HIGH).await?;
                c.disable(&mut b, &sim).await
            })
            .expect("bounded");
        (r, b.log.len(), c.state())
    };
    let (result, n, state) = run(None);
    result.unwrap();
    assert_eq!(state, State::Stopped);
    assert!(n > 100);
    for i in 0..n {
        assert_eq!(run(Some(i)), (Err(Error::Gone), i, State::Failed));
    }
    println!("{n} retained packet boundaries");
}
