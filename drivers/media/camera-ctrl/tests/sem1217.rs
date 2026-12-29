//! SEM1217S stabilizer: identification, servo, calibration, samples,
//! programming, and removal of the CCI under all of it.
use camera_ctrl::{
    Config, Error, Fault, Invalid, State, Wait, Width,
    power::{Action, Step},
    sem1217::{
        ADDRESS, APP_BYTES, Application, Controller, Mode, Outcome, Payload, Samples, Servo,
        Status, Timeouts, UNITY, shutdown, startup,
    },
};
use camera_ctrl_model::{
    Fault as BusFault,
    lens::{Chip, Fault as Inject, LensModel, ModelConfig},
};
use hw::{
    Bound, Mmio,
    time::{ms, ns},
};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, FlatRegs, Sim};

const CFG: Config<Addr> = Config::new(ADDRESS, Width::U16, Width::U8);
const VERSION: u32 = 0x0123_4567;
const NEXT: u32 = 0x3a45_8cfe;
const STILL: Servo = Servo::Correct(Mode::STILL);

type S = Sim<FlatRegs>;

fn lens() -> LensModel {
    let mut lens = LensModel::new(ModelConfig::new(Chip::Sem1217s));
    lens.load(0x1008, &VERSION.to_le_bytes());
    for at in [0x608, 0x60c] {
        lens.load(at, &UNITY.to_le_bytes());
    }
    lens
}
fn world() -> (S, SimI2c, Controller) {
    let bus = TargetBus::new().with(ADDRESS, lens());
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(bus),
        Controller::new(CFG, Timeouts::LINUX).unwrap(),
    )
}
/// Identified and idle.
fn ready() -> (S, SimI2c, Controller) {
    let (s, mut b, mut c) = world();
    s.run_within(ms(100), c.start(&mut b, &s, Some(VERSION)))
        .unwrap()
        .unwrap();
    (s, b, c)
}
fn chip(b: &mut SimI2c) -> &mut LensModel {
    b.bus.target_mut(ADDRESS).unwrap()
}
fn registers(b: &mut SimI2c) -> Vec<u32> {
    chip(b).messages().iter().map(|m| m.0).collect()
}
fn image(version: u32) -> Vec<u8> {
    let mut data: Vec<u8> = (0..APP_BYTES).map(|i| i.wrapping_mul(101) as u8).collect();
    data[APP_BYTES - 12..APP_BYTES - 8].copy_from_slice(&version.to_le_bytes());
    data[APP_BYTES - 4..].copy_from_slice(b"1217");
    data
}

#[test]
fn power_follows_the_published_order() {
    let up: [Step<u8, u8>; 2] = startup(4, 9);
    let down: [Step<u8, u8>; 2] = shutdown(4, 9);
    assert_eq!(up.map(|s| s.action), [Action::Supply(4), Action::Supply(9)]);
    assert_eq!(
        down.map(|s| s.action),
        [Action::Supply(9), Action::Supply(4)]
    );
    assert_eq!(up[1].settle, ms(30));
    assert!(camera_ctrl::power::Sequence::new(&up, &down).is_ok());
}

#[test]
fn widths_and_bounds_are_checked_before_access() {
    let narrow = Config::new(ADDRESS, Width::U8, Width::U8);
    assert!(Controller::new(narrow, Timeouts::LINUX).is_err());
    let words = Config::new(ADDRESS, Width::U16, Width::U16);
    assert!(Controller::new(words, Timeouts::LINUX).is_err());
    let mut short = CFG;
    short.read_limit = 43;
    assert!(Controller::new(short, Timeouts::LINUX).is_err());
    let unpaced = Timeouts {
        job: Bound::new(ms(1), ms(0)),
        ..Timeouts::LINUX
    };
    assert!(Controller::new(CFG, unpaced).is_err());
}

#[test]
fn nothing_is_written_to_a_chip_which_is_not_identified() {
    let (s, mut b, mut c) = world();
    chip(&mut b).load(0, &[1, 2]);
    let expected = Fault::Version {
        expected: NEXT,
        observed: VERSION,
    };
    assert_eq!(
        s.run_within(ms(100), c.start(&mut b, &s, Some(NEXT))),
        Some(Err(expected.into()))
    );
    assert!(!c.identified());
    s.run_within(ms(100), c.stop(&mut b, &s)).unwrap().unwrap();

    // Without a version to compare with, only the probe is allowed.
    let status = Status {
        version: VERSION,
        focus: 1,
        stabilizer: 2,
    };
    assert_eq!(
        s.run_within(ms(100), c.start(&mut b, &s, None)),
        Some(Ok(status))
    );
    let refused: Error = Invalid::State.into();
    s.run_within(ms(100), async {
        assert_eq!(c.enable(&mut b, &s, STILL).await, Err(refused));
        assert_eq!(c.calibrate(&mut b, &s).await, Err(refused));
        assert_eq!(c.store(&mut b, &s).await, Err(refused));
        assert_eq!(c.gains(&mut b, &s).await, Err(refused));
        assert!(c.samples(&mut b, &s).await.is_err());
        c.stop(&mut b, &s).await.unwrap();
        assert_eq!(
            c.start(&mut b, &s, Some(0)).await,
            Err(Invalid::Value(0).into())
        );
    })
    .unwrap();
    assert_eq!(registers(&mut b), []);
}

#[test]
fn start_waits_for_the_boot() {
    let (s, mut b, mut c) = world();
    chip(&mut b).load(1, &[0]);
    chip(&mut b).inject(Inject::Bus(BusFault::Change {
        at: hw::Instant::ZERO + ms(12),
        offset: 1,
        value: 1,
    }));
    s.run_within(ms(100), c.start(&mut b, &s, Some(VERSION)))
        .unwrap()
        .unwrap();
    assert!(s.now() >= hw::Instant::ZERO + ms(12));
    assert!(c.identified());

    let (s, mut b, mut c) = world();
    chip(&mut b).load(1, &[0]);
    assert!(matches!(
        s.run_within(ms(100), c.start(&mut b, &s, Some(VERSION))),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(1),
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn servo_runs_and_stops() {
    let (s, mut b, mut c) = ready();
    s.run_within(ms(500), async {
        c.enable(&mut b, &s, STILL).await.unwrap();
        assert_eq!(c.state(), State::Streaming);
        assert_eq!(
            c.enable(&mut b, &s, STILL).await,
            Err(Invalid::State.into())
        );
        c.disable(&mut b, &s).await.unwrap();
        assert_eq!(c.state(), State::Ready);
        c.enable(&mut b, &s, Servo::Center).await.unwrap();
        c.stop(&mut b, &s).await.unwrap();
        c.stop(&mut b, &s).await.unwrap();
    })
    .unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(registers(&mut b), [2, 0, 0, 0, 0]);
    assert_eq!((chip(&mut b).byte(0), chip(&mut b).byte(1)), (0, 1));
    assert_eq!(chip(&mut b).violations(), 0);
}

#[test]
fn a_servo_left_on_is_taken_over() {
    let (s, mut b, mut c) = world();
    chip(&mut b).load(0, &[1, 2]);
    s.run_within(ms(200), async {
        c.start(&mut b, &s, Some(VERSION)).await.unwrap();
        c.stop(&mut b, &s).await.unwrap();
    })
    .unwrap();
    assert_eq!(registers(&mut b), [0]);
    assert_eq!(chip(&mut b).byte(1), 1);
}

#[test]
fn a_cancelled_enable_is_switched_off_again() {
    let mut writes = 0;
    for t in 0..12u64 {
        let (s, mut b, mut c) = ready();
        if s.run_within(ns(t * 400_000), c.enable(&mut b, &s, STILL))
            .is_some()
        {
            continue;
        }
        let begun = registers(&mut b).contains(&0);
        // The status still says off: the write must happen all the same.
        chip(&mut b).complete();
        chip(&mut b).load(1, &[1]);
        s.run_within(ms(200), c.stop(&mut b, &s)).unwrap().unwrap();
        if begun {
            writes += 1;
            assert_eq!(chip(&mut b).byte(0), 0);
        }
        assert_eq!(c.state(), State::Stopped);
    }
    assert!(writes > 0);
}

#[test]
fn an_enable_without_effect_times_out() {
    let (s, mut b, mut c) = ready();
    chip(&mut b).inject(Inject::Stuck);
    assert!(matches!(
        s.run_within(ms(100), c.enable(&mut b, &s, STILL)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(1),
            ..
        }))
    ));
    s.run_within(ms(100), c.stop(&mut b, &s)).unwrap().unwrap();
    assert_eq!(chip(&mut b).byte(0), 0);
}

#[test]
fn calibration_then_flash() {
    let (s, mut b, mut c) = ready();
    chip(&mut b).drift([0xfff3, 0x0042]);
    let begin = s.now();
    let found = s.run_within(ms(1000), c.calibrate(&mut b, &s));
    assert_eq!(found, Some(Ok([0xfff3, 0x0042])));
    assert!(s.now() >= begin + ms(100));
    assert_eq!(chip(&mut b).flash().len(), 0);
    s.run_within(ms(1000), c.store(&mut b, &s))
        .unwrap()
        .unwrap();
    assert_eq!(c.state(), State::Ready);
    let stored = chip(&mut b).flash();
    assert_eq!(stored.len(), 1);
    assert_eq!(stored[0][..4], [0xf3, 0xff, 0x42, 0]);
    assert_eq!(registers(&mut b), [0x600, 0x300]);
    assert_eq!(chip(&mut b).violations(), 0);
}

#[test]
fn a_failed_calibration_or_flash_write_is_reported() {
    for (bits, fails) in [(0x100, true), (0x200, true), (0x40, false)] {
        let (s, mut b, mut c) = ready();
        chip(&mut b).inject(Inject::Job(bits));
        let r = s.run_within(ms(1000), c.calibrate(&mut b, &s)).unwrap();
        if fails {
            assert_eq!(r, Err(Fault::Stabilizer(bits).into()));
            assert_eq!(c.state(), State::Failed);
        } else {
            assert_eq!(r, Ok([0; 2]));
        }
    }
    let (s, mut b, mut c) = ready();
    chip(&mut b).inject(Inject::Job(0x340));
    assert_eq!(
        s.run_within(ms(1000), c.store(&mut b, &s)),
        Some(Err(Fault::Stabilizer(0x340).into()))
    );
    assert_eq!(chip(&mut b).flash().len(), 0);
}

#[test]
fn stop_waits_for_a_flash_write() {
    let (s, mut b, mut c) = ready();
    chip(&mut b).inject(Inject::Stuck);
    assert!(
        s.run_within(ms(120), c.store(&mut b, &s)).is_none(),
        "still writing"
    );
    assert!(matches!(
        s.run_within(ms(60_000), c.stop(&mut b, &s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(0x300),
            ..
        }))
    ));
    assert_eq!(registers(&mut b), [0x300]);
    chip(&mut b).complete();
    s.run_within(ms(1000), c.stop(&mut b, &s)).unwrap().unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(chip(&mut b).flash().len(), 1);
}

#[test]
fn gains_latch_per_axis_while_running() {
    let (s, mut b, mut c) = ready();
    let gains = [0x3f8c_cccd, 0xbf40_0000];
    s.run_within(ms(500), async {
        assert_eq!(c.gains(&mut b, &s).await, Ok([UNITY; 2]));
        assert_eq!(
            c.set_gains(&mut b, &s, gains).await,
            Err(Invalid::State.into())
        );
        c.enable(&mut b, &s, STILL).await.unwrap();
        assert_eq!(
            c.set_gains(&mut b, &s, [UNITY, 0x7f80_0000]).await,
            Err(Invalid::Gain.into())
        );
        c.set_gains(&mut b, &s, gains).await.unwrap();
        assert_eq!(c.gains(&mut b, &s).await, Ok(gains));
        c.stop(&mut b, &s).await.unwrap();
    })
    .unwrap();
    assert_eq!(chip(&mut b).gains(), gains.map(u32::to_le_bytes));
    assert_eq!(
        registers(&mut b)[2..12],
        [
            0x608, 0x609, 0x60a, 0x60b, 0x600, 0x60c, 0x60d, 0x60e, 0x60f, 0x600
        ]
    );
    assert_eq!(chip(&mut b).violations(), 0);
}

#[test]
fn samples_come_oldest_first() {
    let (s, mut b, mut c) = ready();
    // Two samples, 3000 ticks of 33 ns before the read.
    chip(&mut b).load(0x1100, &[0xa2, 0, 0xb8, 0x0b, 1, 0x10, 2, 0x20, 3, 0, 4, 0]);
    s.run_within(ms(500), async {
        c.enable(&mut b, &s, STILL).await.unwrap();
        let (samples, at) = c.samples(&mut b, &s).await.unwrap();
        assert_eq!(at, s.now());
        assert_eq!(samples.len(), 2);
        assert!(!samples.overrun() && !samples.is_empty());
        assert_eq!(samples.age(), Some(ns(100_000)));
        let halls: Vec<_> = samples.halls().collect();
        assert_eq!(halls, [[3, 4], [0x1001, 0x2002]]);
        c.stop(&mut b, &s).await.unwrap();
    })
    .unwrap();
}

#[test]
fn application_is_checked_and_programmed() {
    let data = image(NEXT);
    assert!(Application::parse(&data[1..]).is_err());
    assert!(Application::parse(&data[..32 * 1024]).is_err());
    assert!(Application::parse(&image(0)).is_err());
    let mut other = data.clone();
    other[APP_BYTES - 1] = b'5';
    assert!(matches!(
        Application::parse(&other),
        Err(Error::Invalid(Invalid::Value(0x3132_3135)))
    ));

    let app = Application::parse(&data).unwrap();
    for empty in [false, true] {
        let (s, mut b, mut c) = world();
        if empty {
            chip(&mut b).load(0x1008, &[0; 4]);
            chip(&mut b).load(1, &[1]);
        } else {
            chip(&mut b).load(0, &[1, 2]);
            chip(&mut b).load(0x200, &[1, 2]);
        }
        s.run_within(ms(100), c.start(&mut b, &s, None))
            .unwrap()
            .unwrap();
        let mut scratch = [0; 258];
        assert!(
            s.run(c.install(&mut b, &s, app, Payload::Bytes256, &mut scratch[1..]))
                .is_err()
        );
        let begin = s.now();
        let r = s.run_within(
            ms(6000),
            c.install(&mut b, &s, app, Payload::Bytes256, &mut scratch),
        );
        let previous = if empty { 0 } else { VERSION };
        assert_eq!(r, Some(Ok(Outcome::Installed { previous })));
        assert!(s.now() >= begin + ms(460 + 20 * 192));
        assert_eq!(c.transferred(), APP_BYTES);
        assert!(c.identified() && !c.interrupted_update());
        assert_eq!(chip(&mut b).application(), &data);
        let first = registers(&mut b)[..3].to_vec();
        let quiet = [0, 0x200, 0x1000];
        assert_eq!(
            first,
            if empty {
                [0x1000, 0x1100, 0x1100]
            } else {
                quiet
            }
        );
        assert_eq!(chip(&mut b).violations(), 0);

        let writes = registers(&mut b).len();
        s.run_within(ms(500), async {
            let r = c.install(&mut b, &s, app, Payload::Bytes32, &mut scratch);
            assert_eq!(r.await, Ok(Outcome::Current));
            assert_eq!(registers(&mut b).len(), writes);
            c.enable(&mut b, &s, STILL).await.unwrap();
            c.stop(&mut b, &s).await.unwrap();
            c.start(&mut b, &s, Some(NEXT)).await.unwrap();
        })
        .unwrap();
    }
}

#[test]
fn a_broken_installation_locks_the_owner() {
    let data = image(NEXT);
    let app = Application::parse(&data).unwrap();
    let version = Fault::Version {
        expected: NEXT,
        observed: VERSION,
    };
    for (fault, why) in [
        (Some(Inject::Loader(9)), Some(Fault::Update(9))),
        (Some(Inject::Version), Some(version)),
        // The published driver never reads the checksum back.
        (Some(Inject::Checksum), None),
        (None, None),
    ] {
        let (s, mut b, mut c) = ready();
        let limit = if fault.is_some() { 6000 } else { 91 };
        if let Some(fault) = fault {
            chip(&mut b).inject(fault);
        }
        let mut scratch = [0; 258];
        let r = s.run_within(
            ms(limit),
            c.install(&mut b, &s, app, Payload::Bytes256, &mut scratch),
        );
        if let (Some(_), None) = (fault, why) {
            assert!(matches!(r, Some(Ok(_))));
            continue;
        }
        assert_eq!(r, why.map(|e| Err(e.into())));
        assert!(c.interrupted_update() && !c.identified());
        assert_eq!(s.run(c.stop(&mut b, &s)), Err(Invalid::State.into()));
        assert_eq!(s.run(c.start(&mut b, &s, None)), Err(Invalid::State.into()));
    }
}

proptest! {
    #[test]
    fn samples_decode(raw in prop::array::uniform32(any::<u8>()), tail in prop::array::uniform12(any::<u8>())) {
        let mut data = [0; 44];
        data[..32].copy_from_slice(&raw);
        data[32..].copy_from_slice(&tail);
        let s = Samples::decode(&data);
        let n = usize::from(data[0] & 15);
        prop_assert_eq!(s.len(), n.min(10));
        prop_assert_eq!(s.halls().count(), s.len());
        prop_assert_eq!(s.overrun(), n > 10);
        // Linux writes the reversed pairs out high byte first.
        let linux: Vec<u8> = (0..s.len()).rev().flat_map(|j| {
            let p = &data[4 + 4 * j..][..4];
            [p[1], p[0], p[3], p[2]]
        }).collect();
        let ours: Vec<u8> = s.halls().flatten().flat_map(u16::to_be_bytes).collect();
        prop_assert_eq!(ours, linux);
        let ticks = u16::from_le_bytes([data[2], data[3]]);
        let age = u64::from(ticks) * 100 / 3;
        prop_assert_eq!(s.age(), (n > 0 && ticks <= 60_000).then(|| ns(age)));
    }
    #[test]
    fn finite_gains_reach_the_chip(x in any::<u32>(), y in any::<u32>()) {
        let (s, mut b, mut c) = ready();
        s.run(c.enable(&mut b, &s, STILL)).unwrap();
        let r = s.run(c.set_gains(&mut b, &s, [x, y]));
        let fine = f32::from_bits(x).is_finite() && f32::from_bits(y).is_finite();
        prop_assert_eq!(r.is_ok(), fine);
        if fine {
            prop_assert_eq!(chip(&mut b).gains(), [x, y].map(u32::to_le_bytes));
        }
    }
}

fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}

async fn path<M: Mmio>(s: &Sim<CciModel>, m: M, app: Option<Application<'_>>) -> Result<(), Error> {
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(m, cfg).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut bus = host.port(M0);
    let b = &mut bus;
    let mut c = Controller::new(CFG, Timeouts::LINUX)?;
    if let Some(app) = app {
        c.start(b, s, None).await?;
        let mut scratch = [0; 258];
        c.install(b, s, app, Payload::Bytes256, &mut scratch)
            .await?;
    } else {
        c.start(b, s, Some(VERSION)).await?;
        c.calibrate(b, s).await?;
        c.store(b, s).await?;
        c.enable(b, s, STILL).await?;
        c.set_gains(b, s, [UNITY; 2]).await?;
        c.samples(b, s).await?;
        c.disable(b, s).await?;
        c.offsets(b, s).await?;
    }
    c.stop(b, s).await?;
    host.stop(s).await.map_err(bus_error)
}

fn run(k: u64, app: Option<Application<'_>>) -> u64 {
    let mut model = CciModel::new(HostModel::default());
    model.bus_mut(M0).attach(ADDRESS, lens());
    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(20_000), path(&s, regs, app))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CCI).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn removal_of_the_adapter() {
    let count = run(u64::MAX, None);
    eprintln!("sem1217 over CCI: removal sweep over {count} accesses");
    for k in 0..=count {
        run(k, None);
    }
}

#[test]
fn removal_during_an_installation() {
    let data = image(NEXT);
    let app = Some(Application::parse(&data).unwrap());
    let count = run(u64::MAX, app);
    eprintln!("sem1217 installation over CCI: {count} accesses");
    for k in (0..=count).step_by(149).chain(count - 40..=count) {
        run(k, app);
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl Future + Send) -> usize {
        assert_send(&f);
        let size = size_of_val(&f);
        drop(f);
        size
    }
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(ZeroMmio, cfg).unwrap();
    let mut bus = host.port(M0);
    let b = &mut bus;
    let h = NopHal::new();
    let mut c = Controller::new(CFG, Timeouts::LINUX).unwrap();
    let data = image(NEXT);
    let app = Application::parse(&data).unwrap();
    let sizes = [
        measured(c.start(b, &h, None)),
        measured(c.enable(b, &h, STILL)),
        measured(c.calibrate(b, &h)),
        measured(c.set_gains(b, &h, [UNITY; 2])),
        measured(c.samples(b, &h)),
        measured(c.install(b, &h, app, Payload::Bytes32, &mut [])),
        measured(c.stop(b, &h)),
    ];
    eprintln!("sem1217 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
