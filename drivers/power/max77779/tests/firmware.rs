//! Structural validation, command sequencing, power and cleanup.
use core::pin::pin;
use hw::{NopHal, exec::step, time::ms};
use i2c_model::SimI2c;
use max77779::{
    Charger, Controller, Error, Fault, Gauge, Input, Sense, State, Timeouts, Unsupported, Wait,
    charger::ChargeState,
    firmware::{Config, FRAME, Image, Installed, PACKET, Updater, data_len},
    vimon::Monitor,
};
use max77779_model::{
    CHG, FG, PMIC, VI,
    firmware::{Injection, Model, ModelConfig},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
struct Parts {
    main: Controller,
    fg: Gauge,
    chg: Charger,
    vi: Monitor,
}
impl Parts {
    fn new() -> Self {
        Self {
            main: Controller::new(PMIC),
            fg: Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX),
            chg: Charger::new(CHG),
            vi: Monitor::new(VI),
        }
    }
    fn updater(&mut self) -> Updater<'_> {
        Updater::new(
            &mut self.main,
            &mut self.fg,
            &mut self.chg,
            &mut self.vi,
            Config::linux(Input::Wired),
        )
        .unwrap()
    }
}
fn setup(cfg: ModelConfig) -> (Sim<FlatRegs>, SimI2c, Parts, Model) {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let model = Model::new(cfg);
    let mut b = SimI2c::new(model.bus());
    let mut parts = Parts::new();
    let id = s.run(parts.main.start(&mut b, &s)).unwrap();
    assert_eq!(id.firmware, (3, 8));
    (s, b, parts, model)
}
#[test]
fn complete() {
    let cfg = ModelConfig::default();
    let (s, mut b, mut p, model) = setup(cfg);
    let bytes = cfg.image();
    let image = Image::parse(&bytes).unwrap();
    assert_eq!(image.frames(), 2);
    assert_eq!(image.payload().len(), 21 * 42);
    let info = s.run(p.updater().update(&mut b, &s, image)).unwrap();
    assert_eq!(
        info,
        Installed {
            version: (3, 9),
            crc: cfg.crc
        }
    );
    assert_eq!(model.commands(), [0, 0x70, 0x72, 0x72, 0x77, 0x74, 0]);
    assert_eq!(model.pages(), [0, 0, 1, 2, 3, 0, 0, 0]);
    assert_eq!(model.resets(), 1);
    assert!(model.locked());
    assert_eq!(model.mode(), 4);
    assert_eq!(p.main.state(), State::Running);
    assert_eq!(p.chg.state(), ChargeState::Stopped);
    assert_eq!(
        s.run(p.fg.sample(&mut b, &s)),
        Err(Error::Device(Fault::Reset))
    );
    assert_eq!(
        s.run(p.updater().update(&mut b, &s, image)),
        Err(Error::Unsupported(Unsupported::Firmware))
    );
}
#[test]
fn preflight() {
    let cfg = ModelConfig::default();
    for (voltage, input) in [
        (51_199, 0x60),
        (u16::MAX, 0x60),
        (54_000, 0),
        (54_000, 0x61),
    ] {
        let (s, mut b, mut p, model) = setup(ModelConfig {
            voltage,
            input,
            ..cfg
        });
        let bytes = cfg.image();
        let image = Image::parse(&bytes).unwrap();
        assert_eq!(
            s.run(p.updater().update(&mut b, &s, image)),
            Err(Error::Device(Fault::Source))
        );
        assert!(model.locked() && model.commands().is_empty());
        assert_eq!(p.chg.state(), ChargeState::Attached);
    }
    let (s, mut b, mut p, model) = setup(cfg);
    for (major, minor) in [(2, 10), (3, 8), (3, 7), (4, 1)] {
        let mut data = cfg.image();
        data[6..8].copy_from_slice(&[minor, major]);
        assert_eq!(
            s.run(p.updater().update(&mut b, &s, Image::parse(&data).unwrap())),
            Err(Error::Unsupported(Unsupported::Firmware))
        );
    }
    assert_eq!(model.commands(), []);
    let mut bad = Config::linux(Input::Wireless);
    bad.timeouts.startup.poll = ms(0);
    assert!(Updater::new(&mut p.main, &mut p.fg, &mut p.chg, &mut p.vi, bad).is_err());
}
#[test]
fn corrupted() {
    let cfg = ModelConfig::default();
    for i in [
        8,
        50,
        50 + 256,
        50 + 768,
        50 + 840,
        50 + 882,
        cfg.image().len() - 1,
    ] {
        let (s, mut b, mut p, model) = setup(cfg);
        let mut data = cfg.image();
        data[i] ^= 1;
        let r = s.run(p.updater().update(&mut b, &s, Image::parse(&data).unwrap()));
        assert_eq!(r, Err(Error::Device(Fault::Response(0xf4))));
        assert!(model.locked() && model.mode() == 4);
    }
}
#[test]
fn transfer_faults() {
    for (fault, expected) in [
        (Injection::Reject(0x72, 0xf1), Fault::Response(0xf1)),
        (Injection::Reject(0x77, 0xf0), Fault::Response(0xf0)),
        (Injection::Invalid, Fault::Verification),
        (Injection::Old, Fault::Version),
        (Injection::Timer, Fault::Timer),
        (
            Injection::Nak(VI, 0x80),
            Fault::Bus(i2c::ErrorKind::DataNak),
        ),
    ] {
        let cfg = ModelConfig::default();
        let (s, mut b, mut p, model) = setup(cfg);
        model.inject(Some(fault));
        let data = cfg.image();
        let r = s.run(p.updater().update(&mut b, &s, Image::parse(&data).unwrap()));
        assert_eq!(r, Err(Error::Device(expected)), "{fault:?}");
        assert!(model.locked());
        assert_eq!(model.mode(), 4);
        assert_eq!(model.resets(), 1);
        assert!(!p.updater().pending());
    }
    let cfg = ModelConfig {
        crc: 0,
        ..ModelConfig::default()
    };
    let (s, mut b, mut p, model) = setup(cfg);
    let data = cfg.image();
    let r = s.run(p.updater().update(&mut b, &s, Image::parse(&data).unwrap()));
    assert_eq!(r, Err(Error::Device(Fault::Verification)));
    assert!(model.locked());
}
#[test]
fn deadlines() {
    for (fault, wait) in [
        (Injection::Busy, Wait::Session),
        (Injection::NoPor, Wait::Reboot),
        (Injection::Reject(0x77, 255), Wait::Response),
        (Injection::Boot, Wait::Boot),
    ] {
        let cfg = ModelConfig::default();
        let (s, mut b, mut p, model) = setup(cfg);
        model.inject(Some(fault));
        let bytes = cfg.image();
        let mut fwu = p.updater();
        let r = s
            .run_within(
                ms(55_000),
                fwu.update(&mut b, &s, Image::parse(&bytes).unwrap()),
            )
            .unwrap();
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait),
            "{r:?}"
        );
        assert!(model.locked() && model.mode() == 4);
        assert_eq!(fwu.pending(), fault == Injection::Boot);
        model.inject(None);
        s.run(fwu.recover(&mut b, &s)).unwrap();
        assert_eq!(model.resets(), 1);
    }
}
#[test]
fn restore_locks() {
    let cfg = ModelConfig::default();
    let (s, mut b, mut p, model) = setup(cfg);
    model.inject(Some(Injection::Lock));
    let bytes = cfg.image();
    assert!(
        s.run(
            p.updater()
                .update(&mut b, &s, Image::parse(&bytes).unwrap())
        )
        .is_err()
    );
    assert_eq!(model.mode(), 4);
    assert!(!model.locked());
    assert!(p.updater().pending());
    assert_eq!(p.main.state(), State::Updating);
    assert!(s.run(p.main.start(&mut b, &s)).is_err());
    model.inject(None);
    s.run(p.updater().recover(&mut b, &s)).unwrap();
    assert!(model.locked());
    assert_eq!(model.resets(), 1);
}
#[test]
fn cancel_at_each_wait() {
    let cfg = ModelConfig::default();
    let bytes = cfg.image();
    let image = Image::parse(&bytes).unwrap();
    for cut in 1..=13 {
        let (s, mut b, mut p, model) = setup(cfg);
        {
            let mut fwu = p.updater();
            let mut f = pin!(fwu.update(&mut b, &s, image));
            for _ in 0..cut {
                assert!(step(f.as_mut()).is_pending());
                s.advance(ms(50));
            }
        }
        assert!(p.updater().pending());
        s.run(p.updater().recover(&mut b, &s)).unwrap();
        assert_eq!(model.resets(), 1);
        assert!(model.locked() && model.mode() == 4);
        assert_eq!(p.main.state(), State::Running);
    }
}
#[test]
fn send() {
    let mut parts = Parts::new();
    let mut fwu = parts.updater();
    let bytes = ModelConfig::default().image();
    let image = Image::parse(&bytes).unwrap();
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    {
        let f = fwu.update(&mut bus, &NopHal, image);
        hw::testing::assert_send(&f);
        println!("update {}", size_of_val(&f));
    }
    {
        let f = fwu.recover(&mut bus, &NopHal);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn layout(size in 0usize..16384){
        let mut data=vec![1;size];
        let valid=size>=176&&(size-8)%42==0;
        prop_assert_eq!(Image::parse(&data).is_ok(),valid);
        if valid{
            let img=Image::parse(&data).unwrap();
            prop_assert_eq!(data_len(size),Some(size-134));
            prop_assert_eq!(img.frames(),img.payload().chunks(FRAME).count());
            prop_assert!(img.payload().len().is_multiple_of(PACKET));
            data[7]=255;
            prop_assert!(Image::parse(&data).is_err());
        }
    }
}
#[test]
fn firmware_log_and_pack_on_separate_controllers() {
    use at24::{Chip, Config as Eeprom};
    use max77779::{
        Scratch,
        journal::{Counts, Journal, Status},
        record::{Pack, Slot},
    };
    use max77779_model::{Memory, SP, pack};
    use nvmem::{Pair, Port, Span};
    let cfg = ModelConfig::default();
    let (s, mut primary, mut parts, model) = setup(cfg);
    primary
        .bus
        .attach(SP, i2c_model::Indexed::<Memory, 2>::new(Memory::default()));
    let mut scratch = Scratch::new(SP, 124, 64).unwrap();
    let addr = i2c::Addr::new(0x54);
    let mut battery = SimI2c::default();
    at24_model::install(
        &mut battery.bus,
        at24_model::ModelConfig::new(addr, Chip::C08, 16),
    )
    .unwrap();
    let mut config = Eeprom::new(addr, Chip::C08);
    config.page_size = 16;
    let mut eeprom = at24::Controller::new(config).unwrap();
    s.run(eeprom.start(&mut battery, &s)).unwrap();
    let mut buses = [primary, battery];
    let mut n = Pair::new(
        Port {
            provider: &mut scratch,
            bus: |c: &mut [SimI2c; 2]| &mut c[0],
            span: Span::new(0, 0, 64).unwrap(),
        },
        Port {
            provider: &mut eeprom,
            bus: |c: &mut [SimI2c; 2]| &mut c[1],
            span: Span::new(100, 240, 40).unwrap(),
        },
    )
    .unwrap();
    let slot = Slot::new(18, 110).unwrap();
    let pack_id = Pack {
        version: 6,
        design: 2000,
    };
    s.run(slot.save(&mut n, &mut buses, &s, pack_id, pack().learned))
        .unwrap();
    let bytes = cfg.image();
    let image = Image::parse(&bytes).unwrap();
    let journal = Journal::new(101, 4, 8).unwrap();
    let attempt = s
        .run(journal.begin(&mut n, &mut buses, &s, image, 0x3456))
        .unwrap();
    let interim = s.run(journal.load(&mut n, &mut buses, &s)).unwrap();
    assert_eq!(interim.status, Status::Updating);
    assert_eq!(
        interim.counts,
        Counts {
            success: 0,
            failed: 1
        }
    );
    assert!(
        s.run(journal.begin(&mut n, &mut buses, &s, image, 0x3456))
            .is_err()
    );
    let info = s
        .run(parts.updater().update(&mut buses[0], &s, image))
        .unwrap();
    assert_eq!(
        s.run(attempt.finish(&mut n, &mut buses, &s, Some(Installed { crc: 0, ..info }))),
        Err(Error::Device(Fault::Verification))
    );
    for _ in 0..2 {
        s.run(attempt.finish(&mut n, &mut buses, &s, Some(info)))
            .unwrap();
    }
    assert_eq!(model.resets(), 1);
    let record = s.run(journal.load(&mut n, &mut buses, &s)).unwrap();
    assert_eq!(
        record.counts,
        Counts {
            success: 1,
            failed: 0
        }
    );
    assert_eq!(record.status, Status::Normal);
    assert_eq!(record.installed(info.version), Some(0x3456));
    assert_eq!(record.installed((3, 8)), None);
    assert_eq!(
        s.run(slot.restore(&mut n, &mut buses, &s, pack_id)),
        Ok(Some(pack().learned))
    );
}

#[test]
fn interrupted_journal_preserves_failure_and_refuses_bad_geometry() {
    use max77779::{
        Scratch,
        journal::{Counts, Journal, Status},
    };
    use max77779_model::SP;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(max77779_model::ModelConfig::default().bus());
    let mut n = Scratch::new(SP, 112, 32).unwrap();
    let bytes = ModelConfig::default().image();
    let image = Image::parse(&bytes).unwrap();
    assert!(Journal::new(0, 2, 5).is_err());
    assert!(Journal::new(5, 2, 6).is_err());
    assert!(Journal::new(0, 2, u32::MAX - 2).is_err());
    let log = Journal::new(0, 2, 6).unwrap();
    assert!(s.run(log.load(&mut n, &mut b, &s)).is_err());
    s.run(n.write(&mut b, &s, 0, &[1])).unwrap();
    assert_eq!(Counts::decode([0xff; 4]), Counts::default());
    assert_eq!(Counts::decode([9, 0, 3, 5]), Counts::default());
    s.run(log.begin(&mut n, &mut b, &s, image, 15)).unwrap();
    s.run(log.recovered_base(&mut n, &mut b, &s)).unwrap();
    let tx = s.run(log.begin(&mut n, &mut b, &s, image, 16)).unwrap();
    s.run(tx.finish(&mut n, &mut b, &s, None)).unwrap();
    let current = s.run(log.load(&mut n, &mut b, &s)).unwrap();
    assert_eq!(current.status, Status::Base);
    assert_eq!(
        current.counts,
        Counts {
            success: 0,
            failed: 2
        }
    );
    assert_eq!(current.installed(image.version()), None);
    assert_eq!(
        Counts::decode([128, 0, 127, 1]).increment(true),
        [128, 0, 127, 1]
    );
}
