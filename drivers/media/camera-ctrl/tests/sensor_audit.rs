//! Sensor workers, repeated starts and SPI chip-select continuity over
//! production controllers. Sweep removal over each stack.
mod common;
#[path = "common/lens.rs"]
mod optics;
use camera_ctrl::vl53l8::{Controller as Reader, Fields, Grid, Layout};
use camera_ctrl::{
    Addressing, Buffers, Bus, Chip, Command, Config, Controller, Error, Result, Sensor, Width,
    sensor::{Controls, Defects, ResetTiming},
};
use camera_ctrl::{
    actuator::sem1215::{APP_BYTES, Application, Payload},
    lc898128::{Axes, Command as Ois, Entry, Mode},
};
use camera_ctrl_model::lens::{Chip as Lens, LensModel};
use camera_ctrl_model::vl53l8::{Model as RangeModel, ModelConfig as RangeConfig, Report};
use camera_ctrl_model::{
    CameraModel, ModelConfig,
    sensor::{ModelConfig as Options, SensorModel},
};
use common::{ADDRESS, cci_config, imx_setup, imx_table, paired, request, setup, table};
use exynos_usi::{
    Config as UsiConfig, Controller as Usi, Protocol,
    regs::{HSI2C, SPI},
};
use exynos_usi_model::{ModelConfig as UsiOptions, UsiModel};
use hw::{
    RegMap,
    time::{ms, us},
};
use i2c::Addr;
use probe::{Faulty, Removal, audit};
use qcom_cci::{Controller as Cci, Master::M0, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as CciOptions};
use sim::{DMA_BASE, Device, Sim};

const RESET: ResetTiming = ResetTiming {
    registers: us(153),
    stream: us(2543),
};

async fn capture<D: Device, B: Bus<Addr>>(
    sim: &Sim<D>,
    b: &mut B,
    chip: Chip,
    mut edge: impl FnMut(),
) -> Result<Sensor> {
    let mut sensor = Sensor::new(ADDRESS, chip)?;
    if matches!(chip, Chip::Imx858 | Chip::Imx858Linear | Chip::S5kgnk) {
        sensor.after_reset(sim.now(), RESET)?;
    }
    sensor.start(b, sim).await?;
    if chip == Chip::Imx858 {
        let regs = imx_table(true);
        sensor
            .configure(b, sim, imx_setup(&regs, paired(1232, 320)))
            .await?;
        sensor.stream_on(b, sim).await?;
        sensor
            .wait_frame(b, sim, None, hw::Bound::new(ms(1), us(25)))
            .await?;
        sensor.update(b, sim, 1, paired(936, 56)).await?;
        sensor.verify_imx858(b, sim).await?;
        let table = common::delta(false);
        let mut change = sensor.seamless(common::switch(&table, false))?;
        change.extend(b, sim, 2).await?;
        edge();
        change.switch(b, sim, 3).await?;
        edge();
        change.complete(b, sim, 4).await?;
        return Ok(sensor);
    }
    let regs = table(chip);
    sensor.configure(b, sim, setup(chip, &regs)).await?;
    sensor.stream_on(b, sim).await?;
    sensor
        .update(
            b,
            sim,
            1,
            Controls {
                exposure: 832,
                ..request()
            },
        )
        .await?;
    edge();
    Ok(sensor)
}

fn check<D: Device>(sim: &Sim<D>, map: RegMap, plan: &Removal, k: u64, result: Result<()>) -> u64 {
    if k == u64::MAX {
        result.unwrap();
        let trace = sim.records();
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

fn cci(k: u64) -> u64 {
    let chip = Chip::Ov02b10;
    let mut dev = CciModel::new(CciOptions::default());
    dev.bus_mut(M0)
        .attach(ADDRESS, SensorModel::new(Options::new(chip)));
    let s = Sim::new(dev, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let host_error = |e: qcom_cci::Error| {
        assert_eq!(e, qcom_cci::Error::Gone);
        Error::Gone
    };
    let r = s
        .run_within(ms(500), async {
            let mut host = Cci::new(regs, cci_config()).map_err(host_error)?;
            host.start(&s).await.map_err(host_error)?;
            let mut bus = host.port(M0);
            let mut sensor = capture(&s, &mut bus, chip, || {}).await?;
            sensor
                .update_batch(&mut bus, &s, 2, request(), None)
                .await?;
            sensor.stop(&mut bus, &s).await?;
            host.stop(&s).await.map_err(host_error)
        })
        .expect("stuck CCI port");
    check(&s, CCI, &plan, k, r)
}

const CLIENT: spi::Client = spi::Client {
    cs: 0,
    mode: spi::Mode::Mode3,
    max_hz: 3_000_000,
};
const CONTROL: UsiConfig = UsiConfig::zumapro(
    Protocol::I2c {
        hz: 950_000,
        reset_before: true,
    },
    200_000_000,
);
const RANGING: UsiConfig = UsiConfig::zumapro(
    Protocol::Spi {
        cs: CLIENT.cs,
        feedback: 1,
        setup: us(1),
    },
    CLIENT.max_hz * 4,
);
const N: usize = 175;

async fn exchange<B: Bus<spi::Client>>(s: &Sim<UsiModel>, b: &mut B) -> Result<()> {
    let mut c = Controller::new(Config::new(CLIENT, Width::U16, Width::U8))?;
    c.start(b, s).await?;
    let mut response = [0; N];
    let payload: [u8; N] = core::array::from_fn(|i| (!i) as u8);
    let addressing = Addressing::Linear;
    let offset = 0x27fc;
    let ops = [
        Command::WriteBatch {
            offset,
            bytes: &payload,
            addressing,
        },
        Command::ReadBatch {
            offset,
            len: N,
            addressing,
        },
    ];
    c.execute(
        b,
        s,
        &ops,
        Buffers {
            output: &mut response,
            scratch: &mut [0; N + 2],
        },
    )
    .await?;
    assert_eq!(response, payload);
    c.stop(b, s).await?;
    s.with_device(|dev, _| {
        let log = &dev.spi.messages;
        assert_eq!(log.len(), 2);
        assert_eq!(log[0].1.len(), N + 2);
        assert_eq!(&log[0].1[..2], &[0xa7, 0xfc]);
        assert_eq!(&log[1].1[..2], &[0x27, 0xfc]);
        assert_eq!(log[1].1[2..], [0; N]);
    });
    Ok(())
}
fn compact() -> Layout {
    Layout::new(Grid::Four, 1, Fields::NONE).unwrap()
}

async fn read_range(s: &Sim<UsiModel>, b: &mut impl Bus<spi::Client>) -> Result<()> {
    let mut reader = Reader::new(CLIENT, 64, compact())?;
    reader.start(b, s).await?;
    let mut buf = [0; 128];
    let frame = reader
        .read(b, s, hw::Bound::new(ms(1), us(5)), &mut buf)
        .await?;
    assert_eq!(frame.hit(2, 0).unwrap().distance_q2, 753);
    assert_eq!(frame.temperature(), -4);
    reader.stop(b, s).await?;
    s.with_device(|dev, _| {
        let target = dev.spi.target::<RangeModel>(CLIENT.cs).unwrap();
        assert_eq!(target.page(), 2);
        assert_eq!(target.violations(), 0);
    });
    Ok(())
}
#[derive(Clone, Copy)]
enum Endpoint {
    Sensor(Chip),
    Range,
    Registers,
}

fn usi(k: u64, endpoint: Endpoint) -> u64 {
    let (cfg, map) = match endpoint {
        Endpoint::Sensor(_) => (CONTROL, HSI2C),
        _ => (RANGING, SPI),
    };
    let mut dev = UsiModel::new(UsiOptions {
        protocol: cfg.protocol,
    });
    if let Endpoint::Sensor(chip) = endpoint {
        dev.i2c
            .attach(ADDRESS, SensorModel::new(Options::new(chip)));
    } else if matches!(endpoint, Endpoint::Range) {
        let mut target = RangeModel::new(RangeConfig::default());
        let mut sample = Report::new(compact(), 9, 0x182);
        sample.zones[2].count = 1;
        sample.zones[2].echoes[0].distance = 753;
        sample.temperature = -4;
        target.publish(sample.encode());
        dev.spi = spi_model::TargetBus::default().with(CLIENT.cs, target);
    } else {
        dev.spi = spi_model::TargetBus::default()
            .with(CLIENT.cs, CameraModel::new(ModelConfig::default()));
    }
    let s = Sim::new(dev, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let host_error = |e: exynos_usi::Error| {
        assert_eq!(e, exynos_usi::Error::Gone);
        Error::Gone
    };
    let r = s
        .run_within(ms(500), async {
            let mut host = Usi::new(regs, cfg).map_err(host_error)?;
            host.start(&s).await.map_err(host_error)?;
            match endpoint {
                Endpoint::Range => read_range(&s, &mut host).await?,
                Endpoint::Registers => exchange(&s, &mut host).await?,
                Endpoint::Sensor(chip) => {
                    let released = s.now();
                    s.with_device(|m, _| {
                        m.i2c.target_mut::<SensorModel>(ADDRESS).unwrap().inject(
                            camera_ctrl_model::sensor::Fault::Reset {
                                registers: released + RESET.registers,
                                stream: released + RESET.stream,
                            },
                        );
                    });
                    let mut sensor = capture(&s, &mut host, chip, || {
                        s.with_device(|m, _| {
                            let sensor = m.i2c.target_mut::<SensorModel>(ADDRESS).unwrap();
                            sensor.frame().unwrap();
                            assert_eq!(sensor.violation(), None);
                        });
                    })
                    .await?;
                    sensor.stop(&mut host, &s).await?;
                }
            }
            host.stop(&s);
            Ok(())
        })
        .expect("stuck USI port");
    check(&s, map, &plan, k, r)
}

const STABILIZE: &[Ois] = &[
    Ois::Center(Axes::Both),
    Ois::Mode(Mode::Movie),
    Ois::Enable {
        retain: false,
        drift: false,
    },
];

fn lenses(k: u64) -> u64 {
    let mut dev = UsiModel::new(UsiOptions {
        protocol: CONTROL.protocol,
    });
    dev.i2c.attach(optics::AF, optics::model(Lens::Sem1215s));
    dev.i2c.attach(optics::DSP, optics::model(Lens::Lc898128));
    let sim = Sim::new(dev, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &plan);
    let host_error = |e: exynos_usi::Error| {
        assert_eq!(e, exynos_usi::Error::Gone);
        Error::Gone
    };
    let result = sim
        .run_within(ms(200), async {
            let mut b = Usi::new(regs, CONTROL).map_err(host_error)?;
            b.start(&sim).await.map_err(host_error)?;
            let mut drive = optics::drive();
            let mut ois = optics::stabilizer();
            drive.start(&mut b, &sim, 230).await?;
            let info = ois.start(&mut b, &sim, Entry::Booted).await?;
            assert_eq!((info.version, info.actuator), (14, 23));
            drive.set(&mut b, &sim, 311).await?;
            ois.apply(&mut b, &sim, STABILIZE).await?;
            ois.stop(&mut b, &sim).await?;
            drive.stop(&mut b, &sim).await?;
            b.stop(&sim);
            Ok(())
        })
        .expect("stuck lens adapter");
    if k == u64::MAX {
        sim.with_device(|dev, _| {
            let af = dev.i2c.target_mut::<LensModel>(optics::AF).unwrap();
            assert_eq!(af.positions(), &[311, 250]);
            assert_eq!(af.violations(), 0);
            let dsp = dev.i2c.target_mut::<LensModel>(optics::DSP).unwrap();
            assert_eq!(dsp.violations(), 0);
            assert_eq!(dsp.commands().last(), Some(&(0xf019, 1)));
        });
    }
    check(&sim, HSI2C, &plan, k, result)
}

fn paths(mut visit: impl FnMut(&str, &dyn Fn(u64) -> u64)) {
    visit("OV02B10 over CCI", &cci);
    visit("IMX858 over HSI2C", &|k| {
        usi(k, Endpoint::Sensor(Chip::Imx858))
    });
    visit("IMX858 linear over HSI2C", &|k| {
        usi(k, Endpoint::Sensor(Chip::Imx858Linear))
    });
    visit("S5KGNK over HSI2C", &|k| {
        usi(k, Endpoint::Sensor(Chip::S5kgnk))
    });
    visit("Focus and OIS over HSI2C", &lenses);
    visit("Mode 3 over USI SPI", &|k| usi(k, Endpoint::Registers));
    visit("VL53L8 over USI SPI", &|k| usi(k, Endpoint::Range));
}
#[test]
fn production_controllers() {
    paths(|_, run| assert!(run(u64::MAX) > 100));
}
#[test]
fn surprise_removal_over_cci_usi() {
    paths(|name, run| {
        let n = run(u64::MAX);
        eprintln!("{name} removal sweep over {n} accesses");
        for k in 0..=n {
            run(k);
        }
    });
}
#[test]
fn workers_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    let h = NopHal::new();
    let mut reader = Reader::new(CLIENT, 64, compact()).unwrap();
    let mut usi = Usi::new(ZeroMmio, RANGING).unwrap();
    let ranging = [
        measured(reader.start(&mut usi, &h)),
        measured(reader.read(&mut usi, &h, hw::Bound::new(ms(1), us(5)), &mut [0; 128])),
        measured(reader.stop(&mut usi, &h)),
    ];
    eprintln!("range USI SPI future sizes {ranging:?}");
    assert!(ranging.iter().all(|n| *n < 4096));
    let chip = Chip::Imx471;
    let mut sensor = Sensor::new(ADDRESS, chip).unwrap();
    let table = table(chip);
    let mut host = Cci::new(ZeroMmio, cci_config()).unwrap();
    let b = &mut host.port(M0);
    let sizes = [
        measured(sensor.start(b, &h)),
        measured(sensor.defects(b, &h, &mut Defects::new())),
        measured(sensor.configure(b, &h, setup(chip, &table))),
        measured(sensor.stream_on(b, &h)),
        measured(sensor.update(b, &h, 45, request())),
        measured(sensor.stream_off(b, &h)),
        measured(sensor.stop(b, &h)),
        measured(sensor.wait_frame(b, &h, Some(0), hw::Bound::new(ms(1), us(1)))),
        measured(sensor.verify_imx858(b, &h)),
        measured(sensor.configure(b, &h, imx_setup(&table, paired(64, 8)))),
        measured(sensor.update(b, &h, 9, paired(64, 8))),
        measured(sensor.update_batch(b, &h, 47, request(), None)),
    ];
    eprintln!("sensor CCI future sizes {sizes:?}");
    let (sim, mut bus, mut active) = common::world(Chip::Imx858);
    let initial = common::imx_table(false);
    sim.run(active.start(&mut bus, &sim)).unwrap();
    sim.run(active.configure(&mut bus, &sim, imx_setup(&initial, request().into())))
        .unwrap();
    sim.run(active.stream_on(&mut bus, &sim)).unwrap();
    let delta = common::delta(true);
    let mut change = active.seamless(common::switch(&delta, true)).unwrap();
    let live = [
        measured(change.extend(b, &h, 1)),
        measured(change.switch(b, &h, 2)),
        measured(change.complete(b, &h, 3)),
    ];
    eprintln!("seamless CCI future sizes {live:?}");
    assert!(live.iter().all(|n| *n < 4096));
    let mut drive = optics::drive();
    let mut ois = optics::stabilizer();
    let bytes = vec![1; APP_BYTES];
    let app = Application::parse(&bytes).unwrap();
    let lens = [
        measured(drive.start(b, &h, 250)),
        measured(drive.set(b, &h, 350)),
        measured(drive.stop(b, &h)),
        measured(drive.sem1215_service().unwrap().install(
            b,
            &h,
            app,
            Payload::Bytes32,
            &mut [0; 34],
        )),
        measured(ois.start(b, &h, Entry::Wake)),
        measured(ois.apply(b, &h, STABILIZE)),
        measured(ois.stop(b, &h)),
    ];
    eprintln!("optics CCI future sizes {lens:?}");
    assert!(lens.iter().all(|n| *n < 4096));
    assert!(sizes.iter().all(|n| *n < 4096));
}

#[test]
fn sem_application_with_real_controller_fifos() {
    use camera_ctrl::actuator::sem1215::Outcome;
    use i2c_model::TargetBus;

    fn verify(bus: &mut TargetBus, bytes: &[u8]) {
        let target = bus.target_mut::<LensModel>(optics::AF).unwrap();
        assert_eq!(target.application(), bytes);
        assert_eq!(target.violations(), 0);
        assert_eq!(
            target
                .messages()
                .iter()
                .filter(|entry| **entry == (0x1100, 256))
                .count(),
            128
        );
    }
    let bytes: Vec<u8> = (0..APP_BYTES).map(|i| i.wrapping_mul(31) as u8).collect();
    let app = Application::parse(&bytes).unwrap();
    let mut scratch = [0; 258];
    let installed = Ok(Outcome::Installed {
        previous: 0x0123_4567,
    });
    let mut dev = CciModel::new(CciOptions::default());
    dev.bus_mut(M0)
        .attach(optics::AF, optics::model(Lens::Sem1215s));
    let sim = Sim::new(dev, DMA_BASE);
    let mut cci = Cci::new(sim.mmio(), cci_config()).unwrap();
    sim.run(cci.start(&sim)).unwrap();
    let result = sim.run_within(
        ms(6000),
        optics::drive().sem1215_service().unwrap().install(
            &mut cci.port(M0),
            &sim,
            app,
            Payload::Bytes256,
            &mut scratch,
        ),
    );
    assert_eq!(result, Some(installed));
    sim.run(cci.stop(&sim)).unwrap();
    sim.with_device(|dev, _| verify(dev.bus_mut(M0), &bytes));
    assert_eq!(audit::fences(&sim.records(), CCI).count(), 0);
    assert_eq!(audit::sync(&sim.records(), CCI).count(), 0);

    let mut dev = UsiModel::new(UsiOptions {
        protocol: CONTROL.protocol,
    });
    dev.i2c.attach(optics::AF, optics::model(Lens::Sem1215s));
    let sim = Sim::new(dev, DMA_BASE);
    let mut usi = Usi::new(sim.mmio(), CONTROL).unwrap();
    sim.run(usi.start(&sim)).unwrap();
    let result = sim.run_within(
        ms(6000),
        optics::drive().sem1215_service().unwrap().install(
            &mut usi,
            &sim,
            app,
            Payload::Bytes256,
            &mut scratch,
        ),
    );
    assert_eq!(result, Some(installed));
    usi.stop(&sim);
    sim.with_device(|dev, _| verify(&mut dev.i2c, &bytes));
    assert_eq!(audit::fences(&sim.records(), HSI2C).count(), 0);
    assert_eq!(audit::sync(&sim.records(), HSI2C).count(), 0);
}
