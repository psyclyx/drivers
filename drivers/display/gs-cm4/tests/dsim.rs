//! Drive both resolutions through the four-window Samsung host.
use dsi_model::CHANNEL;
use exynos_dsim::{Clock, Config as HostConfig, Instance, Mode as HostMode};
use exynos_dsim_model::{Host, bind};
use gs_cm4::{
    Config, Controller, Idle, Insertion, LaneRate, Mode, Resolution, Revision, Scan, Settings,
    State, Te,
};
use gs_cm4_model::Glass;
use sim::{DMA_BASE, Sim};
fn transport(mode: Mode) -> HostMode {
    HostMode {
        te_idle_us: Mode::IDLE_US,
        te_variation: Mode::VARIATION,
        ..HostMode::new(mode.link(CHANNEL))
    }
}
fn clock(profile: LaneRate) -> Clock {
    Clock::calculate(24_576_000, profile as u16, 20).unwrap()
}
#[test]
fn link_reconfiguration() {
    let s = Sim::new(Host::new(Glass::bus(CHANNEL)), DMA_BASE);
    let mut settings = Settings::new(Mode {
        resolution: Resolution::Wqhd,
        scan: Scan::Variable(Te::Hz240),
    });
    let mut host = bind(
        s.mmio(),
        HostConfig::new(
            Instance::Primary,
            transport(settings.mode),
            clock(LaneRate::Standard),
        ),
    )
    .unwrap();
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Evt1)).unwrap();
    panel.prepared(&s);
    s.run(async {
        host.configure(&s).await.unwrap();
        host.start(&s).await.unwrap();
        let id = panel.identify(&mut host, &s).await.unwrap();
        assert_eq!(id.revision(), Revision::Mp);
        panel.enable(&mut host, &s, settings).await.unwrap();
        assert_eq!(host.timing().threshold, 432);
        assert_eq!(panel.check(&mut host, &s).await, Ok(0x9c));
        assert_eq!(panel.id(&mut host, &s).await, Ok([3, 5, 7, 11, 13]));
        let epoch = s.now();
        let irq = host.irq_handle();
        let mut previous = None;
        let mut pulses = 0;
        settings = settings.with_refresh(gs_cm4::Rate::Hz80, false).unwrap();
        settings.brightness = 12;
        panel
            .update_on_te(&mut host, &s, settings, || {
                let now = s.now();
                let latest = s.with_device(|m, _| {
                    m.link
                        .bus
                        .target::<Glass>(CHANNEL)
                        .unwrap()
                        .latest_te(epoch, now)
                });
                if latest != previous {
                    s.with_device(|m, _| m.raise(exynos_dsim::regs::RX_TE));
                    assert!(irq.take_irq().unwrap().te);
                    pulses += 1;
                    previous = latest;
                }
                Ok(previous)
            })
            .await
            .unwrap();
        assert!(pulses >= 2);
        s.with_device(|m, _| {
            let target = m.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert_eq!(target.panel.brightness, 176);
            assert_eq!(target.param(0x60, 0), Some([4].as_slice()));
            assert_eq!(target.param(0xbd, 0x10), Some([0].as_slice()));
        });
        let region = Resolution::Wqhd
            .damage(fb::Rect::new(75, 500, 30, 30))
            .unwrap();
        panel.window(&mut host, &s, region).await.unwrap();
        host.window(region.width() as u16, region.height() as u16)
            .unwrap();
        s.with_device(|d, _| {
            let target = d.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert_eq!(target.panel.pages, Some([462, 545]));
            assert_eq!(target.panel.columns, Some([0, 1279]));
        });
        settings.mode.resolution = Resolution::Fhd;
        settings.mode.scan = Scan::Variable(Te::Hz120);
        host.mode_set(transport(settings.mode)).unwrap();
        panel.update(&mut host, &s, settings).await.unwrap();
        assert_eq!(host.timing().threshold, 320);
        s.with_device(|d, _| {
            let target = d.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert_eq!(target.panel.pages, Some([0, 2141]));
            assert_eq!(target.panel.columns, Some([0, 959]));
        });
        panel.pre_ffc(&mut host, &s).await.unwrap();
        host.reclock(&s, clock(LaneRate::Alternate)).await.unwrap();
        panel
            .post_ffc(&mut host, &s, LaneRate::Alternate)
            .await
            .unwrap();
        panel.blank(&mut host, &s).await.unwrap();
        host.suspend(&s).await.unwrap();
        host.resume(&s).await.unwrap();
        panel.unblank(&mut host, &s, settings).await.unwrap();
        assert_eq!(panel.lane_rate(), LaneRate::Alternate);
        settings.mode.scan = Scan::LowPower;
        settings.features.insertion = Insertion::Auto(Idle::Hz1);
        host.mode_set(transport(settings.mode)).unwrap();
        panel.update(&mut host, &s, settings).await.unwrap();
        assert_eq!(panel.state(), State::Ambient);
        host.suspend(&s).await.unwrap();
        host.resume(&s).await.unwrap();
        let mut active = settings;
        active.mode.scan = Scan::Variable(Te::Hz240);
        active.features.insertion = Insertion::Off;
        host.mode_set(transport(active.mode)).unwrap();
        let start = s.now();
        panel.update(&mut host, &s, active).await.unwrap();
        assert!(s.now().since(start) >= hw::time::us(108_002));
        assert_eq!(panel.state(), State::Running);
        s.with_device(|m, _| {
            let panel = m.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert!(panel.panel.display && !panel.blank && !panel.unlocked);
            assert_eq!(panel.panel.control, 0x20);
            assert_eq!(panel.param(0xb9, 0), Some([0x61].as_slice()));
        });
        host.mode_set(transport(settings.mode)).unwrap();
        panel.update(&mut host, &s, settings).await.unwrap();
        panel.disable(&mut host, &s).await.unwrap();
        host.stop(&s).await.unwrap();
    });
    s.with_device(|m, _| {
        let dev = m.link.bus.target::<Glass>(CHANNEL).unwrap();
        assert!(dev.panel.sleeping && !dev.panel.display && !dev.unlocked);
        assert_eq!(dev.param(0xc5, 0x36), Some([0x11].as_slice()));
        let pps = dev.panel.pps.unwrap();
        assert_eq!(&pps[6..10], &[8, 0x5e, 3, 0xc0]);
        let mut unlocked = false;
        for r in &m.link.bus.log {
            match r.data.as_slice() {
                [0xf0, 0x5a, 0x5a] => {
                    assert!(!unlocked);
                    unlocked = true;
                }
                [0xf0, 0xa5, 0xa5] => {
                    assert!(unlocked);
                    unlocked = false;
                }
                [0xb0, ..] => assert!(unlocked),
                _ => {}
            }
        }
        assert!(!unlocked);
    });
}

#[test]
fn acpm_thermistor_to_dsim_temperature_gain() {
    use gs_acpm_model::{CONFIG, Firmware};
    use gs_cm4::{Rate, ThermalEvent as Event, ThermalOutcome as Outcome};
    use hw::{Kind, time::s};
    use i2c_acpm::{Config as AdapterConfig, Controller as Adapter};
    use i2c_acpm_model::Speedy;
    use s2mpg14::{
        Chip::S2mpg15,
        bank::METER,
        ntc::{Frequency, Thermistors, Thermometer},
    };
    use s2mpg14_model::{bank, bus, config};
    use thermal::{Connection, Curve};

    let mut peer = Firmware::new(Speedy::default().with(0, bus(S2mpg15)));
    peer.add(3, gs_acpm::Kind::Queue, 8, 4, true);
    let h = Sim::new(peer, DMA_BASE);
    let mut ipc = gs_acpm_model::bind(h.mmio(), CONFIG).unwrap();
    ipc.start(&h).unwrap();
    let mut ch = ipc.channel::<4, _>(3, &h).unwrap();
    let mut serial = Adapter::new(&mut ch, AdapterConfig { channel: 0 }).unwrap();
    let mut pmic = s2mpg14::Controller::new(config(S2mpg15));
    h.run(pmic.start(&mut serial, &h)).unwrap();
    h.run(pmic.configure_ntc(
        &mut serial,
        &h,
        Thermistors {
            enabled: 0x80,
            rate: Frequency::Hz10,
            coefficients: [0x22; 8],
        },
    ))
    .unwrap();
    let mut sensor = Thermometer {
        pmic: &pmic,
        index: 7,
        curve: Curve::new(&[(4095, -18_000), (2048, 35_500), (512, 76_500)]).unwrap(),
    };
    let sample = |code: u16| {
        h.with_device(|m, _| {
            let peripheral = m.service.buses.get_mut(&0).unwrap();
            bank(peripheral, METER).reg[0xe2..=0xe3].copy_from_slice(&code.to_le_bytes());
        });
    };
    let requests = || h.with_device(|m, _| m.service.commands.len());

    // The DSIM model responds synchronously to MMIO. The ACPM clock
    // advances the firmware mailbox and NTC conversions.
    let link = Sim::new(Host::new(Glass::bus(CHANNEL)), DMA_BASE);
    let settings = Settings::new(Mode {
        resolution: Resolution::Fhd,
        scan: Scan::Variable(Te::Hz120),
    });
    let mut host = bind(
        link.mmio(),
        HostConfig::new(
            Instance::Primary,
            transport(settings.mode),
            clock(LaneRate::Standard),
        ),
    )
    .unwrap();
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Latest)).unwrap();
    panel.prepared(&h);
    h.run(host.configure(&h)).unwrap();
    h.run(host.start(&h)).unwrap();
    h.run(panel.enable(&mut host, &h, settings)).unwrap();
    let code = || {
        link.with_device(|m, _| {
            let target = m.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert!(!target.unlocked);
            target.param(0x67, 3).map(|v| v[0])
        })
    };

    let mut service = |event| {
        h.run(panel.service_temperature(
            &mut host,
            &h,
            Connection {
                provider: &mut sensor,
                bus: &mut serial,
            },
            event,
        ))
        .unwrap()
    };
    let mark = requests();
    h.advance(s(30));
    assert_eq!(service(Event::Active), Outcome::Pending);
    assert_eq!(requests(), mark);
    assert_eq!(
        service(Event::Commit(Rate::Hz120)),
        Outcome::Measured {
            milli_c: 35_500,
            code: 26,
            changed: true
        }
    );
    assert_eq!(code(), Some(26));
    assert!(requests() >= mark + 2);

    // An invalid fresh conversion leaves the known DDIC value untouched.
    h.advance(s(30));
    sample(0);
    assert_eq!(
        service(Event::SelfRefresh),
        Outcome::Unavailable(Kind::Device)
    );
    assert_eq!(code(), Some(26));
    h.advance(s(30));
    sample(512);
    assert_eq!(
        service(Event::SelfRefresh),
        Outcome::Measured {
            milli_c: 76_500,
            code: 49,
            changed: true
        }
    );
    assert_eq!(code(), Some(49));
    h.run(panel.disable(&mut host, &h)).unwrap();
    h.run(host.stop(&h)).unwrap();
    h.run(pmic.stop(&mut serial, &h)).unwrap();
    ipc.stop(&h).unwrap();
}
