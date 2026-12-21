//! HALO startup, effect playback, GPIO, power and ASP regression tests.
mod common;
use cirrus_dsp::{Algorithm, Coefficients, Space, Transport};
use cirrus_dsp_model::image::Tuning;
use common::{Files, config, inject, input, reg, set, setup};
use cs40l26::{
    Boot, Calibration, Controller, Edge, Effect, Error, Event, Fault, I2cPort, Invalid, Sine,
    State, Unsupported, Wait, Wave,
    asp::{Audio, Parameter, Path, Stream},
    ctrl::Control,
    irq, regs, wave,
    wire::{self, CALIBRATION, Pm},
};
use cs40l26_model::{
    CLIENT, Fault as Inject, ModelConfig, STREAM, bus,
    image::{A2H, BUZZ, DVL, EXT, MAP, MBOX, PM, ROOT, VIBE, x},
};
use hw::{
    Bound,
    time::{ms, us},
};

const FX: Effect = Effect {
    wave: Wave::Rom(4),
    duration_ms: 50,
    inverted: true,
};
const SINE: Sine = Sine {
    period_ms: 6,
    level: 128,
    duration_ms: 97,
};
const SHORT: Bound = Bound::new(us(100), us(10));
const B2: ModelConfig = ModelConfig {
    device: 0x0040_a270,
    revision: 0xb2,
};

#[test]
fn part_and_startup() {
    for (id, rev) in [
        (0x0040_a260, 0xa1),
        (0x0040_a260, 0xb0),
        (0x0040_a270, 0xa1),
        (0x0040_a270, 0xb0),
        (0x0040_a270, 0xb1),
        (0x0040_a270, 0xb2),
    ] {
        let (s, mut io, mut c) = setup(ModelConfig {
            device: id,
            revision: rev,
        });
        let part = s.run(c.start(&mut io, &s)).unwrap();
        assert_eq!(part.device, id);
        assert_eq!(part.revision as u32, rev);
        assert_eq!(reg(&s, part.rom().events), 511);
        assert_eq!(reg(&s, part.rom().events.at(1, 4)), 511);
        assert_eq!(reg(&s, regs::TST_DAC_MSM_CONFIG), 1 << 28);
        assert_eq!(s.run(c.power_state(&mut io, &s)), Ok(Pm::Standby));
        assert!(matches!(
            s.run(c.play(&mut io, &s, FX)),
            Err(Error::Invalid(Invalid::State))
        ));
    }
    let (s, mut io, mut c) = setup(ModelConfig {
        device: 1,
        revision: 2,
    });
    assert_eq!(
        s.run(c.start(&mut io, &s)),
        Err(Error::Unsupported(Unsupported::Chip(258)))
    );
    s.with_device(|d, _| assert_eq!(d.device.mem.writes, []));
    let mut cfg = config();
    cfg.limits.boost_uv = 25;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Limits))
    ));
}
#[test]
fn boot_limits_and_pseq() {
    let mut files = Files::app();
    let (s, mut io, c) = files.run();
    assert_eq!(c.firmware().unwrap().id, ROOT.id);
    assert_eq!(c.state(), State::Ready);
    assert_eq!(s.run(c.power_state(&mut io, &s)), Ok(Pm::Standby));
    for (r, v) in [
        (regs::VBST_CTL_1, 105),
        (regs::VBST_CTL_2, 5),
        (regs::BST_IPK_CTL, 16),
        (regs::DIGPWM_CONFIG2, 26 << 12),
        (regs::GLOBAL_ENABLES, 0),
        (regs::BST_DCM_CTL, 0),
        (regs::BLOCK_ENABLES2, 0x3000),
        (regs::ALIVE_DCIN_WD, 0xd89),
        (x(VIBE, 2), 1),
        (x(VIBE, 6), 1),
        (x(ROOT, 1), 1),
        (x(PM, 8), 3276),
        (x(PM, 10), 8192),
        (x(PM, 16), 0x0005_0074),
        (x(PM, 17), 0x0004_1133),
    ] {
        assert_eq!(reg(&s, r), v, "reg={r:?}");
    }
    assert_eq!(reg(&s, regs::VPBR_CONFIG) >> 24, 0xa5);
    assert_eq!(reg(&s, regs::VPBR_CONFIG) & 255, 11);
    assert_eq!(
        reg(&s, regs::IRQ1_MASK_1) & (irq::PROTECTION | irq::MAILBOX | irq::WATCHDOG),
        0
    );
    s.with_device(|d, _| {
        assert!(!d.device.unlocked());
        assert_eq!(d.device.violations, 0);
    });
}
#[test]
fn use_rom_metadata() {
    let mut files = Files::app();
    let (s, mut io, mut c) = setup(ModelConfig::default());
    let mut fw = input(&files.bytes);
    fw.boot = Boot::Rom;
    s.with_device(|d, _| d.device.resident(fw.firmware));
    s.run(c.start(&mut io, &s)).unwrap();
    s.run(c.boot(&mut io, &s, fw, &mut files.algorithms, &mut [0; 512]))
        .unwrap();
    assert_eq!(reg(&s, x(ROOT, 1)), 0);
    s.with_device(|d, _| {
        assert!(
            !d.device
                .mem
                .writes
                .iter()
                .any(|(r, _)| *r == regs::DSP1_CCM_CORE_CONTROL)
        );
    });
}
#[test]
fn boot_faults_are_bounded() {
    for (fault, bad) in [
        (Inject::Short, Some(Error::Device(Fault::Short))),
        (
            Inject::Drop(regs::DIGPWM_CONFIG2),
            Some(Error::Device(Fault::Readback(regs::DIGPWM_CONFIG2.offset))),
        ),
        (Inject::Lock, None),
        (Inject::Standby, None),
        (Inject::Command(0x0200_0003), None),
    ] {
        let mut files = Files::app();
        let (s, mut io, mut c) = setup(ModelConfig::default());
        s.run(c.start(&mut io, &s)).unwrap();
        inject(&s, fault);
        let e = s
            .run_within(
                ms(500),
                c.boot(
                    &mut io,
                    &s,
                    input(&files.bytes),
                    &mut files.algorithms,
                    &mut [0; 512],
                ),
            )
            .expect("hung")
            .unwrap_err();
        if let Some(bad) = bad {
            assert_eq!(e, bad);
        } else {
            assert!(matches!(e, Error::Timeout { .. }), "{e:?}");
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(reg(&s, regs::GLOBAL_ENABLES), 0);
        s.with_device(|d, _| assert!(!d.device.unlocked()));
    }
    let (s, mut io, mut c) = setup(ModelConfig::default());
    inject(&s, Inject::Boot);
    assert!(matches!(
        s.run(c.start(&mut io, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Boot,
            ..
        })
    ));
}
#[test]
fn bound_and_version_checks() {
    let mut files = Files::app();
    let (s, mut io, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut io, &s)).unwrap();
    assert_eq!(
        s.run(c.boot(
            &mut io,
            &s,
            input(&files.bytes),
            &mut files.algorithms,
            &mut [0; 60]
        )),
        Err(Error::Invalid(Invalid::Space))
    );
    let mut files = Files::new(Algorithm { id: 0x1234, ..ROOT });
    let (s, mut io, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut io, &s)).unwrap();
    assert_eq!(
        s.run(c.boot(
            &mut io,
            &s,
            input(&files.bytes),
            &mut files.algorithms,
            &mut [0; 512]
        )),
        Err(Error::Unsupported(Unsupported::Firmware(0x1234)))
    );
    assert_eq!(reg(&s, regs::DSP1_CCM_CORE_CONTROL), 0x80);
}
#[test]
fn effects_and_gain() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    for wave in [Wave::Buzz(0), Wave::Rom(39), Wave::Ram(4), Wave::Open(0)] {
        assert_eq!(
            s.run(c.play(&mut io, &s, Effect { wave, ..FX })),
            Err(Error::Invalid(Invalid::Effect))
        );
    }
    for slot in 0..5 {
        let wave = s.run(c.sine(&mut io, &s, slot, SINE)).unwrap();
        assert_eq!(wave, Wave::Buzz(slot));
        let off = usize::from(slot) * 3;
        assert_eq!([0, 1, 2].map(|i| reg(&s, x(BUZZ, off + i))), [25, 166, 128]);
    }
    assert!(s.run(c.sine(&mut io, &s, 5, SINE)).is_err());
    for wave in [Wave::Rom(38), Wave::Ram(3), Wave::Buzz(4)] {
        s.run(c.play(&mut io, &s, Effect { wave, ..FX })).unwrap();
        assert_eq!(c.playing(), Some(wave));
        assert_eq!(
            s.run(c.suspend(&mut io, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(reg(&s, x(VIBE, 0)), 50);
        assert_eq!(reg(&s, x(EXT, 0)), 1);
        s.run(c.gain(&mut io, &s, 50)).unwrap();
        assert_eq!(reg(&s, x(EXT, 1)), 24);
        assert!(s.run(c.gain(&mut io, &s, 101)).is_err());
        s.run(c.stop(&mut io, &s)).unwrap();
        assert_eq!(c.state(), State::Stopping);
        let mut events = Vec::new();
        s.run(c.wait(&mut io, &s, SHORT, |e| events.push(e)))
            .unwrap();
        assert_eq!(events, [Event::Triggered, Event::Complete]);
        assert_eq!(c.state(), State::Ready);
    }
}
#[test]
fn event_queue_and_fault_release() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    assert_eq!(s.run(c.service_irq(&mut io, &s)), Ok(None));
    for _ in 0..5 {
        s.run(c.play(&mut io, &s, FX)).unwrap();
        inject(&s, Inject::Event(0x0100_0000));
        let started = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
        assert_eq!(started.event, Some(Event::Triggered));
        assert!(started.more);
        let done = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
        assert_eq!(done.event, Some(Event::Complete));
        assert!(!done.more);
        assert_eq!(c.state(), State::Ready);
    }
    inject(
        &s,
        Inject::Irq(irq::PROTECTION | irq::WAKE_ANY, irq::VP | irq::VBST),
    );
    set(&s, regs::VPBR_STATUS, 11);
    set(&s, regs::VBBR_STATUS, 9);
    set(&s, regs::PWRMGT_STS, 0x210);
    assert!(s.irq_asserted());
    assert_eq!(
        s.run(c.play(&mut io, &s, FX)),
        Err(Error::Device(Fault::Protection(irq::PROTECTION)))
    );
    let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(
        report.active,
        [irq::PROTECTION | irq::WAKE_ANY, irq::VP | irq::VBST]
    );
    assert_eq!(
        (report.vp, report.vbst, report.wake),
        (Some(11), Some(9), Some(33))
    );
    assert!(!s.irq_asserted());
    s.with_device(|d, _| {
        let pulses: Vec<_> = d
            .device
            .mem
            .writes
            .iter()
            .filter_map(|(reg, v)| (*reg == regs::ERROR_RELEASE).then_some(*v))
            .collect();
        assert_eq!(pulses, [0, 8, 0, 0, 16, 0, 0, 4, 0, 0, 64, 0, 0, 2, 0]);
    });
    inject(&s, Inject::Event(0x0c00_0023));
    assert_eq!(
        s.run(c.next_event(&mut io, &s)),
        Err(Error::Device(Fault::Panic(35)))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn corrupt_queue_and_late_completion() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    s.run(c.play(&mut io, &s, FX)).unwrap();
    assert!(matches!(
        s.run(c.wait(&mut io, &s, SHORT, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Completion,
            ..
        })
    ));
    assert_eq!(c.state(), State::Playing);
    inject(&s, Inject::Event(0x0100_0000));
    assert_eq!(s.run(c.next_event(&mut io, &s)), Ok(Some(Event::Complete)));
    set(&s, x(MBOX, 3), 0x4000);
    assert_eq!(
        s.run(c.next_event(&mut io, &s)),
        Err(Error::Device(Fault::Queue))
    );
    set(&s, x(MBOX, 4), 2);
    assert_eq!(
        s.run(c.next_event(&mut io, &s)),
        Err(Error::Device(Fault::Overflow(2)))
    );
}
#[test]
fn hibernate_restores_limits() {
    for (cfg, revision) in [(ModelConfig::default(), ROOT.version), (B2, 0x000a_0000)] {
        let mut files = Files::new(Algorithm {
            version: revision,
            ..ROOT
        });
        let (s, mut io, mut c) = files.run_with(cfg);
        let regs = [
            regs::BST_IPK_CTL,
            regs::VBST_CTL_1,
            regs::DIGPWM_CONFIG2,
            regs::VPBR_CONFIG,
            regs::NG_CONFIG,
            regs::IRQ1_MASK_1,
        ];
        let before = regs.map(|r| reg(&s, r));
        s.run(c.suspend(&mut io, &s)).unwrap();
        assert_eq!(regs.map(|r| reg(&s, r)), [0; 6]);
        s.run(hw::wait::delay(&s, ms(17)));
        s.run(c.resume(&mut io, &s)).unwrap();
        assert_eq!(regs.map(|r| reg(&s, r)), before);
        assert_eq!(reg(&s, regs::MIXER_NGATE_CH1_CFG), 0x0001_0303);
        s.with_device(|d, _| {
            assert_eq!(d.device.commands.last(), Some(&0x0e00_0011));
            assert_eq!(d.device.violations, 0);
        });
        assert_eq!(
            s.run(c.service_irq(&mut io, &s)).unwrap().unwrap().event,
            Some(Event::Awake)
        );
        s.run(c.shutdown(&mut io, &s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }
}
#[test]
fn gpio_and_open_table() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let mut table = [0; wave::ROM_BYTES];
    s.run(c.read_rom(&mut io, &s, &mut table)).unwrap();
    assert_eq!(wave::Entry::at(&table, 0).unwrap().samples(), Ok(Some(256)));
    let bytes = [0, 0, 0, 12, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 1, 0];
    let first = s.run(c.upload(&mut io, &s, &bytes)).unwrap();
    let second = s.run(c.upload(&mut io, &s, &bytes)).unwrap();
    assert_eq!((first, second), (Wave::Open(0), Wave::Open(1)));
    assert_eq!(s.run(c.counts(&mut io, &s)), Ok((4, 2)));
    s.run(c.map_gpio(&mut io, &s, Edge::Press, Some(second), 120))
        .unwrap();
    assert_eq!(reg(&s, x(MAP, 0)), 0x0001_0101);
    assert_eq!(reg(&s, x(VIBE, 1)), 120);
    inject(&s, Inject::Event(0x0100_0011));
    s.run(c.next_event(&mut io, &s)).unwrap();
    assert!(c.gpio_playing());
    assert!(s.run(c.play(&mut io, &s, FX)).is_err());
    inject(&s, Inject::Event(0x0100_0001));
    s.run(c.next_event(&mut io, &s)).unwrap();
    assert_eq!(
        s.run(c.erase(&mut io, &s, 0)),
        Err(Error::Invalid(Invalid::Mapping))
    );
    s.run(c.map_gpio(&mut io, &s, Edge::Press, None, 0))
        .unwrap();
    assert_eq!(reg(&s, x(MAP, 0)), 511);
    s.run(c.erase(&mut io, &s, 0)).unwrap();
    assert_eq!(second.after_delete(0), Some(first));
    assert_eq!(s.run(c.counts(&mut io, &s)), Ok((4, 1)));
    set(&s, x(VIBE, 10), 0);
    assert_eq!(
        s.run(c.upload(&mut io, &s, &bytes)),
        Err(Error::Invalid(Invalid::Space))
    );
    set(&s, x(VIBE, 10), 20);
    set(&s, x(VIBE, 9), 0xffff_fffe);
    assert_eq!(
        s.run(c.upload(&mut io, &s, &bytes)),
        Err(Error::Invalid(Invalid::Control))
    );
}
#[test]
fn calibration_and_runtime_controls() {
    let mut files = Files::new(Algorithm {
        id: CALIBRATION,
        version: 0x0001_0123,
        ..ROOT
    });
    let (s, mut io, mut c) = files.run();
    for request in [
        Calibration::Inductance,
        Calibration::Load,
        Calibration::Equalizer,
        Calibration::Resistance,
        Calibration::Resonance,
    ] {
        s.run(c.calibrate(&mut io, &s, request)).unwrap();
        let mut events = Vec::new();
        s.run(c.wait(&mut io, &s, SHORT, |e| events.push(e)))
            .unwrap();
        assert_eq!(events, [Event::Started(request), Event::Done(request)]);
    }
    let trim = s.run(c.measured(&mut io, &s)).unwrap();
    assert_eq!(trim.f0, Some(0x0028_0000));
    assert_eq!(trim.redc, Some(0x0004_3200));
    let norm = s.run(c.update_dvl(&mut io, &s)).unwrap();
    assert_eq!(norm, (160 << 23) / 48_000);
    assert_eq!(reg(&s, x(DVL, 0)), norm);
    let ctrl = Control {
        algorithm: VIBE.id,
        space: Space::X,
        name: b"Q_STORED",
    };
    s.run(c.write_control(&mut io, &s, ctrl, &42u32.to_be_bytes()))
        .unwrap();
    let mut data = [0; 4];
    s.run(c.read_control(&mut io, &s, ctrl, &mut data)).unwrap();
    assert_eq!(u32::from_be_bytes(data), 42);
    assert!(s.run(c.write_control(&mut io, &s, ctrl, &[0; 2])).is_err());
    let measurement = Control {
        algorithm: cs40l26_model::image::F0.id,
        space: Space::X,
        name: b"F0_EST",
    };
    s.run(c.read_control(&mut io, &s, measurement, &mut data))
        .unwrap();
    assert_eq!(u32::from_be_bytes(data), 0x0028_0000);
    assert_eq!(
        s.run(c.write_control(&mut io, &s, measurement, &data)),
        Err(Error::Invalid(Invalid::Control))
    );
}
#[test]
fn streaming_and_clock_handoff() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let mut f = Tuning::new(ROOT.version);
    f.add(A2H, Space::X, 12, &99u32.to_be_bytes());
    let bytes = f.bytes();
    s.run(c.tune_audio(&mut io, &s, Coefficients::parse(&bytes).unwrap()))
        .unwrap();
    assert_eq!(reg(&s, x(A2H, 3)), 99);
    let stream = Stream {
        path: Path::AudioHaptics(Audio {
            level: 500,
            delay: 40,
        }),
        attenuation: Some(20),
        ..STREAM
    };
    let mut seen = Vec::new();
    s.run(c.start_stream(&mut io, &s, stream, |e| seen.push(e)))
        .unwrap();
    assert_eq!(seen, [Event::AspTriggered]);
    assert_eq!(reg(&s, regs::ASP_CONTROL2), 0x2000_0200);
    assert_eq!(reg(&s, regs::ASP_FRAME_CONTROL5), 1);
    assert_eq!(reg(&s, regs::REFCLK_INPUT), 0x420);
    assert_eq!(reg(&s, x(A2H, 0)), 1);
    assert_eq!(reg(&s, x(A2H, 1)), 500);
    assert_eq!(reg(&s, x(A2H, 2)), 40);
    assert_eq!(
        reg(&s, x(EXT, 1)),
        u32::from(wire::attenuation(33).unwrap())
    );
    s.run(c.stop_stream(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::REFCLK_INPUT), 5);
    assert_eq!(reg(&s, regs::ASP_ENABLES1), 0);
    assert_eq!(reg(&s, x(A2H, 0)), 0);
    assert_eq!(
        reg(&s, x(EXT, 1)),
        u32::from(wire::attenuation(45).unwrap())
    );
    inject(&s, Inject::NoStream);
    assert!(matches!(
        s.run(c.start_stream(&mut io, &s, STREAM, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Asp,
            ..
        })
    ));
}
#[test]
fn b2_stream_and_table_swap() {
    let mut files = Files::new(Algorithm {
        version: 0x000a_0010,
        ..ROOT
    });
    let (s, mut io, mut c) = files.run_with(B2);
    s.run(c.start_stream(
        &mut io,
        &s,
        Stream {
            path: Path::Direct,
            rate_hz: 96_000,
            ..STREAM
        },
        |_| {},
    ))
    .unwrap();
    assert_eq!(reg(&s, x(ROOT, 2)) & 5, 5);
    assert_eq!(reg(&s, regs::MONITOR_FILT) & (1 << 16), 1 << 16);
    assert_eq!(reg(&s, regs::DACPCM1_INPUT), 8);
    s.run(c.stop_stream(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, x(ROOT, 2)) & 5, 0);
    let mut f = Tuning::new(ROOT.version);
    f.add(VIBE, Space::X, 128, &99u32.to_be_bytes());
    let bytes = f.bytes();
    s.run(c.replace_table(&mut io, &s, Coefficients::parse(&bytes).unwrap()))
        .unwrap();
    assert_eq!(reg(&s, x(VIBE, 32)), 99);
    assert_eq!(reg(&s, x(PM, 10)), 8192);
    assert_eq!(c.state(), State::Ready);
}
#[test]
fn transient_address_nak_and_adapter_removal() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut adapter = bus();
    let mut c = Controller::new(config()).unwrap();
    let mut frame = [0; 24];
    let mut files = Files::app();
    assert!(I2cPort::new(&mut adapter, CLIENT, &mut [0; 7]).is_err());
    {
        let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
        assert_eq!(io.max_payload(), 20);
        s.run(c.start(&mut io, &s)).unwrap();
        s.run(c.boot(
            &mut io,
            &s,
            input(&files.bytes),
            &mut files.algorithms,
            &mut [0; 512],
        ))
        .unwrap();
        s.run(c.suspend(&mut io, &s)).unwrap();
    }
    adapter.inject(i2c_model::Fault::Fail {
        kind: i2c::ErrorKind::NoAck,
        times: 2,
    });
    {
        let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
        s.run(c.resume(&mut io, &s)).unwrap();
    }
    adapter.vanish();
    let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
    assert_eq!(s.run(c.play(&mut io, &s, FX)), Err(Error::Gone));
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut adapter =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut frame = [0; 36];
    let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
    let mut files = Files::app();
    let mut space = [0; 512];
    let mut c = Controller::new(config()).unwrap();
    {
        let f = c.start(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.boot(
            &mut io,
            &h,
            input(&files.bytes),
            &mut files.algorithms,
            &mut space,
        );
        hw::testing::assert_send(&f);
        println!("boot {}", size_of_val(&f));
    }
    {
        let field = Control {
            algorithm: VIBE.id,
            space: Space::X,
            name: b"Q_STORED",
        };
        let f = c.write_control(&mut io, &h, field, &[0; 4]);
        hw::testing::assert_send(&f);
        println!("write_control {}", size_of_val(&f));
    }
    {
        let f = c.gain(&mut io, &h, 70);
        hw::testing::assert_send(&f);
        println!("gain {}", size_of_val(&f));
    }
    {
        let f = c.map_gpio(&mut io, &h, Edge::Press, None, 0);
        hw::testing::assert_send(&f);
        println!("map_gpio {}", size_of_val(&f));
    }
    {
        let f = c.upload(&mut io, &h, &space);
        hw::testing::assert_send(&f);
        println!("upload {}", size_of_val(&f));
    }
    {
        let f = c.read_open(&mut io, &h, &mut space);
        hw::testing::assert_send(&f);
        println!("read_open {}", size_of_val(&f));
    }
    {
        let f = c.play(&mut io, &h, FX);
        hw::testing::assert_send(&f);
        println!("play {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.service_irq(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let f = c.start_stream(&mut io, &h, STREAM, |_| {});
        hw::testing::assert_send(&f);
        println!("asp {}", size_of_val(&f));
    }
    {
        let f = c.set_stream_parameter(&mut io, &h, Parameter::Level, 1);
        hw::testing::assert_send(&f);
        println!("parameter {}", size_of_val(&f));
    }
    {
        let p = cs40l26::calibration::load::Profile::new([0; cs40l26::calibration::load::WORDS])
            .unwrap();
        let f = c.apply_profile(&mut io, &h, &p);
        hw::testing::assert_send(&f);
        println!("apply_profile {}", size_of_val(&f));
    }
    {
        let f = c.load_profile(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("load_profile {}", size_of_val(&f));
    }
    {
        let f = c.maintenance_inductance(&mut io, &h, cs40l26::calibration::INDUCTANCE);
        hw::testing::assert_send(&f);
        println!("inductance {}", size_of_val(&f));
    }
    {
        let f = c.set_dbc(&mut io, &h, cs40l26::dbc::Tuning::default(), true);
        hw::testing::assert_send(&f);
        println!("dbc {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&mut io, &h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
}
