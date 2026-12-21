//! Transport alignment, NCI initialization, timeouts and packet service.
use hw::{Bound, time::ms};
use i2c_model::{SimI2c, TargetBus};
use nci::{Packet, Tag};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{ADDRESS, Config, Controller, Error, Fault, State, wire};
use st21nfc_model::{Fault as Injection, ModelConfig, St21};

fn adapter(cfg: ModelConfig) -> SimI2c {
    SimI2c::new(TargetBus::new().with(ADDRESS, St21::new(cfg)))
}
#[test]
fn versions() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for version in [0x10, 0x11, 0x20, 0x21] {
        for idle in 0..7 {
            let mut b = adapter(ModelConfig { version, idle });
            let mut c = Controller::new(Config::new(ADDRESS));
            b.bus
                .target_mut::<St21>(ADDRESS)
                .unwrap()
                .queue(Tag::Notification(0xf05), &[]);
            let mut events = 0;
            let info = sim
                .run_within(
                    ms(200),
                    c.start(&mut b, &sim, &mut [0; 258], |_| events += 1),
                )
                .unwrap()
                .unwrap();
            assert_eq!(info.version, version);
            assert_eq!(info.manufacturer, 2);
            assert_eq!(info.max_control, 255);
            assert_eq!(events, 1);
            assert_eq!(c.power(), wire::Power::Reader);
            assert_eq!(c.state(), State::Running);
        }
    }
}
#[test]
fn hsi2c_full_size() {
    use exynos_usi::Controller as Host;
    use exynos_usi_model::{ModelConfig as HostConfig, UsiModel};
    let mut dev = UsiModel::new(HostConfig {
        protocol: exynos_usi_model::I2C_CONFIG.protocol,
    });
    dev.i2c = TargetBus::new().with(
        ADDRESS,
        St21::new(ModelConfig {
            idle: 2,
            version: 32,
        }),
    );
    let sim = Sim::new(dev, DMA_BASE);
    let mut b = Host::new(sim.mmio(), exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(Config::new(ADDRESS));
    sim.run_within(ms(200), async {
        b.start(&sim).await.unwrap();
        let mut buf = [0; 258];
        c.start(&mut b, &sim, &mut buf, |_| {}).await.unwrap();
        let p = Packet {
            tag: Tag::Data(0),
            more: false,
            payload: &[126; 255],
        };
        c.send(&mut b, &sim, p, &mut buf).await.unwrap();
        sim.with_device(|d, _| {
            let t = d.i2c.target_mut::<St21>(ADDRESS).unwrap();
            assert_eq!(t.messages.last().unwrap(), &buf);
            t.queue(p.tag, p.payload);
        });
        assert_eq!(c.receive(&mut b, &sim, &mut buf).await, Ok(Some(p)));
        assert_eq!(c.receive(&mut b, &sim, &mut buf).await, Ok(None));
        c.stop(&sim);
        b.stop(&sim);
    })
    .unwrap();
}
#[test]
fn failures() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = adapter(ModelConfig::default());
    let mut cfg = Config::new(ADDRESS);
    cfg.timeouts.response = Bound::new(ms(10), ms(1));
    let mut c = Controller::new(cfg);
    let mut buf = [0; 258];
    b.bus
        .target_mut::<St21>(ADDRESS)
        .unwrap()
        .inject(Injection::Stall);
    assert!(matches!(
        sim.run_within(ms(30), c.start(&mut b, &sim, &mut buf, |_| {})),
        Some(Err(Error::Timeout { .. }))
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(c.must_reset());
    assert!(matches!(
        sim.run(c.start(&mut b, &sim, &mut buf, |_| {})),
        Err(Error::Invalid(st21nfc::Invalid::Interrupted))
    ));
    c.handoff(&sim);
    b.bus
        .target_mut::<St21>(ADDRESS)
        .unwrap()
        .inject(Injection::Reject(5));
    assert_eq!(
        sim.run(c.start(&mut b, &sim, &mut buf, |_| {})),
        Err(Error::Device(Fault::Status(5)))
    );
    b.vanish();
    assert_eq!(
        sim.run(c.start(&mut b, &sim, &mut buf, |_| {})),
        Err(Error::Gone)
    );
}
#[test]
fn futures() {
    let hal = hw::NopHal::new();
    let mut b = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let mut c = Controller::new(Config::new(ADDRESS));
    let mut buf = [0; 258];
    {
        let f = c.start(&mut b, &hal, &mut buf, |_| {});
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.receive(&mut b, &hal, &mut buf);
        hw::testing::assert_send(&f);
        println!("receive {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn idle(raw in any::<[u8;3]>(),extra in proptest::collection::vec(any::<u8>(),0..260)){
        prop_assert_eq!(wire::idle(raw),raw.iter().take_while(|&&v|v==126).count());
        let mut ntf=vec![2,0,32,2,extra.len()as u8];
        ntf.extend_from_slice(&extra);
        prop_assert_eq!(wire::reset(&ntf),(extra.len()<=255).then_some((32,2)));
    }
}
