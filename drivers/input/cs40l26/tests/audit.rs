//! HALO startup and playback under decoded-bus and real-adapter audits.
mod common;
use cirrus_dsp::{Algorithm, Firmware};
use cirrus_dsp_model::mapped::Mapped;
use cs40l26::wave::pwle::{Features, Point, Program};
use cs40l26::{
    Boot, Controller, Effect, I2cPort, Image, Wave, asp::Parameter, error::Vocab, regs::CS40L26,
};
use cs40l26_model::{CLIENT, STREAM, image, target};
use hw::{
    Bound,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const EFFECT: Effect = Effect {
    wave: Wave::Rom(2),
    duration_ms: 30,
    inverted: false,
};
fn run(plan: &Removal, fw: Firmware<'_>) -> (common::World, cs40l26::Result<()>) {
    let s = Sim::new(target(), DMA_BASE);
    let mut io = Mapped::<_, Vocab>::new(Faulty::new(s.mmio(), plan));
    let mut storage = [Algorithm::EMPTY; 16];
    let mut c = Controller::new(common::config()).unwrap();
    let r = s
        .run_within(ms(500), async {
            c.start(&mut io, &s).await?;
            c.boot(
                &mut io,
                &s,
                Image {
                    boot: Boot::Patch,
                    firmware: fw,
                    tuning: &[],
                },
                &mut storage,
                &mut [0; 512],
            )
            .await?;
            let tuning = cs40l26::dbc::Tuning {
                holdoff_ms: Some(21),
                ..Default::default()
            };
            c.set_dbc(&mut io, &s, tuning, true).await?;
            assert!(c.dbc_enabled(&mut io, &s).await?);
            let mut data = [0; 64];
            let raw = Program {
                features: Features::DVL,
                startup: 8,
                points: &[Point::level(20, 128, 700)],
            }
            .write(&mut data)?;
            let wave = c.upload(&mut io, &s, raw).await?;
            let mut memory = [0; 64];
            let open = c.read_open(&mut io, &s, &mut memory).await?;
            assert_eq!(open.entry(0)?.data, &raw[12..]);
            c.play(&mut io, &s, Effect { wave, ..EFFECT }).await?;
            c.stop(&mut io, &s).await?;
            c.wait(&mut io, &s, Bound::new(ms(2), us(10)), |_| {})
                .await?;
            c.erase(&mut io, &s, 0).await?;
            c.set_frequency_offset(&mut io, &s, cs40l26::calibration::Offset::hz(-1).unwrap())
                .await?;
            let comp = c.compensation(&mut io, &s).await?;
            c.set_compensation(&mut io, &s, comp).await?;
            let trim = c.stored(&mut io, &s).await?;
            c.set_trim(&mut io, &s, trim).await?;
            c.set_peq(&mut io, &s, [1, 2, 3, 4, 5, 6]).await?;
            assert_eq!(c.peq(&mut io, &s).await?, [1, 2, 3, 4, 5, 6]);
            c.start_stream(&mut io, &s, STREAM, |_| {}).await?;
            c.set_stream_parameter(&mut io, &s, Parameter::BoostDelay, 256)
                .await?;
            assert_eq!(
                c.stream_parameter(&mut io, &s, Parameter::BoostDelay)
                    .await?,
                256
            );
            c.voltage_monitor(&mut io, &s).await?;
            c.stop_stream(&mut io, &s).await?;
            c.shutdown(&mut io, &s).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let bytes = image::firmware(image::ROOT);
    let fw = Firmware::parse(&bytes).unwrap();
    let accesses = cirrus_dsp_model::mapped::sweep(CS40L26, |plan| run(plan, fw));
    assert!(accesses > 300);
    println!("{accesses} register accesses");
}
#[test]
fn i2c_host() {
    use exynos_usi::{Controller as Host, regs::HSI2C};
    use exynos_usi_model::{I2C_CONFIG, ModelConfig, UsiModel};
    let mut model = UsiModel::new(ModelConfig {
        protocol: I2C_CONFIG.protocol,
    });
    model.i2c = i2c_model::TargetBus::new().with(CLIENT.addr, target());
    let s = Sim::new(model, DMA_BASE);
    let mut adapter = Host::new(s.mmio(), I2C_CONFIG).unwrap();
    let bytes = image::firmware(image::ROOT);
    let mut storage = [Algorithm::EMPTY; 16];
    let mut c = Controller::new(common::config()).unwrap();
    s.run_within(ms(1000), async {
        adapter.start(&s).await.unwrap();
        let mut frame = [0; 68];
        let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
        c.start(&mut io, &s).await.unwrap();
        c.boot(
            &mut io,
            &s,
            common::input(&bytes),
            &mut storage,
            &mut [0; 512],
        )
        .await
        .unwrap();
        c.play(&mut io, &s, EFFECT).await.unwrap();
        c.stop(&mut io, &s).await.unwrap();
        c.wait(&mut io, &s, Bound::new(ms(100), ms(1)), |_| {})
            .await
            .unwrap();
        c.shutdown(&mut io, &s).await.unwrap();
        adapter.stop(&s);
    })
    .expect("hung");
    let records = s.records();
    assert_eq!(audit::sync(&records, HSI2C).count(), 0);
    assert_eq!(audit::fences(&records, HSI2C).count(), 0);
    s.with_device(|d, _| {
        let chip = d
            .i2c
            .target::<cirrus_dsp_model::Target<cs40l26_model::Haptic>>(CLIENT.addr)
            .unwrap();
        assert!(chip.device.commands.contains(&0x0180_0002));
    });
}
