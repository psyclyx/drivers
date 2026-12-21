//! Complete startup and playback on the decoded register bus, plus
//! end-to-end SPI on the MMIO adapter.
mod common;
use cirrus_dsp::{Algorithm, Firmware, Space};
use cirrus_dsp_model::mapped::Mapped;
use common::register;
use cs35l41::update::Parameters;
use cs35l41::{Controller, Output, SpiPort, error::Vocab, regs::CS35L41};
use cs35l41_model::{CLIENT, LEVEL, STREAM, target};
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal, bytes: &[u8]) -> (common::World, cs35l41::Result<()>) {
    let s = Sim::new(target(), DMA_BASE);
    let mut io = Mapped::<_, Vocab>::new(Faulty::new(s.mmio(), plan));
    let mut ctrl = Controller::new(common::config()).unwrap();
    let outcome = s
        .run_within(ms(500), async {
            ctrl.start(&mut io, &s).await?;
            ctrl.configure(&mut io, &s, STREAM).await?;
            ctrl.wait_lock(&mut io, &s).await?;
            let mut storage = [Algorithm::EMPTY; 1];
            let fw = Firmware::parse(bytes).unwrap();
            let dir = ctrl.boot_dsp(&mut io, &s, fw, &[], &mut storage).await?;
            s.with_device(|d, _| {
                d.device.acknowledge(register(Space::Y, 0), 1);
                d.device.acknowledge(register(Space::X, 6), 0);
                d.device
                    .fast_switch(register(Space::X, 3), register(Space::X, 4), 2, false);
            });
            let plan = cs35l41::ramp::Ramp {
                initial_db: 2,
                knee_db: 1,
                knee_ms: 1,
                end_ms: 0,
            }
            .plan(LEVEL)?;
            ctrl.play(&mut io, &s, Output::Protected, plan.current())
                .await?;
            ctrl.ramp(&mut io, &s, plan).await?;
            let mut memory = [0; 16];
            let params = Parameters::text("4,1,-2,3", &mut memory)?;
            ctrl.fast_switch(&mut io, &s, dir, fw, params).await?;
            ctrl.mute(&mut io, &s, true).await?;
            ctrl.stop(&mut io, &s).await?;
            ctrl.unload_dsp(&mut io, &s, dir, fw).await?;
            ctrl.shutdown(&mut io, &s).await?;
            Ok(())
        })
        .expect("hung");
    (s, outcome)
}
#[test]
fn audit_and_removal() {
    let bytes = common::profile(false);
    let accesses = cirrus_dsp_model::mapped::sweep(CS35L41, |plan| run(plan, &bytes));
    assert!(accesses > 190);
    println!("{accesses} register accesses");
}
#[test]
fn spi_host() {
    use exynos_usi::{Controller as Host, regs::SPI};
    use exynos_usi_model::{ModelConfig, SPI_CONFIG, UsiModel};
    let cfg = exynos_usi::Config {
        input_hz: 16_000_000,
        ..SPI_CONFIG
    };
    let mut model = UsiModel::new(ModelConfig {
        protocol: cfg.protocol,
    });
    model.spi = spi_model::TargetBus::default().with(CLIENT.cs, target());
    let s = Sim::new(model, DMA_BASE);
    let mut adapter = Host::new(s.mmio(), cfg).unwrap();
    let mut amp = Controller::new(common::config()).unwrap();
    s.run_within(ms(500), async {
        adapter.start(&s).await.unwrap();
        let mut io = SpiPort::new(&mut adapter, CLIENT, 128).unwrap();
        amp.start(&mut io, &s).await.unwrap();
        amp.configure(&mut io, &s, STREAM).await.unwrap();
        amp.play(&mut io, &s, Output::Direct, LEVEL).await.unwrap();
        amp.shutdown(&mut io, &s).await.unwrap();
        adapter.stop(&s);
    })
    .expect("hung");
    let records = s.records();
    assert_eq!(audit::fences(&records, SPI).count(), 0);
    assert_eq!(audit::sync(&records, SPI).count(), 0);
    s.with_device(|d, _| {
        let messages = &d.spi.messages;
        assert!(
            messages
                .iter()
                .any(|(_, bytes)| bytes.len() == 134 && bytes[..6] == [128, 0, 4, 0, 0, 0])
        );
        assert!(
            messages
                .iter()
                .all(|(_, bytes)| bytes.len() >= 10 && bytes[4..6] == [0, 0])
        );
    });
}
