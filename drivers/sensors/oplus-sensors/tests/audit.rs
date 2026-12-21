//! Publish and consume realistic SMEM item views via the TCSR arbiter.
use hw::{Kind, time::ms};
use oplus_sensors::{
    Config, Controller,
    feedback::{self, Event, Report},
    layout::{self, Device, Hardware, Profile, Sensor, Source, Virtual},
};
use oplus_sensors_model::{Model, firmware};
use probe::{Faulty, Removal, audit};
use qcom_smem::{Config as SmemConfig, Controller as Smem, Target, regs::TCSR};
use rpmh_stats::Record;
use sim::{DMA_BASE, Sim};
fn map<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = Faulty::new(sim.mmio(), plan);
    let result = sim
        .run_within(ms(1000), async {
            let mut smem = Smem::new(mmio, sim.alloc(32768, 4096), SmemConfig::APPS).unwrap();
            sim.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 650));
            smem.start(&sim).await.map_err(map)?;
            let info = smem
                .ensure(&sim, Target::Global, layout::ITEM, layout::BYTES)
                .await
                .map_err(map)?;
            let events = smem
                .ensure(&sim, Target::Global, feedback::ITEM, feedback::BYTES)
                .await
                .map_err(map)?;
            let stats = smem
                .ensure(
                    &sim,
                    Target::Remote(2),
                    rpmh_stats::item::AUDIO,
                    rpmh_stats::BYTES,
                )
                .await
                .map_err(map)?;
            let mut ctrl = Controller::new(Config::LINUX);
            let hw = Hardware::registry(3);
            let sensor = Device {
                sensor: Sensor::RearLight,
                source: Source::Second,
                hardware: hw,
            };
            let fusion = Virtual::fusion(9);
            let profile = Profile {
                devices: &[sensor],
                algorithms: &[fusion],
            };
            ctrl.start(&sim, &mut smem.view(info).map_err(map)?, profile)
                .map_err(map)?;
            let sample = Record {
                version: 1,
                count: 5,
                last_entered: 500,
                last_exited: 450,
                accumulated: 144,
            };
            let count = sim.with_device(|d, cx| {
                assert_eq!(
                    Model::sensor(cx, info.bus_addr(), sensor.sensor, sensor.source),
                    sensor.hardware
                );
                assert_eq!(
                    Model::algorithm(cx, info.bus_addr(), fusion.algorithm),
                    fusion
                );
                Model::master(cx, stats.bus_addr(), sample);
                d.feedback(
                    cx,
                    events.bus_addr(),
                    &[Event {
                        id: 607,
                        count: 9,
                        details: [10, 41, 0],
                    }],
                )
            });
            let mut storage = [Event::default()];
            let batch = ctrl
                .receive(&sim, &smem.view(events).map_err(map)?, count, &mut storage)
                .map_err(map)?;
            assert_eq!(batch[0].report(), Report::Rates(10, 41));
            let record = ctrl
                .master(&sim, &smem.view(stats).map_err(map)?)
                .await
                .map_err(map)?;
            assert_eq!(record, sample);
            assert_eq!(record.observe(540).unwrap().asleep, 184);
            ctrl.stop(&sim);
            smem.get(&sim, Target::Global, layout::ITEM)
                .await
                .map_err(map)?;
            smem.stop(&sim);
            Ok(())
        })
        .expect("SMEM access hung");
    (sim, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (sim, result) = run(&plan);
    result.unwrap();
    let trace = sim.records();
    assert_eq!(audit::fences(&trace, TCSR).count(), 0);
    assert_eq!(audit::sync(&trace, TCSR).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 5);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
        }
    }
}

#[test]
fn permanent_arbitration_loss() {
    use hw::Mmio;
    use oplus_sensors_model::ModelConfig;
    use qcom_smem::regs::OWNER;
    let cfg = ModelConfig {
        owner: 5,
        busy_reads: 0,
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mmio = s.mmio();
    assert_eq!(mmio.read(OWNER), 5);
    s.with_device(|m, _| {
        assert_eq!(m.config().owner, 5);
        m.vanish();
    });
    mmio.write(OWNER, 0);
    assert_eq!(mmio.read(OWNER), u32::MAX);
    let mut smem = Smem::new(mmio, s.alloc(32768, 4096), SmemConfig::APPS).unwrap();
    s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 650));
    let error = s.run_within(ms(1000), smem.start(&s)).unwrap().unwrap_err();
    assert_eq!(error.kind(), Kind::Gone);
    assert!(smem.info().is_none());
}
