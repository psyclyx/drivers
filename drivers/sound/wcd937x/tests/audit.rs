//! Direct link and manager MMIO removal sweeps.
mod common;
use common::{
    Plan, capture, clock, empty, headset, id, links, playback, port, rx, settings, swr, target, tx,
};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_swr::{Controller as Manager, regs::SWRM};
use qcom_swr_model::{Model as Swr, ModelConfig as SwrConfig};
use sim::{DMA_BASE, Sim};
use soundwire::Direction;
use wcd937x::{Controller, Error, Events, Result, Variant, regs as r};
use wcd937x_model::{Model, ModelConfig};

fn direct(remove: Option<usize>, playback_link: bool) -> (usize, Result<()>) {
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    if playback_link {
        rx.cfg.remove = remove;
    } else {
        tx.cfg.remove = remove;
    }
    let mut codec = Controller::new(settings()).unwrap();
    let path = playback();
    let input = capture();
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    let mic = Plan::new(Direction::Capture, input.signals(Variant::Wcd9375).unwrap());
    let result = s
        .run_within(ms(300), async {
            codec.start(&mut tx, &s, links()).await?;
            let mut detector = headset();
            detector.lineout_ohms = Some(4000);
            codec.arm_headset(&mut tx, &s, detector).await?;
            let model = target(&mut tx);
            model.plug(true);
            model.adc[1] = 66;
            model.ramps.extend([0x8500; 3]);
            let alert = codec.interrupts(&mut tx, &s).await?;
            codec.service_jack_irq(&mut tx, &s, alert).await?;
            assert_eq!(codec.jack_impedance().unwrap().left, Some(64));
            codec.record(&mut tx, &s, input, mic.routes()).await?;
            codec.play(&mut tx, &mut rx, &s, path, out.routes()).await?;
            codec
                .output_gain(&mut tx, &rx, &s, wcd937x::Output::Right, 4)
                .await?;
            codec.adc_gain(&mut tx, &s, 2, 10).await?;
            codec.adc_power(&mut tx, &s, 3, wcd937x::Power::L1).await?;
            target(&mut tx).raise(Events::LEFT_OCP);
            let irq = codec.interrupts(&mut tx, &s).await?;
            assert_eq!(
                codec.protect(&mut tx, &s, irq).await?,
                wcd937x::Protection::Rearmed(Events::LEFT_OCP)
            );
            codec.stop_playback(&mut tx, &mut rx, &s, empty()).await?;
            codec.stop_recording(&mut tx, &s, empty()).await?;
            codec.disarm_headset(&mut tx, &s).await?;
            codec.stop(&mut tx, &s).await
        })
        .expect("codec hung");
    let n = if playback_link {
        rx.commands.len()
    } else {
        tx.commands.len()
    };
    (n, result)
}
#[test]
fn codec_removal() {
    for rx in [false, true] {
        let (n, result) = direct(None, rx);
        result.unwrap();
        assert!(n > 5);
        println!("RX={rx}, {n} commands");
        for k in 0..n {
            let (count, result) = direct(Some(k), rx);
            assert_eq!(result, Err(Error::Gone), "k={k}");
            assert_eq!(count, k + 1, "continued on a dead link at {k}");
        }
    }
}
fn manager(removal: &Removal) -> (Sim<Swr<Model>>, core::result::Result<(), Kind>) {
    let model = Swr::with_bus(SwrConfig::default(), tx(ModelConfig::default()));
    let s = Sim::new(model, DMA_BASE);
    let io = Faulty::new(s.mmio(), removal);
    let mut link = Manager::<_, 8>::new(&io, None, swr()).unwrap();
    let mut codec = Controller::new(settings()).unwrap();
    let result = s
        .run_within(ms(200), async {
            link.start(&s).await.map_err(|e| e.kind())?;
            codec
                .start(&mut link, &s, links())
                .await
                .map_err(|e| e.kind())?;
            s.with_device(|d, _| target(&mut d.bus).raise(Events::LEFT_OCP));
            let report = codec
                .interrupts(&mut link, &s)
                .await
                .map_err(|e| e.kind())?;
            assert_eq!(report.active, Events::LEFT_OCP);
            codec.stop(&mut link, &s).await.map_err(|e| e.kind())?;
            link.stop(&s).await.map_err(|e| e.kind())
        })
        .expect("manager hung");
    (s, result)
}
#[test]
fn manager_audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = manager(&plan);
    result.unwrap();
    assert_eq!(audit::sync(&s.records(), SWRM).count(), 0);
    assert_eq!(audit::fences(&s.records(), SWRM).count(), 0);
    let n = plan.accesses();
    println!("{n} manager MMIO accesses");
    assert!(n > 100);
    for k in 0..=n {
        let removal = Removal::after(k);
        match manager(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(error) => assert_eq!(error, Kind::Gone, "k={k}"),
        }
    }
}
#[test]
fn two_physical_managers_and_alert() {
    let model = Swr::with_bus(SwrConfig::default(), tx(ModelConfig::default()));
    let s = Sim::new(model, DMA_BASE);
    let other = Swr::with_bus(
        SwrConfig {
            latency: ms(0),
            startup: ms(0),
            ..SwrConfig::default()
        },
        rx(),
    );
    let second = Sim::new(other, DMA_BASE);
    let mut tx = Manager::<_, 8>::new(s.mmio(), None, swr()).unwrap();
    let mut rx = Manager::<_, 8>::new(second.mmio(), None, swr()).unwrap();
    let mut codec = Controller::new(settings()).unwrap();
    s.run(tx.start(&s)).unwrap();
    second.run(rx.start(&second)).unwrap();
    let mut clients = links();
    clients.tx = s.run(tx.discover(&s, id())).unwrap().number;
    clients.rx = second.run(rx.discover(&second, id())).unwrap().number;
    assert_eq!(clients, links());
    s.run(codec.start(&mut tx, &s, clients)).unwrap();
    codec.bind_links(&tx, &rx, &s).unwrap();
    let path = playback();
    let input = capture();
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    let mic = Plan::new(Direction::Capture, input.signals(Variant::Wcd9375).unwrap());
    s.run(codec.record(&mut tx, &s, input, mic.routes()))
        .unwrap();
    s.run(codec.play(&mut tx, &mut rx, &s, path, out.routes()))
        .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.bus.devices[&clients.tx].channels(port()), mic.channels());
        assert_eq!(target(&mut d.bus).value(r::ANA_HPH) & 0xc0, 0xc0);
        target(&mut d.bus).raise(Events::RIGHT_WATCHDOG);
    });
    second.with_device(|d, _| {
        assert_eq!(d.bus.devices[&clients.rx].channels(port()), out.channels());
    });
    let irq = tx.irq_handle().unwrap().take_irq().unwrap().unwrap();
    let changed = tx.on_irq(irq).unwrap();
    changed.check().unwrap();
    assert_eq!(changed.alerts, 1 << clients.tx.get());
    assert_eq!(
        s.run(codec.interrupts(&mut tx, &s)).unwrap().active,
        Events::RIGHT_WATCHDOG
    );
    s.run(codec.stop_playback(&mut tx, &mut rx, &s, empty()))
        .unwrap();
    s.run(codec.stop_recording(&mut tx, &s, empty())).unwrap();
    s.run(codec.stop(&mut tx, &s)).unwrap();
    s.run(tx.stop(&s)).unwrap();
    second.run(rx.stop(&second)).unwrap();
    assert_eq!(audit::sync(&s.records(), SWRM).count(), 0);
    assert_eq!(audit::sync(&second.records(), SWRM).count(), 0);
    assert_eq!(audit::fences(&s.records(), SWRM).count(), 0);
    assert_eq!(audit::fences(&second.records(), SWRM).count(), 0);
}
