//! Direct link and manager MMIO removal sweeps.
mod common;
use common::{
    Plan, capture, clock, contacts, empty, headphones, headset, id, links, playback, rx, settings,
    swr, target, tx,
};
use hw::{Kind, time::ms};
use probe::{Faulty, Record, Removal, audit};
use qcom_swr::{Controller as Manager, regs::SWRM};
use qcom_swr_model::{Model as Swr, ModelConfig as SwrConfig};
use sim::{DMA_BASE, Sim};
use wcd939x::{
    Bias, BiasMode, Controller, EarSource, Error, Events, Mode, Playback, Result, Stream,
    regs::WCD939X,
};
use wcd939x_model::{Model, ModelConfig};

fn direct(remove: Option<usize>, playback_link: bool) -> (usize, Result<()>, Vec<(u32, u8)>) {
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    contacts(&mut tx, 0, 0, 48);
    let mut rx = rx();
    if playback_link {
        rx.cfg.remove = remove;
    } else {
        tx.cfg.remove = remove;
    }
    let mut codec = Controller::new(settings()).unwrap();
    let input = capture();
    let mic = Plan::record(input);
    let result = s
        .run_within(ms(1000), async {
            codec.start(&mut tx, &s, links()).await?;
            codec
                .set_bias(&mut tx, &s, Bias::Three, BiasMode::On)
                .await?;
            codec.adjust_voltage(&mut tx, &s, Bias::Three, 2000).await?;
            codec.arm_headset(&mut tx, &s, headset()).await?;
            codec.connect(&mut tx, &s).await?;
            target(&mut tx).raise(Events::PRESS);
            let irq = codec.interrupts(&mut tx, &s).await?;
            codec.buttons(&mut tx, &s, irq.active).await?;
            codec.record(&mut tx, &s, input, mic.routes()).await?;
            codec.adc_gain(&mut tx, &s, 1, 10).await?;
            for path in [
                playback(),
                Playback::Headphones(headphones(Mode::HUlp, Stream::Density)),
                common::ear(EarSource::Third),
            ] {
                let out = Plan::play(path);
                codec.play(&mut tx, &mut rx, &s, path, out.routes()).await?;
                codec.stop_playback(&mut tx, &mut rx, &s, empty()).await?;
            }
            target(&mut tx).raise(Events::LEFT_OCP);
            let irq = codec.interrupts(&mut tx, &s).await?;
            assert_eq!(irq.active, Events::LEFT_OCP);
            codec.stop_recording(&mut tx, &s, empty()).await?;
            codec.disarm_headset(&mut tx, &s).await?;
            codec
                .set_bias(&mut tx, &s, Bias::Three, BiasMode::Off)
                .await?;
            codec.stop(&mut tx, &s).await
        })
        .expect("codec hung");
    let n = if playback_link {
        rx.commands.len()
    } else {
        tx.commands.len()
    };
    let m = target(&mut tx);
    assert_eq!(m.hazards, 0);
    (n, result, m.writes.clone())
}
#[test]
fn codec_audit_and_removal() {
    for rx in [false, true] {
        let (n, result, writes) = direct(None, rx);
        result.unwrap();
        assert!(n > 5);
        println!("RX={rx}, {n} commands");
        for (reg, _) in writes {
            assert!(
                hw::regmap::lookup(WCD939X, reg as usize).is_some(),
                "undeclared register {reg:#x}"
            );
        }
        for k in 0..n {
            let (count, result, _) = direct(Some(k), rx);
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
            link.discover(&s, id()).await.map_err(|e| e.kind())?;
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
    let records = s.records();
    assert!(records.iter().any(|r| matches!(r.record, Record::Mmio(_))));
    assert_eq!(audit::sync(&records, SWRM).count(), 0);
    assert_eq!(audit::fences(&records, SWRM).count(), 0);
    let n = plan.accesses();
    println!("{n} manager MMIO accesses");
    for k in 0..=n {
        let removal = Removal::after(k);
        match manager(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(error) => assert_eq!(error, Kind::Gone, "k={k}"),
        }
    }
}
