//! Adaptive thresholds, concurrent requests and cancellation.
use hw::{
    Kind, Mmio, NopHal,
    time::{ms, us},
};
use interconnect::{Bandwidth, OperatingPoints, Vote};
use interconnect_model::Sink;
use proptest::prelude::*;
use qcom_bwmon::{
    Controller, Fault, Governor, Invalid, Tuning, Wake,
    governor::{measured, smooth},
    regs::{MON2_THRES_HI, MON2_THRES_MED, MON2_ZONE_CNT_THRES},
};
use qcom_bwmon_model::{CONFIG, LOCAL, Model};
use sim::{DMA_BASE, Sim};
const BASE: Tuning<'static> = Tuning {
    sample_ms: 4,
    step: 100,
    io_percent: 50,
    up_scale: 100,
    down_threshold: 50,
    history: 4,
    ..Tuning::LINUX
};
fn produce(s: &Sim<Model>, mib: u64) {
    s.with_device(|d, _| d.traffic(0, mib << 20));
    s.advance(ms(4));
}
#[test]
fn closed_loop() {
    use qcom_icc::{
        Config, Controller as Fabric, Path,
        holi::{MASTER_AMPSS_M0, SLAVE_EBI},
    };
    use qcom_icc_model::{Clocks, Model as FabricModel, Service};
    let s = Sim::new(Model::default(), DMA_BASE);
    let cfg = Tuning {
        zones: &[1500, 2500, 5000],
        opps: OperatingPoints::new(&[1000, 2000, 4000]).unwrap(),
        ..BASE
    };
    let mut g = Governor::new(cfg, 1000).unwrap();
    let mmio = s.mmio();
    let mut c = Controller::new(mmio.window(LOCAL), mmio.window(0), CONFIG);
    c.start(&s, g.zones(CONFIG).unwrap()).unwrap();
    let irq = c.irq_handle();
    let mut bus = Service::default();
    let mut clocks = Clocks::default();
    let memory = Sim::new(FabricModel::default(), DMA_BASE);
    let system = Sim::new(FabricModel::default(), DMA_BASE);
    let mut fabric = Fabric::<_, _, 1>::new(memory.mmio(), system.mmio(), Config::HOLI).unwrap();
    let path = Path::new(MASTER_AMPSS_M0, SLAVE_EBI).unwrap();
    s.run(fabric.start(&mut bus, &mut clocks, &s)).unwrap();
    s.run(fabric.sync(&mut bus, &mut clocks, &s)).unwrap();
    produce(&s, 4);
    assert!(s.irq_asserted());
    let latched = irq.take_irq().unwrap().unwrap();
    let decision = c.regulate(&s, &mut g, Some(&latched)).unwrap();
    assert_eq!(
        (decision.wake, decision.measured, decision.requested),
        (Wake::Up, 1000, 1250)
    );
    assert_eq!(
        decision.vote,
        Vote {
            average: 1400,
            peak: 2700
        }
    );
    assert_eq!(g.thresholds(), (500, 1375));
    assert_eq!(s.mmio().window(LOCAL).read(MON2_THRES_HI), 88);
    assert_eq!(s.mmio().window(LOCAL).read(MON2_THRES_MED), 32);
    assert_eq!(
        g.pending(),
        Some(Bandwidth {
            average: 1_468_006_000,
            peak: 4_194_304_000
        })
    );
    assert!(!s.irq_asserted());
    s.run(g.flush(
        &mut fabric.port(&mut clocks, 0, path, true).unwrap(),
        &mut bus,
        &s,
    ))
    .unwrap();
    assert_eq!(
        fabric.clients()[0].unwrap().bandwidth,
        decision.vote.bandwidth(cfg.opps)
    );
    for i in 0..3 {
        produce(&s, 1);
        assert_eq!(s.irq_asserted(), i == 2);
    }
    let latched = irq.take_irq().unwrap().unwrap();
    let low = c.regulate(&s, &mut g, Some(&latched)).unwrap();
    assert_eq!((low.wake, low.requested), (Wake::Down, 250));
    assert_eq!(
        low.vote,
        Vote {
            average: 500,
            peak: 900
        }
    );
    assert_eq!(g.thresholds(), (0, 550));
    s.run(g.flush(
        &mut fabric.port(&mut clocks, 0, path, true).unwrap(),
        &mut bus,
        &s,
    ))
    .unwrap();
    assert_eq!(fabric.clients()[0].unwrap().bandwidth.peak, 1_048_576_000);
    c.stop(&s).unwrap();
    s.run(g.release(
        &mut fabric.port(&mut clocks, 0, path, true).unwrap(),
        &mut bus,
        &s,
    ))
    .unwrap();
    assert_eq!(fabric.clients()[0], None);
    s.run(fabric.stop(&mut bus, &mut clocks, &s)).unwrap();
}
#[test]
fn cancelled() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mmio = s.mmio();
    let mut c = Controller::new(mmio.window(LOCAL), mmio.window(0), CONFIG);
    let mut g = Governor::new(BASE, 1000).unwrap();
    c.start(&s, g.zones(CONFIG).unwrap()).unwrap();
    let mut sink = Sink {
        delay: us(10),
        ..Sink::default()
    };
    produce(&s, 4);
    let d = c.regulate(&s, &mut g, None).unwrap();
    assert_eq!(s.run_within(us(5), g.flush(&mut sink, &mut (), &s)), None);
    assert_eq!(g.pending(), Some(d.vote.bandwidth(BASE.opps)));
    assert_eq!(sink.accepted, [] as [Bandwidth; 0]);
    produce(&s, 16);
    let latch = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(
        c.regulate(&s, &mut g, Some(&latch)),
        Err(Invalid::Pending.into())
    );
    sink.reject = Some(Kind::Device);
    assert_eq!(
        s.run(g.flush(&mut sink, &mut (), &s)),
        Err(Fault::Path(Kind::Device).into())
    );
    s.run(g.flush(&mut sink, &mut (), &s)).unwrap();
    assert_eq!(sink.accepted, [d.vote.bandwidth(BASE.opps)]);
    let second = c.regulate(&s, &mut g, Some(&latch)).unwrap();
    assert_eq!(second.measured, 4000);
    c.stop(&s).unwrap();
    s.run(g.release(&mut sink, &mut (), &s)).unwrap();
    assert_eq!(sink.accepted[1], Bandwidth::ZERO);
}
#[test]
fn prediction() {
    for (cfg, trace) in [
        (
            Tuning {
                up_scale: 200,
                ..BASE
            },
            &[(8, 6000), (1, 250), (5, 2000), (3, 750)][..],
        ),
        (
            Tuning {
                up_scale: 0,
                trigger_count: 2,
                length: 4,
                ..BASE
            },
            &[(5, 1250), (4, 1250), (2, 1250), (1, 250), (2, 500)][..],
        ),
    ] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut g = Governor::new(cfg, 1000).unwrap();
        let mmio = s.mmio();
        let mut c = Controller::new(mmio.window(LOCAL), mmio.window(0), CONFIG);
        c.start(&s, g.zones(CONFIG).unwrap()).unwrap();
        let mut sink = Sink::default();
        for &(size, expected) in trace {
            let preview = g.preview(size << 20);
            produce(&s, size);
            let d = c.regulate(&s, &mut g, None).unwrap();
            assert_eq!(d, preview);
            assert_eq!(d.requested, expected);
            s.run(g.flush(&mut sink, &mut (), &s)).unwrap();
        }
    }
}
#[test]
fn saturated() {
    let cfg = qcom_bwmon::Config { unit: 1, ..CONFIG };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mmio = s.mmio();
    let mut c = Controller::new(mmio.window(LOCAL), mmio.window(0), cfg);
    let mut g = Governor::new(
        Tuning {
            down_count: 0,
            up_scale: 500,
            use_average: false,
            ..BASE
        },
        u32::MAX,
    )
    .unwrap();
    let zones = g.zones(cfg).unwrap();
    assert_eq!(cfg.plan(zones).unwrap().high, u32::MAX);
    c.start(&s, zones).unwrap();
    assert_eq!(
        s.mmio().window(LOCAL).read(MON2_ZONE_CNT_THRES),
        0x01ff_00ff
    );
    produce(&s, 4096);
    let d = c.regulate(&s, &mut g, None).unwrap();
    assert_eq!(d.measured, 1_024_000);
    assert_eq!(d.vote.average, 0);
    assert_eq!(measured(u64::MAX, 1), Some(u32::MAX));
    assert_eq!(measured(1, 0), None);
}
#[test]
fn invalid() {
    for bad in [
        Tuning {
            sample_ms: 0,
            ..BASE
        },
        Tuning {
            io_percent: 0,
            ..BASE
        },
        Tuning {
            zones: &[1, 1],
            ..BASE
        },
        Tuning {
            zones: &[0, 1],
            ..BASE
        },
        Tuning { step: 0, ..BASE },
        Tuning { decay: 101, ..BASE },
        Tuning {
            up_scale: 501,
            ..BASE
        },
    ] {
        assert!(matches!(
            Governor::new(bad, 0),
            Err(qcom_bwmon::Error::Invalid(Invalid::Tuning))
        ));
    }
}
#[test]
fn send() {
    let mut g = Governor::new(Tuning::LINUX, 1000).unwrap();
    let mut sink = Sink::default();
    let mut b = ();
    {
        let f = g.flush(&mut sink, &mut b, &NopHal);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    {
        let f = g.release(&mut sink, &mut b, &NopHal);
        hw::testing::assert_send(&f);
        println!("release {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn conversion(bytes:u64,sample in 1u16..=u16::MAX,old:u32,new:u32,decay in 0u8..=100){
    let bps=u128::from(bytes)*1000/u128::from(sample);
    let mib=((bps+0xf_ffff)>>20).min(u128::from(u32::MAX));
    prop_assert_eq!(measured(bytes,sample),Some(mib as u32));
    let expected=if old<=new{new}else{old-(u64::from(old-new)*u64::from(decay)).div_ceil(100)as u32};
    prop_assert_eq!(smooth(old,new,decay),expected);
}
#[test]
fn first_window(n in 0u32..=65_536,guard in 0u16..=2000,pct in 1u16..=400,step in 50u16..=1000){
    let g=Governor::new(Tuning{guard,step,io_percent:pct,..Tuning::LINUX},100).unwrap();
    let sample=g.preview(u64::from(n)<<20);
    let mbps=n*20;
    let ab=mbps+u32::from(guard);
    let expected=Vote{average:ab.div_ceil(u32::from(step))*u32::from(step),peak:ab*100/u32::from(pct)};
    prop_assert_eq!(sample.measured,mbps);
    prop_assert_eq!(sample.vote,expected);
}
}
