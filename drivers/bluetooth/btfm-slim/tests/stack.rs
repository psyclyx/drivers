//! Radio through the satellite controller, actual SPS rings and the
//! matching DSP-facing shared channel map.
mod common;
#[path = "stack/offload.rs"]
mod offload;
#[path = "common/sps.rs"]
mod sps;
use btfm_slim::{Controller, Variant};
use common::*;
use hw::{Kind, time::ms};
use probe::{Faulty, Removal};
use q6::{
    Command, Direction, Layout as DspLayout, Parameter,
    afe::{Config as Afe, Data, Interface, Media, slimbus::port},
};
use sim::{DMA_BASE, Sim};
use slim_ngd_model::{Service, Stack};

fn exercise(plan: &Removal) -> Result<(), Kind> {
    stack(plan, false)
}
fn stack(plan: &Removal, paired: bool) -> Result<(), Kind> {
    let s = sps::world(DMA_BASE);
    let mmio = Faulty::new(s.mmio(), plan);
    let mut descriptors = sps::RINGS;
    let mut host = sps::satellite(&s, &mmio, &mut descriptors, 32);
    let mut peer = Service::default();
    let mut c = Controller::new(config(Variant::Cherokee3)).unwrap();
    let result = s
        .run_within(ms(100), async {
            host.start(&mut peer, &s).await.map_err(|e| e.kind())?;
            let id = c.start(&mut host, &s).await.map_err(|e| e.kind())?;
            assert_eq!(id.revision.step, 9);
            let media = Media {
                rate: FM.rate,
                bits: 16,
                channels: 2,
                data: Data::Pcm,
            };
            let afe = Afe {
                padded: None,
                ..Afe::linux(
                    port(4, Direction::Capture).unwrap(),
                    DspLayout::Instances,
                    media,
                    Interface::Slimbus(1, c.config().channels.for_dai(FM.dai)),
                )
            };
            let mut dst = [0; 512];
            afe.encode(&mut dst).unwrap();
            let (param, ..) = Parameter::parse(DspLayout::Instances, &dst[20..]).unwrap();
            c.open(&mut host, &s, FM).await.map_err(|e| e.kind())?;
            s.with_device(|stack, _| {
                let bus = &stack.bam.target.bus;
                for (i, p) in [5, 4].into_iter().enumerate() {
                    let channel = param.data[12 + i];
                    assert_eq!(bus.port(pgd(), p), Some((slimbus::Flow::Source, channel)));
                    let value = bus.channel(pgd(), channel).unwrap();
                    assert!(value.active);
                    assert_eq!(value.schedule.format().rate, FM.rate);
                    assert_eq!(
                        bus.device(ifd()).unwrap().values[&(0x850 + u16::from(p))],
                        17
                    );
                }
            });
            if paired {
                for params in [btfm_slim::Params::FEEDBACK, RX] {
                    c.open(&mut host, &s, params).await.map_err(|e| e.kind())?;
                }
                offload::paired(&s, &c).await?;
                for params in [RX, btfm_slim::Params::FEEDBACK] {
                    c.close(&mut host, &s, params.dai)
                        .await
                        .map_err(|e| e.kind())?;
                }
            }
            c.stop(&mut host, &s).await.map_err(|e| e.kind())?;
            s.with_device(|stack, _| {
                let bus = &stack.bam.target.bus;
                assert_eq!(bus.used(), 0);
                for p in [5, 4] {
                    assert_eq!(bus.port(pgd(), p), None);
                    assert_eq!(
                        bus.device(ifd()).unwrap().values[&(0x850 + u16::from(p))],
                        16
                    );
                }
            });
            host.stop(&mut peer, &s).await.map_err(|e| e.kind())
        })
        .expect("bounded stack");
    if result.is_ok() {
        sps::check(&s.records());
    }
    result
}
#[test]
fn radio_to_dsp_over_sps() {
    let plan = Removal::after(u64::MAX);
    exercise(&plan).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    exercise(&clean).unwrap();
    let n = clean.accesses();
    println!("NGD + BAM {n} accesses");
    assert!(n > 200);
    for k in 0..=n {
        let plan = Removal::after(k);
        let result = exercise(&plan);
        let expected = if plan.lost_reads() == 0 {
            Ok(())
        } else {
            Err(Kind::Gone)
        };
        assert_eq!(result, expected, "k={k}");
    }
}

#[test]
fn paired_compressed_output_and_feedback() {
    let plan = Removal::after(u64::MAX);
    stack(&plan, true).unwrap();
    println!("BT feedback stack {} accesses", plan.accesses());
}
