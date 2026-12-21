//! Trained SST source with a firmware-controlled authentication session.
mod common;
use common::{authenticate, aux, fast, owner, world};
use dp::{
    Lanes, Link, Rate,
    alt::Pin,
    dpcd,
    hdcp::{Version, legacy, modern},
};
use dp_aux_model::Fault as AuxFault;
use exynos_dp::{Config as SourceConfig, Controller as Source, Depth, Video, regs};
use exynos_dp_model::{LinkModel, ModelConfig, display, resources};
use exynos_hdcp::{Action, Controller, Error, Scratch};
use exynos_hdcp_model::{Model, Sink};
use fb::Edid;
use hw::time::ms;
use probe::{Record, audit};
use sim::{DMA_BASE, Sim};

#[test]
fn source_services_cp_irq_and_keeps_firmware_in_control() {
    for version in [Version::V13, Version::V22] {
        let s = Sim::new(LinkModel::new(ModelConfig::default()), DMA_BASE);
        let cfg = SourceConfig::new(Pin::C, Link::new(Rate::Hbr2, Lanes::Four));
        let mut link = Source::new(s.mmio(), cfg).unwrap();
        let target = match version {
            Version::V13 => Sink::legacy(Some(5)),
            Version::V22 => Sink::modern(Some(5)),
        };
        let mut op = resources(&s);
        s.run(link.start(&s, &mut op)).unwrap();
        s.run(link.probe(&s)).unwrap();
        s.run(link.train(&s, &mut op)).unwrap();
        let timing = Edid::new(&display()[0][..])
            .unwrap()
            .preferred_mode()
            .unwrap();
        s.run(link.video(&s, Video::rgb(timing, Depth::Eight), None))
            .unwrap();
        s.with_device(|m, _| target.seed(|addr, data| m.sink_mut().write(addr, data)));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(Model::default(), &mut scratch, fast()).unwrap();
        s.run(c.connect(&s)).unwrap();
        let session = s
            .run_within(ms(100), c.authenticate(&s, &mut link, true))
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(session.version, version);
        assert_eq!(session.topology.unwrap().count(), 5);
        s.with_device(|m, _| {
            let sink = m.sink_mut();
            sink.write(dpcd::DEVICE_SERVICE_IRQ_VECTOR_ESI0, &[4]);
            sink.write(
                match version {
                    Version::V13 => legacy::BSTATUS,
                    Version::V22 => modern::RX_STATUS,
                },
                &[8],
            );
        });
        assert!(s.run(link.service(&s)).unwrap().authentication());
        assert!(matches!(
            s.run(c.check(&s, &mut link)),
            Ok(Action::Revoked { retry: true, .. })
        ));
        assert_eq!(c.session(), None);
        s.run(c.disconnect(&s)).unwrap();
        assert_eq!(c.into_port().violations, 0);
        link.stop_video(&s).unwrap();
        s.run(link.stop(&s, &mut op)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.held(), (false, None));
            assert_eq!(m.violations().len(), 0);
            assert_eq!(m.sink().get(dpcd::DEVICE_SERVICE_IRQ_VECTOR_ESI0), 0);
        });
        let records: Vec<_> = s.records().into_iter().map(|r| r.record).collect();
        for rec in &records {
            if let Record::Mmio(io) = rec {
                assert!(hw::regmap::lookup(regs::LINK, io.offset).is_some());
                assert!(
                    ![
                        regs::HDCP13_CONTROL.offset,
                        regs::HDCP22_CONTROL.offset,
                        regs::HDCP22_ENABLE.offset
                    ]
                    .contains(&io.offset)
                );
            }
        }
        assert_eq!(audit::fences(&records, regs::LINK).count(), 0);
        assert_eq!(audit::sync(&records, regs::LINK).count(), 0);
    }
}

#[test]
fn removal_at_every_native_command() {
    let s = world();
    for version in [Version::V13, Version::V22] {
        let bus = || {
            aux(match version {
                Version::V13 => Sink::legacy(Some(7)),
                Version::V22 => Sink::modern(Some(7)),
            })
        };
        let mut a = bus();
        let mut scratch = Scratch::EMPTY;
        let mut c = owner(&mut scratch);
        authenticate(&s, &mut c, &mut a);
        common::finish(&s, c);
        println!("{version:?} {} AUX commands", a.events.len());
        for index in 0..a.events.len() {
            let mut removed = bus();
            removed.inject(AuxFault::Gone(index));
            let mut c = owner(&mut scratch);
            s.run(c.connect(&s)).unwrap();
            assert_eq!(
                s.run_within(ms(1), c.authenticate(&s, &mut removed, true)),
                Some(Err(Error::Gone))
            );
            assert_eq!(c.session(), None);
            assert_eq!(removed.events.len(), index + 1);
            common::finish(&s, c);
        }
    }
}
