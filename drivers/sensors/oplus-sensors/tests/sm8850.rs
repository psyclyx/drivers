//! The table, feedback records and display frames of SM8850.
use hw::{BusAddr, NopHal, dma::HostDma, time::ms};
use oplus_sensors::{
    Config, Controller, Error, Fault, Invalid, Unsupported,
    feedback::{self, Client, Delivery, Device as Origin, Gesture, Host, Processor, Reason},
    layout,
    sm8850::{
        self, Algorithm, Bands, Device, Event, Frame, Hardware, Panel, Profile, Report, Screenshot,
        Sensor, Source, Virtual,
    },
};
use oplus_sensors_model::{Fault as Injection, Model, firmware};
use probe::audit;
use proptest::prelude::*;
use qcom_smem::{Config as SmemConfig, Controller as Smem, Target, regs::TCSR};
use sim::{DMA_BASE, Sim};

const EMPTY: Profile<'static> = Profile {
    devices: &[],
    algorithms: &[],
};
fn event(id: u16, details: [i32; 5]) -> Event {
    Event {
        id,
        count: 3,
        name: 7,
        details,
    }
}
fn flicker() -> Device {
    let mut hardware = Hardware::registry(2);
    hardware.registers[9] = -1;
    hardware.parameters[32] = -32;
    hardware.features[13] = 13;
    Device {
        sensor: Sensor::Flicker,
        source: Source::Third,
        hardware,
    }
}
const LOG: Virtual = Virtual {
    algorithm: Algorithm::DataLog,
    parameters: [1; 15],
    features: [5; 5],
};

#[test]
fn table_has_the_offsets_of_the_phone() {
    let mut region = HostDma::new([0x55u8; 9948], BusAddr(0));
    let mut ctrl = Controller::new(Config::LINUX);
    let light = Device {
        sensor: Sensor::Light,
        source: Source::Second,
        hardware: Hardware::registry(4),
    };
    let profile = Profile {
        devices: &[light, flicker()],
        algorithms: &[LOG],
    };
    ctrl.start_sm8850(&NopHal, &mut region, profile).unwrap();
    let raw = region.bytes();
    let word = |at: usize| i32::from_le_bytes(raw[at..at + 4].try_into().unwrap());
    // Vector 3, its second source.
    let at = 4 + 3 * 700;
    assert_eq!(word(at), 3);
    assert_eq!(raw[at + 4 + 232..][..4], [4, 0xff, 0xff, 0xff]);
    // Vector 12, its third source, the last of the table.
    let at = 4 + 12 * 700;
    assert_eq!(word(at), 12);
    let at = at + 4 + 2 * 232;
    assert_eq!(raw[at], 2);
    assert_eq!(word(at + 4 + 9 * 4), -1);
    assert_eq!(word(at + 4 + (10 + 32) * 4), -32);
    assert_eq!(word(at + 4 + (10 + 33 + 13) * 4), 13);
    assert_eq!(at + 232, 9104);
    let at = 9104 + 9 * 84;
    assert_eq!((word(at), word(at + 4), word(at + 80)), (9, 1, 5));
    assert_eq!(raw[9944..], [0x55; 4]);
}
#[test]
fn slots_of_each_chip() {
    let mut ctrl = Controller::new(Config::LINUX);
    let mut region = HostDma::new([0x55u8; sm8850::BYTES], BusAddr(0));
    let twice = Profile {
        devices: &[flicker(), flicker()],
        ..EMPTY
    };
    assert_eq!(
        ctrl.start_sm8850(&NopHal, &mut region, twice),
        Err(Error::Invalid(Invalid::Slot))
    );
    // SM4350 has neither the sensor, nor the source, nor the algorithm.
    let slot = |sensor, source| layout::Device {
        sensor,
        source,
        hardware: layout::Hardware::registry(1),
    };
    for (devices, algorithms) in [
        (&[slot(Sensor::PadLight, Source::First)][..], &[][..]),
        (&[slot(Sensor::Light, Source::Third)], &[]),
        (&[], &[LOG]),
    ] {
        let old = layout::Profile {
            devices,
            algorithms,
        };
        assert_eq!(
            ctrl.start(&NopHal, &mut region, old),
            Err(Error::Invalid(Invalid::Category))
        );
    }
    assert!(region.bytes().iter().all(|b| *b == 0x55));
    let mut short = HostDma::new([0u8; sm8850::BYTES - 1], BusAddr(0));
    assert_eq!(
        ctrl.start_sm8850(&NopHal, &mut short, EMPTY),
        Err(Error::Invalid(Invalid::Memory))
    );
}
#[test]
fn hardware_of_the_older_table() {
    let mut old = layout::Hardware::registry(4);
    old.sar_registers(&[(1, 2); 12]).unwrap();
    old.features[2] = 9;
    let new = Hardware::from(old);
    assert_eq!((new.name, new.irq), (4, 0xff));
    assert_eq!(new.parameters[..25], old.parameters);
    assert_eq!(new.parameters[25..], [0; 8]);
    assert_eq!(new.features[..old.features.len()], old.features);
}
#[test]
fn feedback_families() {
    let device = |id| event(id, [0; 5]).report();
    assert_eq!(device(3), Report::Device(Origin::Proximity, Reason::Memory));
    assert_eq!(device(503), Report::Device(Origin::Sar, Reason::Reset));
    assert_eq!(device(14), Report::Special(Origin::Proximity, 14));
    assert_eq!(device(112), Report::Special(Origin::Light, 112));
    assert_eq!(device(259), Report::Special(Origin::Accelerometer, 259));
    assert_eq!(device(411), Report::Special(Origin::Magnetic, 411));
    assert_eq!(device(904), Report::Gesture(Gesture::FreeFall));
    assert_eq!(device(10001), Report::Host(Host::Qmi));
    // The power records of SM4350 are not at their old places.
    for id in [0, 15, 600, 605, 607, 701, 845, 65535] {
        assert_eq!(device(id), Report::Other(id));
    }
    let Report::Active { on, island } = event(800, [1, 2, 3, 4, 0]).report() else {
        panic!()
    };
    assert_eq!((on.virtuals, on.physical), (1, 2));
    assert_eq!((island.virtuals, island.physical), (3, 4));
    assert_eq!(
        event(801, [1, 2, 3, 4, 0]).report(),
        Report::Rates {
            normal: 1,
            island: 2,
            load: 3,
            latency: 4
        }
    );
    assert_eq!(event(804, [6, 0, 0, 0, 0]).report(), Report::IslandExits(6));
    let Report::Power(power) = event(811, [0o51, 0o10, 0o21, 50, 2]).report() else {
        panic!()
    };
    assert_eq!((power.sensor, power.wake_rate), (1, 50));
    let first = Client {
        processor: Processor::Apps,
        delivery: Delivery::Wake,
    };
    let second = Client {
        processor: Processor::Other(5),
        delivery: Delivery::Defer,
    };
    assert_eq!(power.client(0), Some((first, 1)));
    assert_eq!(power.client(1), Some((second, 2)));
    assert_eq!(power.client(2), None);
}
#[test]
fn records_have_32_bytes() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let region = sim.alloc(sm8850::FEEDBACK_BYTES, 4);
    let mut ctrl = Controller::new(Config::LINUX);
    ctrl.listen(&sim).unwrap();
    let all = core::array::from_fn::<_, 109, _>(|i| event(i as u16, [-9, -1, 2, 3, -4]));
    let mut out = [Event::default(); 109];
    let count = sim.with_device(|d, cx| d.feedback_sm8850(cx, DMA_BASE, &all));
    assert_eq!(ctrl.receive(&sim, &region, count, &mut out).unwrap(), all);
    let count = sim.with_device(|d, cx| {
        d.inject(Injection::Count(110));
        d.feedback_sm8850(cx, DMA_BASE, &[])
    });
    assert_eq!(
        ctrl.receive(&sim, &region, count, &mut out),
        Err(Error::Device(Fault::Count(110)))
    );
    // Enough for a record of SM4350 only.
    let short = HostDma::new([0u8; 31], BusAddr(0));
    assert_eq!(
        ctrl.receive(&sim, &short, 1, &mut out),
        Err(Error::Invalid(Invalid::Memory))
    );
    let mut old = [feedback::Event::default()];
    assert!(ctrl.receive(&sim, &short, 1, &mut old).is_ok());
}
#[test]
fn both_items_through_smem() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let memory = sim.alloc(65536, 4096);
    sim.run_within(ms(1000), async {
        let mut smem = Smem::new(sim.mmio(), memory, SmemConfig::APPS).unwrap();
        sim.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 650));
        smem.start(&sim).await.unwrap();
        let table = smem
            .ensure(&sim, Target::Global, layout::ITEM, sm8850::BYTES)
            .await
            .unwrap();
        let events = smem
            .ensure(&sim, Target::Global, feedback::ITEM, sm8850::FEEDBACK_BYTES)
            .await
            .unwrap();
        let mut ctrl = Controller::new(Config::LINUX);
        let profile = Profile {
            devices: &[flicker()],
            algorithms: &[LOG],
        };
        ctrl.start_sm8850(&sim, &mut smem.view(table).unwrap(), profile)
            .unwrap();
        let one = event(804, [9, 0, 0, 0, 0]);
        let count = sim.with_device(|d, cx| d.feedback_sm8850(cx, events.bus_addr(), &[one]));
        let mut out = [Event::default()];
        let view = smem.view(events).unwrap();
        assert_eq!(ctrl.receive(&sim, &view, count, &mut out).unwrap(), [one]);
        ctrl.stop(&sim);
        // Ring the lock so that the audit sees the table before a doorbell.
        smem.get(&sim, Target::Global, layout::ITEM).await.unwrap();
        smem.stop(&sim);
    })
    .unwrap();
    let trace = sim.records();
    assert_eq!(audit::fences(&trace, TCSR).count(), 0);
    assert_eq!(audit::sync(&trace, TCSR).count(), 0);
}
#[test]
fn display_frames() {
    let blank = Frame::Panel(Panel::Blank, 0x1234).encode();
    assert_eq!(blank[..4], [0x0a, 0, 0x34, 0x12]);
    assert_eq!(blank[4..], [0; 28]);
    let shot = Frame::Screenshot(Screenshot {
        start: 1,
        end: 2,
        index: 3,
        kind: 4,
    });
    let raw = shot.encode();
    assert_eq!(
        (raw[0], raw[8], raw[16], raw[24], raw[28]),
        (16, 1, 2, 3, 4)
    );
    assert_eq!(Frame::parse(&raw), Ok(shot));
    for kind in 0..=u8::MAX {
        let mut raw = [0; 32];
        raw[0] = kind;
        match Frame::parse(&raw) {
            Ok(frame) => assert_eq!(frame.encode(), raw),
            Err(e) => {
                assert_eq!(e, Error::Unsupported(Unsupported::Panel(kind)));
                assert!(!matches!(kind, 1..=0x0b | 0x10 | 0x11));
            }
        }
    }
    assert!(Frame::parse(&raw[..4]).is_err());
}
#[test]
fn brightness_of_the_phone() {
    // brl_thrd = <1>, brl_l2h_thrd = <1>
    let phone = Bands::new(&[1], 1).unwrap();
    assert_eq!([0, 1, 2, 4000].map(|v| phone.quantize(v)), [0, 0, 2, 4000]);
    let steps = Bands::new(&[10, 20, 30], 0).unwrap();
    let sent = [0, 10, 11, 20, 30, 31, 4000].map(|v| steps.quantize(v));
    assert_eq!(sent, [9, 9, 19, 19, 29, 31, 31]);
    for bad in [&[][..], &[0], &[2, 2], &[1, 2, 3, 4, 5, 6, 7, 8]] {
        assert_eq!(Bands::new(bad, 1), Err(Error::Invalid(Invalid::Bands)));
    }
}
proptest! {
    /// Against the loop of ssc_interactive_set_brightness, which goes on
    /// with the changed value.
    #[test]
    fn quantize_matches_the_loop(
        edges in proptest::collection::btree_set(1u16..60, 1..=7),
        high in 0u16..70,
        value in 0u16..70,
    ) {
        let edges: Vec<u16> = edges.into_iter().collect();
        let mut now = value;
        for (i, &edge) in edges.iter().enumerate() {
            if now > high && high != 0 {
                break;
            }
            if i == 0 && now <= edge {
                now = edge - 1;
            } else if i == edges.len() - 1 && now > edge {
                now = edge + 1;
            } else if now <= edge && now > edges[i.max(1) - 1] {
                now = edge - 1;
            }
        }
        prop_assert_eq!(Bands::new(&edges, high).unwrap().quantize(value), now);
    }
}
