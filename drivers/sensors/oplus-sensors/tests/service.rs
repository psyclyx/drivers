//! Sensor profile validation, delivered counts, selectors and panel changes.
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma, time::ms};
use oplus_sensors::{
    Config, Controller, Error, Fault, Invalid, State, Wait,
    feedback::{
        self, Active, Client, Delivery, Device as Origin, Event, Gesture, Host, Power, Processor,
        Reason, Report,
    },
    layout::{self, Device, Hardware, LightFeature, Profile, Sensor, Source, Virtual},
    panel::{Bands, Frame, Panel},
};
use oplus_sensors_model::{Fault as Injection, Model, Updating};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const EMPTY: Profile<'static> = Profile {
    devices: &[],
    algorithms: &[],
};
const LIGHT: Device = Device {
    sensor: Sensor::Light,
    source: Source::First,
    hardware: Hardware::registry(1),
};
fn ctrl() -> Controller {
    Controller::new(Config::LINUX)
}
fn event(id: u16) -> Event {
    Event {
        id,
        count: 456,
        details: [1, 5, -3],
    }
}
#[test]
fn publish_sparse_and_protect_neighbors() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut region = sim.alloc(layout::BYTES + 8, 4);
    region.write_bytes(0, &[0x55; layout::BYTES + 8]);
    let mut first = LIGHT;
    first.hardware.features[LightFeature::Factor as usize] = 42;
    let mut second = Device {
        source: Source::Second,
        ..LIGHT
    };
    second.hardware.bus = 9;
    second.hardware.irq = 27;
    second.hardware.parameters[24] = -300;
    let devices = [first, second];
    let algorithms = [
        Virtual::ambient(5, 25, 1),
        Virtual::pickup(true, 9),
        Virtual::fingerprint(6),
        Virtual::fusion(19),
    ];
    let profile = Profile {
        devices: &devices,
        algorithms: &algorithms,
    };
    let mut client = ctrl();
    assert_eq!(client.state(), State::Attached);
    client.start(&sim, &mut region, profile).unwrap();
    assert_eq!(client.state(), State::Running);
    assert_eq!(
        client.start(&sim, &mut region, EMPTY),
        Err(Error::Invalid(Invalid::State))
    );
    sim.with_device(|_, cx| {
        for dev in devices {
            assert_eq!(
                Model::sensor(cx, DMA_BASE, dev.sensor, dev.source),
                dev.hardware
            );
        }
        for item in algorithms {
            assert_eq!(Model::algorithm(cx, DMA_BASE, item.algorithm), item);
        }
        let raw = cx.bus().region(DMA_BASE);
        assert!(raw[..Sensor::Light.offset()].iter().all(|b| *b == 0));
        assert_eq!(&raw[layout::BYTES..], &[0x55; 8]);
    });
    client.stop(&sim);
    client.start(&sim, &mut region, EMPTY).unwrap();
    sim.with_bus(|bus| {
        assert!(
            bus.region(DMA_BASE)[..layout::BYTES]
                .iter()
                .all(|v| *v == 0)
        );
    });
}
#[test]
fn invalid_profiles_are_transactional() {
    let mut client = ctrl();
    let mut region = HostDma::new([0x55; layout::BYTES], BusAddr(0));
    let same = Profile {
        devices: &[LIGHT, LIGHT],
        ..EMPTY
    };
    let clash = Profile {
        algorithms: &[Virtual::fusion(1), Virtual::fusion(2)],
        ..EMPTY
    };
    for profile in [same, clash] {
        assert_eq!(
            client.start(&NopHal, &mut region, profile),
            Err(Error::Invalid(Invalid::Slot))
        );
    }
    assert!(region.bytes().iter().all(|v| *v == 0x55));
    let mut short = HostDma::new([0x77; layout::BYTES - 1], BusAddr(0));
    assert_eq!(
        client.start(&NopHal, &mut short, EMPTY),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert_eq!(client.state(), State::Attached);
}
#[test]
fn register_pair_limits() {
    let mut hw = Hardware::registry(4);
    hw.proximity_registers(&[(3, 5); 4]).unwrap();
    assert_eq!(hw.registers, [8, 3, 5, 3, 5, 3, 5, 3, 5, 0]);
    let before = hw;
    assert!(hw.proximity_registers(&[(9, 1); 5]).is_err());
    assert_eq!(before, hw);
    hw.sar_offsets(&[(-10, 8), (2, 33)]).unwrap();
    assert_eq!(hw.registers, [-10, 2, 0, 0, 0, 8, 33, 0, 0, 0]);
    assert!(hw.sar_offsets(&[(1, 2); 6]).is_err());
    hw.sar_registers(&[(1, 2); 12]).unwrap();
    assert_eq!(&hw.parameters[22..], &[1, 2, 0]);
    assert!(hw.sar_registers(&[(2, 3); 13]).is_err());
}
#[test]
fn decode_every_feedback_family() {
    assert_eq!(
        event(1).report(),
        Report::Device(Origin::Proximity, Reason::Initialization)
    );
    assert_eq!(
        event(8).report(),
        Report::Device(Origin::Proximity, Reason::Calibration)
    );
    assert_eq!(
        event(101).report(),
        Report::Device(Origin::Light, Reason::Bus)
    );
    assert_eq!(
        event(503).report(),
        Report::Device(Origin::Sar, Reason::Reset)
    );
    assert_eq!(
        event(600).report(),
        Report::Active(Active::PROXIMITY | Active::LIGHT)
    );
    let Report::Power(power) = event(605).report() else {
        panic!()
    };
    assert_eq!(power.device, Origin::Light);
    assert_eq!(
        power.client(0),
        Some(Client {
            processor: Processor::Apps,
            delivery: Delivery::Other(5)
        })
    );
    assert_eq!(power.client(8), None);
    assert_eq!(event(607).report(), Report::Rates(1, 5));
    assert_eq!(event(608).report(), Report::SleepRatio);
    assert_eq!(event(704).report(), Report::Gesture(Gesture::FreeFall));
    let Report::Available(list) = event(1000).report() else {
        panic!()
    };
    assert_eq!((list.virtuals, list.physical), (1, 5));
    assert_eq!(event(10001).report(), Report::Host(Host::Qmi));
    for unknown in [0, 9, 108, 609, 65535] {
        assert_eq!(event(unknown).report(), Report::Other(unknown));
    }
}
#[test]
fn notification_count_bounds_and_alignment() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let region = sim.alloc(feedback::BYTES, 4);
    let mut client = ctrl();
    let mut out = [Event::default(); 109];
    assert!(client.receive(&sim, &region, 0, &mut out).is_err());
    client.listen(&sim).unwrap();
    let values = core::array::from_fn::<_, 109, _>(|i| event((i + 100) as u16));
    let count = sim.with_device(|d, cx| d.feedback(cx, DMA_BASE, &values));
    assert_eq!(
        client.receive(&sim, &region, count, &mut out).unwrap(),
        values
    );
    let count = sim.with_device(|d, cx| {
        d.inject(Injection::Count(110));
        d.feedback(cx, DMA_BASE, &[])
    });
    assert_eq!(
        client.receive(&sim, &region, count, &mut out),
        Err(Error::Device(Fault::Count(110)))
    );
    assert_eq!(
        client.receive(&sim, &region, 2, &mut out[..1]),
        Err(Error::Invalid(Invalid::Storage))
    );
    let short = HostDma::new([0; 19], BusAddr(0));
    assert_eq!(
        client.receive(&sim, &short, 1, &mut out),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert_eq!(client.receive(&sim, &short, 0, &mut out).unwrap().len(), 0);
    assert_eq!(out, values);
}
#[test]
fn unstable_master_times_out() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut client = ctrl();
    client.listen(&sim).unwrap();
    let stable = Updating::new(sim.alloc(32, 8), 5);
    assert_eq!(sim.run(client.master(&sim, &stable)).unwrap().count, 5);
    let busy = Updating::new(sim.alloc(32, 8), u32::MAX);
    let r = sim.run_within(ms(10), client.master(&sim, &busy)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Master,
            ..
        })
    ));
    assert_eq!(
        sim.run(client.master(&sim, &sim.alloc(31, 8))),
        Err(Error::Invalid(Invalid::Memory))
    );
    let raw = HostDma::new([0; 32], BusAddr(0));
    let future = client.master(&NopHal, &raw);
    hw::testing::assert_send(&future);
    println!("master {}", size_of_val(&future));
}
#[test]
fn panel_hold_and_backpressure() {
    let bands = Bands::new([10, 20, 30], 45, 80).unwrap();
    let mut panel = Panel::new(bands);
    assert!(Bands::new([0, 5, 6], 9, 10).is_err());
    assert!(Bands::new([1, 4, 3], 6, 9).is_err());
    let first = panel.brightness(12).unwrap();
    assert_eq!(first, Frame::Brightness(19));
    assert_eq!(panel.brightness(15), Some(first));
    panel.accepted(first);
    assert_eq!(panel.brightness(15), None);
    assert_eq!(panel.brightness(20), Some(Frame::Brightness(29)));
    assert_eq!(panel.brightness(30), None);
    assert_eq!(panel.brightness(44), None);
    assert_eq!(panel.brightness(45), Some(Frame::Brightness(80)));
    let mode = panel.mode(1).unwrap();
    assert_eq!(mode.encode(), [1, 0, 1, 0]);
    panel.accepted(mode);
    assert_eq!(panel.mode(1), None);
    assert!(Frame::parse(&[0; 3]).is_err());
    assert!(Frame::parse(&[3; 4]).is_err());
}
proptest! {
 #[test]
 fn arbitrary_event(id in any::<u16>(),padding in any::<u16>(),count in any::<u32>(),details in any::<[i32;3]>()){
 let mut data=[0;20];
 data[..2].copy_from_slice(&id.to_le_bytes());
 data[2..4].copy_from_slice(&padding.to_le_bytes());
 data[4..8].copy_from_slice(&count.to_le_bytes());
 for (chunk,n) in data[8..].as_chunks_mut::<4>().0.iter_mut().zip(details){chunk.copy_from_slice(&n.to_le_bytes());}
 let raw=Event::parse(&data,0).unwrap();
 prop_assert_eq!(raw,Event{id,count,details});
 prop_assert!(Event::parse(&data,usize::MAX).is_none());
 if let Report::Other(n)=raw.report(){prop_assert_eq!(n,id);}
 }
 #[test]
 fn every_power_slot(proc in any::<u32>(),mode in any::<u32>(),i in 0usize..8){
 let power=Power{device:Origin::Light,processors:proc,delivery:mode,wake_rate:0};
 let value=power.client(i).unwrap();
 let source=(proc>>(3*i))&7;
 let delivery=(mode>>(3*i))&7;
 prop_assert_eq!(value.processor==Processor::Apps,source==1);
 prop_assert_eq!(value.delivery==Delivery::Wake,delivery==0);
 }
 #[test]
 fn panel_roundtrip(n in any::<u16>(),pad in any::<u8>()){
 for frame in [Frame::DcMode(n),Frame::Brightness(n)]{
 let mut data=frame.encode();data[1]=pad;
 prop_assert_eq!(Frame::parse(&data),Ok(frame));
 }
 }
}

#[test]
fn feedback_pending_during_restart_cannot_sync_reused_item() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let item = s.alloc(feedback::BYTES, 4);
    let mut profile = s.alloc(layout::BYTES, 4);
    let mut c = ctrl();
    let mut out = [Event::default()];
    assert!(c.notify(1).is_err());
    c.listen(&s).unwrap();
    let n = s.with_device(|d, cx| d.feedback(cx, DMA_BASE, &[event(4)]));
    let old = c.notify(n).unwrap();
    assert_eq!(old.count(), 1);
    c.stop(&s);
    assert_eq!(
        c.receive_checked(&s, &item, old, &mut out),
        Err(Error::Gone)
    );
    let malformed = Profile {
        devices: &[LIGHT, LIGHT],
        ..EMPTY
    };
    assert!(c.start(&s, &mut profile, malformed).is_err());
    assert_eq!(old.generation(), c.generation());
    c.start(&s, &mut profile, EMPTY).unwrap();
    let n = s.with_device(|d, cx| d.feedback(cx, DMA_BASE, &[event(104)]));
    assert_eq!(
        c.notify(usize::MAX),
        Err(Error::Device(Fault::Count(usize::MAX)))
    );
    let new = c.notify(n).unwrap();
    assert_eq!(old.count(), new.count());
    assert_ne!(old.generation(), new.generation());
    let records = s.records().len();
    assert_eq!(
        c.receive_checked(&s, &item, old, &mut out),
        Err(Error::Gone)
    );
    assert_eq!(s.records().len(), records);
    assert_eq!(out, [Event::default()]);
    assert_eq!(
        c.receive_checked(&s, &item, new, &mut out).unwrap(),
        &[event(104)]
    );
    c.stop(&s);
    c.listen(&s).unwrap();
    assert_eq!(
        c.receive_checked(&s, &item, new, &mut out),
        Err(Error::Gone)
    );
}
#[test]
fn replay_accepted_panel_state_in_the_hold_band() {
    let mut panel = Panel::new(Bands::new([10, 20, 30], 45, 80).unwrap());
    assert_eq!(panel.invalidate(), [None, None]);
    let accepted = [panel.mode(1).unwrap(), panel.brightness(14).unwrap()];
    for frame in accepted {
        panel.accepted(frame);
    }
    assert_eq!(panel.brightness(55), Some(Frame::Brightness(80)));
    let snapshot = panel.invalidate();
    assert_eq!(snapshot, accepted.map(Some));
    assert_eq!(panel.brightness(34), None);
    assert_eq!(panel.mode(1), Some(accepted[0]));
    assert_eq!(panel.brightness(12), Some(accepted[1]));
    panel.accepted(accepted[0]);
    assert_eq!(panel.mode(1), None);
    assert_eq!(panel.brightness(12), Some(accepted[1]));
    panel.accepted(accepted[1]);
    assert_eq!(panel.brightness(12), None);
    assert_eq!(panel.invalidate(), snapshot);
}
