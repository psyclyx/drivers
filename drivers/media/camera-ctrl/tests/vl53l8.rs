//! ST SPI page isolation, result publication, transport interruption
//! and malformed ULD frames. All optical data are synthetic.
use camera_ctrl::{
    Error, Fault, Invalid, State, Unsupported, Wait,
    vl53l8::{Controller, Fields, Frame, Grid, Hit, Layout, TargetStatus, Zone},
};
use camera_ctrl_model::vl53l8::{Echo, Fault as Event, Model, ModelConfig, Report};
use hw::{
    Bound, Diag, Sleep,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{Client, Mode, Spi};
use spi_model::{Fault as Failure, SimSpi, TargetBus};

const CLIENT: Client = Client {
    cs: 6,
    mode: Mode::Mode3,
    max_hz: 1_000_000,
};
const ONCE: Bound = Bound::new(ms(0), ms(0));
const WAIT: Bound = Bound::new(ms(1), us(200));
fn compact() -> Layout {
    Layout::new(Grid::Four, 1, Fields::NONE).unwrap()
}
fn world(cfg: ModelConfig, limit: u16) -> (Sim<FlatRegs>, SimSpi, Controller) {
    let bus = SimSpi::new(TargetBus::default().with(CLIENT.cs, Model::new(cfg)));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        bus,
        Controller::new(CLIENT, limit, compact()).unwrap(),
    )
}
fn target(bus: &mut SimSpi) -> &mut Model {
    bus.bus.target(CLIENT.cs).unwrap()
}
fn raw(seq: u8) -> Vec<u8> {
    Report::new(compact(), seq, 0x9531 + u16::from(seq)).encode()
}

#[test]
fn reject_unencodable_requests_without_bus_effects() {
    for cfg in [
        Client {
            max_hz: 0,
            ..CLIENT
        },
        Client {
            max_hz: 3_000_001,
            ..CLIENT
        },
        Client {
            mode: Mode::Mode0,
            ..CLIENT
        },
    ] {
        assert!(matches!(
            Controller::new(cfg, 100, compact()),
            Err(Error::Invalid(Invalid::Target))
        ));
    }
    for limit in 0..4 {
        assert!(Controller::new(CLIENT, limit, compact()).is_err());
    }
    assert_eq!(
        Layout::new(Grid::Four, 1, Fields(1)),
        Err(Invalid::Mode.into())
    );
    for n in [0, 5, 255] {
        assert_eq!(
            Layout::new(Grid::Eight, n, Fields::FULL),
            Err(Invalid::Mode.into())
        );
    }
    let (s, mut b, mut r) = world(ModelConfig::default(), 4);
    let mut buf = [0xee; 128];
    assert_eq!(
        s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap_err(),
        Invalid::State.into()
    );
    assert_eq!(b.bus.messages.len(), 0);
    s.run(r.start(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(r.read(&mut b, &s, ONCE, &mut buf[..127]))
            .unwrap_err(),
        Invalid::Buffers {
            output: 128,
            scratch: 0
        }
        .into()
    );
    assert_eq!(
        s.run(r.read(&mut b, &s, Bound::new(ms(1), ms(0)), &mut buf))
            .unwrap_err(),
        Invalid::Interval.into()
    );
    assert_eq!(b.bus.messages.len(), 4);
    assert_eq!(buf, [0xee; 128]);
}

#[test]
fn identify_only_the_supported_revision_and_restore_bank() {
    for (cfg, result) in [
        (ModelConfig::default(), Ok(())),
        (
            ModelConfig {
                id: 0x51,
                revision: 12,
            },
            Err(Fault::Identity {
                expected: 0xf0,
                observed: 0x51,
            }
            .into()),
        ),
        (
            ModelConfig {
                id: 0xf0,
                revision: 2,
            },
            Err(Unsupported::RangeRevision(2).into()),
        ),
    ] {
        let (s, mut b, mut r) = world(cfg, 8);
        assert_eq!(s.run(r.start(&mut b, &s)), result);
        assert_eq!(
            r.state(),
            if result.is_ok() {
                State::Ready
            } else {
                State::Failed
            }
        );
        assert!(!r.page_pending());
        assert_eq!(target(&mut b).config(), &cfg);
        assert_eq!(target(&mut b).page(), 2);
        assert_eq!(target(&mut b).violations(), 0);
        assert_eq!(
            b.bus.messages,
            [
                (6, vec![255, 255, 0]),
                (6, vec![0, 0, 0]),
                (6, vec![0, 1, 0]),
                (6, vec![255, 255, 2])
            ]
        );
        s.run(r.stop(&mut b, &s)).unwrap();
        assert_eq!(b.bus.messages.len(), 4);
    }
}

#[test]
fn fail_every_probe_byte_and_retry_the_release() {
    for k in 0..12 {
        let (s, mut b, mut r) = world(ModelConfig::default(), 8);
        b.inject(Failure::FailAfter(k));
        assert_eq!(
            s.run(r.start(&mut b, &s)),
            Err(Fault::Spi(hw::Kind::Device).into())
        );
        assert_eq!(r.state(), State::Failed);
        assert_eq!(b.bus.active(), None);
        assert_eq!(r.page_pending(), k >= 9);
        assert_eq!(target(&mut b).page(), if k < 9 { 2 } else { 0 });
        if r.page_pending() {
            b.inject(Failure::FailAfter(2));
            assert!(s.run(r.stop(&mut b, &s)).is_err());
            assert!(r.page_pending());
        }
        s.run(r.start(&mut b, &s)).unwrap();
        assert_eq!(target(&mut b).page(), 2);
        assert_eq!(target(&mut b).violations(), 0);
        assert!(!r.page_pending());
    }
}

// Report completion strictly after the last CS edge.
struct Delayed(SimSpi);
impl Spi for Delayed {
    type Error = hw::Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [spi::Transfer<'_>],
    ) -> Result<(), Self::Error> {
        self.0.transfer(h, client, ops).await?;
        hw::wait::delay(h, us(10)).await;
        Ok(())
    }
}

#[test]
fn cancellation_at_each_probe_message_retains_the_page_release() {
    for cut in [5, 15, 25, 35] {
        let (s, b, mut r) = world(ModelConfig::default(), 64);
        let mut b = Delayed(b);
        assert!(s.run_within(us(cut), r.start(&mut b, &s)).is_none());
        assert!(r.page_pending());
        assert_eq!(r.state(), State::Applying);
        assert_eq!(target(&mut b.0).page(), if cut < 30 { 0 } else { 2 });
        s.run(r.stop(&mut b, &s)).unwrap();
        assert!(!r.page_pending());
        assert_eq!(r.state(), State::Stopped);
        assert_eq!(target(&mut b.0).page(), 2);
    }
}

#[test]
fn chunked_read_preserves_byte_offsets_and_surrounding_storage() {
    let (s, mut b, mut r) = world(ModelConfig::default(), 13);
    s.run(r.start(&mut b, &s)).unwrap();
    let wire = raw(33);
    target(&mut b).publish(wire.clone());
    let mut buf = [0xbd; 130];
    let frame = s.run(r.read(&mut b, &s, ONCE, &mut buf[1..])).unwrap();
    assert_eq!(frame.stream_count(), 33);
    assert_eq!(r.last(), Some(33));
    assert_eq!(frame.id(), 0x9552);
    assert_eq!(&buf[1..129], wire);
    assert_eq!([buf[0], buf[129]], [0xbd; 2]);
    let reads = &b.bus.messages[4..];
    assert_eq!(reads.len(), 12);
    assert_eq!(reads[0], (6, vec![0; 6]));
    assert_eq!(reads[11], (6, vec![0; 6]));
    for (i, (cs, msg)) in reads[1..11].iter().enumerate() {
        assert_eq!(*cs, CLIENT.cs);
        assert_eq!(&msg[..2], &((i * 13) as u16).to_be_bytes());
        assert_eq!(msg.len(), 2 + (128 - i * 13).min(13));
        assert!(msg[2..].iter().all(|v| *v == 0));
    }
    assert_eq!(target(&mut b).violations(), 0);
}

#[test]
fn readiness_wait_is_paced_and_advances_only_for_a_fresh_frame() {
    let (s, mut b, mut r) = world(ModelConfig::default(), 256);
    let mut buf = [0x31; 128];
    s.run(r.start(&mut b, &s)).unwrap();
    let before = s.now();
    assert!(
        matches!(s.run(r.read(&mut b,&s,WAIT,&mut buf)),Err(Error::Timeout{waiting_for:Wait::Value(0),timeout}) if timeout.last==Some(0xff00_0000))
    );
    assert_eq!(s.now().since(before), ms(1));
    assert_eq!(b.bus.messages.len(), 10);
    assert_eq!(buf, [0x31; 128]);
    let before = s.now();
    target(&mut b).inject(Event::ReplaceAfter(8, raw(254)));
    assert_eq!(
        s.run(r.read(&mut b, &s, WAIT, &mut buf))
            .unwrap()
            .stream_count(),
        254
    );
    assert_eq!(s.now().since(before), us(400));
    for data in [
        raw(254),
        raw(255),
        vec![0, 1, 5, 16],
        vec![0, 5, 4, 16],
        vec![0, 5, 5, 0],
    ] {
        target(&mut b).publish(data);
        let n = b.bus.messages.len();
        assert!(matches!(
            s.run(r.read(&mut b, &s, ONCE, &mut buf)),
            Err(Error::Timeout { .. })
        ));
        assert_eq!(b.bus.messages.len(), n + 1);
        assert_eq!(r.last(), Some(254));
    }
    target(&mut b).publish(raw(0));
    assert_eq!(
        s.run(r.read(&mut b, &s, ONCE, &mut buf))
            .unwrap()
            .stream_count(),
        0
    );
    assert_eq!(r.last(), Some(0));
    s.run(r.stop(&mut b, &s)).unwrap();
    assert_eq!(r.last(), None);
}

#[test]
fn early_mid_and_late_frame_changes_do_not_commit_the_counter() {
    let (s, mut b, mut r) = world(ModelConfig::default(), 8);
    let mut buf = [0; 128];
    s.run(r.start(&mut b, &s)).unwrap();
    for cut in [4, 5, 8, 16, 64, 128, 132] {
        target(&mut b).publish(raw(7));
        target(&mut b).inject(Event::ReplaceAfter(cut, raw(8)));
        assert_eq!(
            s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap_err(),
            Fault::RangeFrame.into(),
            "at {cut}"
        );
        assert_eq!(r.state(), State::Ready);
        assert_eq!(r.last(), None);
    }
    target(&mut b).inject(Event::Status(0x42));
    assert_eq!(
        s.run(r.read(&mut b, &s, WAIT, &mut buf)).unwrap_err(),
        Fault::RangeStatus(0x42).into()
    );
    target(&mut b).publish(raw(7));
    s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap();
    assert_eq!(r.last(), Some(7));
}

#[test]
fn interrupted_read_recovers_without_committing_the_new_result() {
    let (s, b, mut r) = world(ModelConfig::default(), 64);
    let mut b = Delayed(b);
    let mut buf = [0; 128];
    s.run(r.start(&mut b, &s)).unwrap();
    target(&mut b.0).publish(raw(21));
    s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap();
    target(&mut b.0).publish(raw(22));
    for cut in [5, 15, 25, 35] {
        assert!(
            s.run_within(us(cut), r.read(&mut b, &s, ONCE, &mut buf))
                .is_none()
        );
        assert_eq!(r.last(), Some(21));
        assert_eq!(r.state(), State::Applying);
        assert_eq!(
            s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap_err(),
            Invalid::State.into()
        );
        s.run(r.start(&mut b, &s)).unwrap();
    }
    for k in [0, 4, 6, 42, 75, 137, 139, 143] {
        b.0.inject(Failure::FailAfter(k));
        assert_eq!(
            s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap_err(),
            Fault::Spi(hw::Kind::Device).into()
        );
        assert_eq!(r.last(), Some(21));
        assert_eq!(r.state(), State::Failed);
        s.run(r.start(&mut b, &s)).unwrap();
    }
    s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap();
    assert_eq!(r.last(), Some(22));
}

#[test]
fn target_reads_high_and_adapter_removal_is_terminal() {
    let (s, mut b, mut r) = world(ModelConfig::default(), 4);
    target(&mut b).vanish();
    assert_eq!(
        s.run(r.start(&mut b, &s)),
        Err(Fault::Identity {
            expected: 240,
            observed: 255
        }
        .into())
    );
    let (s, mut b, mut r) = world(ModelConfig::default(), 4);
    s.run(r.start(&mut b, &s)).unwrap();
    target(&mut b).vanish();
    let mut buf = [0; 128];
    assert_eq!(
        s.run(r.read(&mut b, &s, WAIT, &mut buf)).unwrap_err(),
        Fault::RangeStatus(255).into()
    );
    b.vanish();
    assert_eq!(
        s.run(r.read(&mut b, &s, ONCE, &mut buf)).unwrap_err(),
        Error::Gone
    );
    assert_eq!(r.state(), State::Gone);
    assert_eq!(s.run(r.stop(&mut b, &s)), Err(Error::Gone));
    assert_eq!(s.run(r.start(&mut b, &s)), Err(Error::Gone));
}

#[test]
fn fixed_wire_vector_preserves_lanes_sign_and_empty_slots() {
    let mut bytes = [0; 128];
    bytes[..4].copy_from_slice(&[4, 5, 0x85, 0x11]);
    bytes[10..12].copy_from_slice(&[0xa2, 0x04]);
    bytes[16..20].copy_from_slice(&[0x54, 0xb4, 0, 0xc0]);
    bytes[31] = 0xf7;
    bytes[32..36].copy_from_slice(&[0x54, 0xc0, 0, 0x40]);
    bytes[40..48].copy_from_slice(&[0xdb, 0x84, 1, 1, 1, 0, 1, 1]);
    bytes[60..72].copy_from_slice(&[
        0xdf, 0x44, 1, 2, 0x12, 0x34, 0xff, 0xfe, 0x80, 0, 0x7f, 0xff,
    ]);
    bytes[96..104].copy_from_slice(&[0xe0, 0x84, 1, 1, 13, 255, 9, 5]);
    bytes[126..].copy_from_slice(&[0xa2, 0x04]);
    let f = Frame::parse(compact(), &bytes).unwrap();
    assert_eq!(f.id(), 0x04a2);
    assert_eq!(f.temperature(), -9);
    assert_eq!(f.hit(0, 0).unwrap().distance_q2, -2);
    assert_eq!(f.hit(0, 0).unwrap().status, 5);
    assert_eq!(f.hit(1, 0).unwrap().distance_q2, 0x1234);
    assert_eq!(f.hit(1, 0).unwrap().status, 9);
    assert_eq!(f.hit(2, 0), None);
    assert_eq!(f.hit(3, 0).unwrap().distance_q2, i16::MIN);
    assert_eq!(f.hit(3, 0).unwrap().status, 13);
    assert_eq!(f.zone(usize::MAX), None);
    assert_eq!(f.hit(3, usize::MAX), None);
    assert_eq!(f.motion(), None);
}

#[test]
fn malformed_frames_reject_each_header_field_and_target_overflow() {
    let bytes = raw(2);
    for n in 0..bytes.len() {
        assert_eq!(
            Frame::parse(compact(), &bytes[..n]).unwrap_err(),
            Invalid::Length(n).into()
        );
    }
    for start in [16, 32, 40, 60, 96] {
        for i in 0..4 {
            let mut broken = bytes.clone();
            broken[start + i] ^= 0x81;
            assert!(
                matches!(Frame::parse(compact(),&broken),Err(Error::Unsupported(Unsupported::RangeBlock{offset,..})) if offset==start)
            );
        }
    }
    for i in [10, 11, 126, 127] {
        let mut broken = bytes.clone();
        broken[i] ^= 1;
        assert_eq!(
            Frame::parse(compact(), &broken).unwrap_err(),
            Fault::RangeFrame.into()
        );
    }
    let mut broken = bytes;
    broken[59] = 2;
    assert_eq!(
        Frame::parse(compact(), &broken).unwrap_err(),
        Fault::RangeCount { zone: 12, count: 2 }.into()
    );
    broken[..4].copy_from_slice(&[4, 5, 5, 0x90]);
    assert_eq!(
        Frame::parse(compact(), &broken).unwrap_err(),
        Fault::RangeStatus(5).into()
    );
}

fn optional(mask: u8) -> Fields {
    Fields::ALL
        .iter()
        .enumerate()
        .fold(Fields::NONE, |selected, (i, (field, _, _))| {
            if mask & (1 << i) == 0 {
                selected
            } else {
                selected | *field
            }
        })
}

#[test]
fn all_public_output_combinations_and_geometry_extremes() {
    assert_eq!(compact().bytes(), 128);
    assert_eq!(
        Layout::new(Grid::Eight, 4, Fields::FULL).unwrap().bytes(),
        3364
    );
    for grid in [Grid::Four, Grid::Eight] {
        for targets in 1..=4 {
            for mask in 0..64 {
                let layout = Layout::new(grid, targets, optional(mask)).unwrap();
                let mut report = Report::new(layout, 42, 0x038e);
                let last = layout.zones() - 1;
                report.zones[last].count = targets;
                report.zones[last].echoes[usize::from(targets) - 1].distance = 2025;
                let raw = report.encode();
                assert_eq!(raw.len(), layout.bytes());
                let frame = Frame::parse(layout, &raw).unwrap();
                assert_eq!(frame.layout(), layout);
                assert_eq!(
                    frame
                        .hit(last, usize::from(targets) - 1)
                        .unwrap()
                        .distance_q2,
                    2025
                );
                assert_eq!(frame.hit(last, usize::from(targets)), None);
            }
        }
    }
}

proptest! {
    #[test]
    fn native_zone_and_return_precision(
        wide in any::<bool>(),capacity in 1u8..5,mask in 0u8..64,z in 0usize..64,
        i in 0usize..4, count in 0u8..255,id in any::<u16>(),temp in any::<i8>(),
        signal in any::<u32>(),ambient in any::<u32>(),spads in any::<u32>(),
        sigma in any::<u16>(),distance in any::<i16>(),status in any::<u8>(),
        reflectance in any::<u8>()) {
        let fields=optional(mask);
        let layout=Layout::new(if wide {Grid::Eight}else{Grid::Four},capacity,fields).unwrap();
        let zone=z%layout.zones();
        let slot=i%usize::from(capacity);
        let mut report=Report::new(layout,count,id);
        report.temperature=temp;
        report.zones[zone].count=capacity;
        report.zones[zone].spads=spads;
        report.zones[zone].ambient=ambient;
        report.zones[zone].echoes[slot]=Echo{status,distance,signal,reflectance,sigma};
        report.motion=core::array::from_fn(|i|(i as u8)^count);
        let raw=report.encode();
        let frame=Frame::parse(layout,&raw).unwrap();
        prop_assert_eq!((frame.stream_count(),frame.id(),frame.temperature()),(count,id,temp));
        prop_assert_eq!(frame.zone(zone),Some(Zone{
            count:capacity,
            ambient_q11:fields.contains(Fields::AMBIENT).then_some(ambient),
            spads:fields.contains(Fields::SPADS).then_some(spads),
        }));
        prop_assert_eq!(frame.hit(zone,slot),Some(Hit{
            distance_q2:distance,
            status,
            signal_q11:fields.contains(Fields::SIGNAL).then_some(signal),
            reflectance_q1:fields.contains(Fields::REFLECTANCE).then_some(reflectance),
            sigma_q7:fields.contains(Fields::SIGMA).then_some(sigma),
        }));
        prop_assert_eq!(frame.motion().map(|m|m.wire()),fields.contains(Fields::MOTION).then_some(&report.motion));
        prop_assert_eq!(TargetStatus::from_raw(status).map(|s|s as u8),(status<=13||status==255).then_some(status));
        if let Some(motion)=frame.motion() {
            let raw=&report.motion;
            let native=|i:usize| u32::from_be_bytes(raw[i..i+4].try_into().unwrap());
            prop_assert_eq!(motion.global(),[native(0),native(4)]);
            prop_assert_eq!((motion.status(),motion.detected(),motion.aggregates()),(raw[11],raw[10],raw[9]));
            prop_assert_eq!(motion.level(z),(z<32).then(||native(12+4*z)));
            prop_assert_eq!(motion.level(usize::MAX),None);
        }
        prop_assert_eq!(frame.hit(zone^1,slot),None);
    }

    #[test]
    fn arbitrary_split_read_with_full_result(
        capacity in 1u8..5,seq in 0u8..255, limit in 4u16..4096,id in any::<u16>()) {
        let (sim,mut bus,_)=world(ModelConfig::default(),limit);
        let layout=Layout::new(Grid::Eight,capacity,Fields::FULL).unwrap();
        let mut reader=Controller::new(CLIENT,limit,layout).unwrap();
        sim.run(reader.start(&mut bus,&sim)).unwrap();
        let raw=Report::new(layout,seq,id).encode();
        target(&mut bus).publish(raw.clone());
        let mut buf=vec![0xa5;layout.bytes()];
        let frame=sim.run(reader.read(&mut bus,&sim,ONCE,&mut buf)).unwrap();
        prop_assert_eq!(frame.id(),id);
        prop_assert_eq!(reader.last(),Some(seq));
        prop_assert_eq!(buf,raw);
        prop_assert_eq!(target(&mut bus).violations(),0);
        prop_assert_eq!(bus.bus.messages.len(),6+layout.bytes().div_ceil(usize::from(limit)));
    }
}
