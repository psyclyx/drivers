//! Direct service vectors, leases and structured report consumer.
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use proptest::prelude::*;
use qcom_see::{
    Command as Sensor, Error, Fault, Invalid, Rate, Request, Suid, Unsupported,
    direct::{
        Buffer, Change, Channel, Command, Format, Id, Latency, Method, RECORD, Read, Reply, Report,
        Slot, State, Stream, Token,
    },
};
use qcom_see_model::direct::Model;
use sim::DMA_BASE;
const UID: Suid = Suid {
    low: 1001,
    high: 2002,
};
const TOKEN: Token = Token {
    handle: 28,
    kind: 1,
};
const ID: Id = Id {
    calibrated: false,
    ..Id::new(UID)
};
const BUFFER: Buffer = Buffer::structured(17, 424);
fn stream() -> Stream<'static> {
    let req = Request::new(UID, Sensor::Stream(Rate::millihertz(100_000).unwrap()));
    Stream {
        calibrated: false,
        ..Stream::new(req, Some(TOKEN))
    }
}
fn command(change: Change<'_>) -> Command<'_> {
    Command::Configure(change)
}
fn execute(c: &mut Channel<'_>, peer: &mut Model, op: Command<'_>) -> qcom_see::Result<()> {
    let mut data = [0; 128];
    let call = c.prepare(&NopHal, op, &mut data)?;
    c.submit(&NopHal, call.ticket)?;
    let reply = peer.call(call.method, call.payload).unwrap();
    c.complete(&NopHal, call.ticket, reply)
}
fn ready(c: &mut Channel<'_>, peer: &mut Model) {
    execute(c, peer, Command::Create).unwrap();
    execute(c, peer, command(Change::Set(stream()))).unwrap();
}
#[test]
fn reference_protobuf() {
    // protoc 36.2 --encode, sns_direct_channel.proto.
    let mut data = [0; 128];
    let n = BUFFER.encode(&mut data).unwrap();
    assert_eq!(
        &data[..n],
        b"\x0a\x0a\x0d\x11\x00\x00\x00\x15\xa8\x01\x00\x00\x10\x00\x18\x01"
    );
    let n = Change::Set(stream())
        .encode(Format::Structured, &mut data)
        .unwrap();
    assert_eq!(&data[..n],b"\xa2\x06\x34\x0d\x01\x02\x00\x00\x12\x18\x0a\x12\x09\xe9\x03\x00\x00\x00\x00\x00\x00\x11\xd2\x07\x00\x00\x00\x00\x00\x00\x10\x00\x18\x01\x1a\x07\x12\x05\x0d\x00\x00\xc8\x42\x22\x0a\x0d\x1c\x00\x00\x00\x15\x01\x00\x00\x00");
    let n = Change::Remove(ID)
        .encode(Format::Structured, &mut data)
        .unwrap();
    assert_eq!(&data[..n],b"\xaa\x06\x1a\x0a\x18\x0a\x12\x09\xe9\x03\x00\x00\x00\x00\x00\x00\x11\xd2\x07\x00\x00\x00\x00\x00\x00\x10\x00\x18\x01");
    let n = Change::Offset(-3)
        .encode(Format::Structured, &mut data)
        .unwrap();
    assert_eq!(
        &data[..n],
        b"\xb2\x06\x09\x09\xfd\xff\xff\xff\xff\xff\xff\xff"
    );
    let latency=b"\x09\x25\x22\x00\x00\x00\x00\x00\x00\x11\x34\x94\x35\x77\x00\x00\x00\x00\x1d\xf4\x01\x00\x00\x25\x40\x00\x00\x00";
    let report = Latency::parse(latency).unwrap();
    assert_eq!(
        report,
        Latency {
            samples: 8741,
            slowest_ns: 2_000_000_052,
            maximum_us: 500,
            average_us: 64
        }
    );
    for end in 0..latency.len() {
        assert!(Latency::parse(&latency[..end]).is_err());
    }
}

#[test]
fn map_preflight_and_clearing() {
    let mut dma = HostDma::new([0xa5; 432], DMA_BASE);
    let slots = &mut [Slot::EMPTY; 1];
    for bad in [
        Buffer::structured(0, 424),
        Buffer::structured(-1, 424),
        Buffer::structured(17, 103),
        Buffer::structured(17, 433),
    ] {
        assert!(Channel::new(&mut dma, &NopHal, bad, slots).is_err());
    }
    assert!(Channel::new(&mut dma, &NopHal, BUFFER, &mut []).is_err());
    for addr in [BusAddr(5), BusAddr(u64::MAX - 7)] {
        let mut other = HostDma::new([0; 432], addr);
        assert!(Channel::new(&mut other, &NopHal, BUFFER, slots).is_err());
    }
    assert_eq!(dma.bytes(), [0xa5; 432]);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    assert!(c.can_unmap());
    assert_eq!(dma.bytes()[..424], [0; 424]);
    assert_eq!(dma.bytes()[424..], [0xa5; 8]);
    assert_eq!(c.read(&dma, &NopHal), Err(Error::Invalid(Invalid::State)));
    let mut peer = Model::default();
    ready(&mut c, &mut peer);
    let unbound = HostDma::new([0; 424], BusAddr(DMA_BASE.0 + 8));
    let short = HostDma::new([0; 416], DMA_BASE);
    assert_eq!(
        c.read(&unbound, &NopHal),
        Err(Error::Invalid(Invalid::Mapping))
    );
    assert_eq!(
        c.read(&short, &NopHal),
        Err(Error::Invalid(Invalid::Mapping))
    );
}
#[test]
fn ambiguous_create_stays_pinned() {
    let slots = &mut [Slot::EMPTY; 2];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    assert_eq!(
        c.prepare(&NopHal, Command::Create, &mut [0; 3]),
        Err(Error::Invalid(Invalid::Storage))
    );
    let mut scratch = [0; 64];
    let old = c
        .prepare(&NopHal, Command::Create, &mut scratch)
        .unwrap()
        .ticket;
    assert_eq!(c.state(), State::Prepared);
    c.cancel_unsent(&NopHal, old).unwrap();
    let call = c.prepare(&NopHal, Command::Create, &mut scratch).unwrap();
    assert_eq!(call.method, Method::Create);
    assert_eq!(c.submit(&NopHal, old), Err(Error::Invalid(Invalid::Ticket)));
    c.submit(&NopHal, call.ticket).unwrap();
    assert_eq!(c.pending(), Some(call.ticket));
    assert!(c.cancel_unsent(&NopHal, call.ticket).is_err());
    assert!(c.prepare(&NopHal, Command::Create, &mut [0; 128]).is_err());
    assert_eq!(
        c.complete(&NopHal, old, Reply::Created(34)),
        Err(Error::Invalid(Invalid::Ticket))
    );
    assert_eq!(c.state(), State::Waiting);
    assert_eq!(
        c.complete(&NopHal, call.ticket, Reply::Accepted),
        Err(Error::Device(Fault::Sequence))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(!c.can_unmap());
    c.after_reset(&NopHal);
    assert_eq!(c.state(), State::Stopped);
    assert!(c.can_unmap());
}
#[test]
fn commit_and_reject_stream_changes() {
    let slots = &mut [Slot::EMPTY; 2];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    let mut peer = Model {
        reject: Some(10),
        ..Model::default()
    };
    assert_eq!(
        execute(&mut c, &mut peer, Command::Create),
        Err(Error::Device(Fault::Rejected(10)))
    );
    assert!(c.can_unmap());
    ready(&mut c, &mut peer);
    assert_eq!(c.handle(), Some(peer.channel.unwrap().handle));
    assert!(!c.can_unmap());
    assert_eq!(c.streams().count(), 1);
    assert_eq!(peer.streams[0].id, ID);
    assert_eq!(peer.streams[0].payload, [0x0d, 0, 0, 0xc8, 0x42]);
    execute(&mut c, &mut peer, command(Change::Offset(-4))).unwrap();
    assert_eq!((c.offset(), peer.offset), (-4, -4));
    let mut second = stream();
    second.calibrated = true;
    assert_eq!(
        execute(&mut c, &mut peer, command(Change::Set(second))),
        Err(Error::Invalid(Invalid::Request))
    );
    second.token = Some(Token {
        handle: 29,
        ..TOKEN
    });
    execute(&mut c, &mut peer, command(Change::Set(second))).unwrap();
    assert_eq!(c.streams().count(), 2);
    let mut third = second;
    third.resampled = false;
    third.token = Some(Token {
        handle: 37,
        ..TOKEN
    });
    assert_eq!(
        execute(&mut c, &mut peer, command(Change::Set(third))),
        Err(Error::Invalid(Invalid::Storage))
    );
    second.request.command = Sensor::OnChange;
    execute(&mut c, &mut peer, command(Change::Set(second))).unwrap();
    assert_eq!(peer.streams[1].message, 514);
    assert_eq!(c.streams().count(), 2);
    assert_eq!(
        execute(&mut c, &mut peer, Command::Delete),
        Err(Error::Invalid(Invalid::Busy))
    );
    peer.reject = Some(77);
    assert_eq!(
        execute(&mut c, &mut peer, command(Change::Remove(ID))),
        Err(Error::Device(Fault::Rejected(77)))
    );
    assert_eq!(c.streams().count(), 2);
    for id in [ID, second.id()] {
        execute(&mut c, &mut peer, command(Change::Remove(id))).unwrap();
        assert_eq!(
            execute(&mut c, &mut peer, command(Change::Remove(id))),
            Err(Error::Invalid(Invalid::Stream))
        );
    }
    peer.reject = Some(92);
    assert!(execute(&mut c, &mut peer, Command::Delete).is_err());
    assert!(!c.can_unmap());
    execute(&mut c, &mut peer, Command::Delete).unwrap();
    assert!(c.can_unmap());
    assert_eq!(peer.channel, None);
}
#[test]
fn rejects_nonstandard_policy_and_unroutable_streams() {
    let mut data = [0; 128];
    for sensor in [
        Sensor::Disable,
        Sensor::Flush,
        Sensor::ResetCalibration,
        Sensor::Attributes,
    ] {
        let s = Stream::new(Request::new(UID, sensor), Some(TOKEN));
        assert!(
            Change::Set(s)
                .encode(Format::Structured, &mut data)
                .is_err()
        );
    }
    for token in [
        None,
        Some(Token { kind: 0, ..TOKEN }),
        Some(Token {
            handle: -1,
            ..TOKEN
        }),
    ] {
        let s = Stream { token, ..stream() };
        assert!(
            Change::Set(s)
                .encode(Format::Structured, &mut data)
                .is_err()
        );
    }
    let mut s = stream();
    s.request.policy.defer = &[23];
    assert!(
        Change::Set(s)
            .encode(Format::Structured, &mut data)
            .is_err()
    );
    assert!(
        Change::Set(stream())
            .encode(Format::Generic, &mut data)
            .is_err()
    );
    assert!(
        Change::Remove(Id::new(Suid::DIRECTORY))
            .encode(Format::Structured, &mut data)
            .is_err()
    );
}

#[test]
fn one_generic_stream() {
    let slots = &mut [Slot::EMPTY; 2];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(
        &mut dma,
        &NopHal,
        Buffer {
            format: Format::Generic,
            ..BUFFER
        },
        slots,
    )
    .unwrap();
    let mut peer = Model::default();
    execute(&mut c, &mut peer, Command::Create).unwrap();
    let mut s = Stream {
        token: None,
        ..stream()
    };
    execute(&mut c, &mut peer, command(Change::Set(s))).unwrap();
    s.calibrated = true;
    assert_eq!(
        execute(&mut c, &mut peer, command(Change::Set(s))),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        c.read(&dma, &NopHal),
        Err(Error::Unsupported(Unsupported::Reporting))
    );
    c.lost(&NopHal);
    assert_eq!(c.streams().count(), 1);
    c.after_reset(&NopHal);
    assert_eq!(c.streams().count(), 0);
}
#[test]
fn bad_record_does_not_block_the_next() {
    let slots = &mut [Slot::EMPTY; 1];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    let mut peer = Model::default();
    ready(&mut c, &mut peer);
    assert_eq!(c.read(&dma, &NopHal), Ok(Read::Empty));
    peer.sample(dma.bytes_mut(), ID, 1, &[]).unwrap();
    peer.sample(dma.bytes_mut(), ID, -2, &0x3f80_0000u32.to_le_bytes())
        .unwrap();
    dma.bytes_mut()[0] = 107;
    assert_eq!(c.read(&dma, &NopHal), Err(Error::Device(Fault::Record)));
    let Read::Event { lost, report } = c.read(&dma, &NopHal).unwrap() else {
        panic!()
    };
    assert_eq!(lost, 0);
    assert_eq!(report.timestamp_ns, -2);
    assert_eq!(report.token, TOKEN);
    assert_eq!(report.float(0).unwrap().scaled(1000), Some(1000));
    assert_eq!(report.float(16), None);
    assert_eq!(report.integer(0), Some(0x3f80_0000));
    assert_eq!(report.integer(8), None);
    assert_eq!(report.reserved, [0; 4]);
    assert_eq!(c.read(&dma, &NopHal), Ok(Read::Empty));
    dma.write_u32_le(RECORD * 2 + 12, 5);
    assert_eq!(c.read(&dma, &NopHal), Err(Error::Device(Fault::Sequence)));
}

#[test]
fn sequence_rollover_skips_zero() {
    let slots = &mut [Slot::EMPTY; 1];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    let mut peer = Model::default();
    ready(&mut c, &mut peer);
    for (base, gap) in [
        (0x6000_0000, 0x6000_0000),
        (0xc000_0000, 0x5fff_fffc),
        (0xffff_fffc, 0x3fff_fff8),
    ] {
        peer.counter = base;
        let expected =
            core::array::from_fn::<_, 4, _>(|_| peer.sample(dma.bytes_mut(), ID, 0, &[]).unwrap());
        for (i, counter) in expected.into_iter().enumerate() {
            let Read::Event { lost, report } = c.read(&dma, &NopHal).unwrap() else {
                panic!()
            };
            assert_eq!(report.counter, counter);
            assert_eq!(lost, if i == 0 { gap } else { 0 });
        }
        assert_eq!(c.read(&dma, &NopHal), Ok(Read::Empty));
    }
    assert_eq!(peer.counter, 1);
    assert_eq!(peer.sample(dma.bytes_mut(), ID, 0, &[]), Ok(2));
    let Read::Event { lost, report } = c.read(&dma, &NopHal).unwrap() else {
        panic!()
    };
    assert_eq!((lost, report.counter), (0, 2));
}

proptest! {
   #[test]
   fn reports_are_in_order(capacity in 1..=13usize,bursts in prop::collection::vec(0u8..44,1..12)){
       let mut slots=[Slot::EMPTY];
       let mut dma=HostDma::new(vec![0;capacity*RECORD+3],DMA_BASE);
       let mut c=Channel::new(&mut dma,&NopHal,Buffer::structured(1,(capacity*RECORD+3)as u32),&mut slots).unwrap();
       let mut peer=Model::default();
       ready(&mut c,&mut peer);
       let mut producer=0u32;
       let mut consumer=0u32;
       for n in bursts{
           for _ in 0..n{
               producer+=1;
               let seq=peer.sample(dma.bytes_mut(),ID,i64::from(producer)*500,&i64::from(producer).to_le_bytes()).unwrap();
               prop_assert_eq!(seq,producer);
           }
           let mut gap=(producer-consumer).saturating_sub(capacity as u32);
           consumer+=gap;
           while consumer<producer{
               let Read::Event{lost,report}=c.read(&dma,&NopHal).unwrap()else{panic!()};
               prop_assert_eq!(lost,gap);
               gap=0;
               consumer+=1;
               prop_assert_eq!(report.counter,consumer);
               prop_assert_eq!(report.timestamp_ns,i64::from(consumer)*500);
               prop_assert_eq!(report.integer(0),Some(i64::from(consumer)));
           }
           prop_assert_eq!(c.read(&dma,&NopHal),Ok(Read::Empty));
       }
   }
   #[test]
   fn arbitrary_report(raw in any::<[u8;RECORD]>(),index in any::<usize>()){
       if let Ok(v)=Report::parse(&raw){
           prop_assert_ne!(v.counter,0);
           prop_assert_eq!(v.float(index).is_some(),index<16);
           prop_assert_eq!(v.integer(index).is_some(),index<8);
       }
   }
}

#[test]
fn racing_publication_preserves_position() {
    struct Torn<'a>(&'a HostDma<[u8; 424]>);
    impl DmaBuffer for Torn<'_> {
        fn len(&self) -> usize {
            self.0.len()
        }
        fn bus_addr(&self) -> BusAddr {
            self.0.bus_addr()
        }
        fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
            self.0.read_bytes(offset, dst);
            if dst.len() == RECORD {
                dst[12] ^= 4;
            }
        }
        fn write_bytes(&mut self, _: usize, _: &[u8]) {
            panic!()
        }
    }
    let slots = &mut [Slot::EMPTY; 1];
    let mut dma = HostDma::new([0; 424], DMA_BASE);
    let mut c = Channel::new(&mut dma, &NopHal, BUFFER, slots).unwrap();
    let mut peer = Model::default();
    ready(&mut c, &mut peer);
    for stamp in 1..=7 {
        peer.sample(dma.bytes_mut(), ID, stamp, &[]).unwrap();
    }
    assert_eq!(c.read(&Torn(&dma), &NopHal), Ok(Read::Retry));
    let Read::Event { lost, report } = c.read(&dma, &NopHal).unwrap() else {
        panic!()
    };
    assert_eq!((lost, report.counter, report.timestamp_ns), (3, 4, 4));
}

#[test]
fn counter_copy_validation_and_lease_retirement() {
    use hw::Fence;
    use probe::{DmaOp, Record};
    use sim::{FlatRegs, Sim};

    for reset in [false, true] {
        let s = Sim::new(FlatRegs::new(4), DMA_BASE);
        let mut dma = s.alloc(512, 64);
        let base = dma.bus_addr();
        let trace = || {
            s.records()
                .into_iter()
                .filter_map(|r| match r.record {
                    Record::Dma(d) => {
                        assert_eq!(d.base, base);
                        Some(Ok((d.op, d.offset, d.len)))
                    }
                    Record::Fence(f) => Some(Err(f)),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let mut slots = [Slot::EMPTY; 1];
        s.with_bus(|b| b.region_mut(base).fill(0x5a));
        let mut c = Channel::new(&mut dma, &s, BUFFER, &mut slots).unwrap();
        assert!(trace().ends_with(&[Ok((DmaOp::SyncForDevice, 0, 424)), Err(Fence::DmaWrite),]));
        let mut peer = Model::default();
        ready(&mut c, &mut peer);
        s.with_bus(|b| {
            let bytes = b.region_mut(base);
            assert_eq!(bytes[..424], [0; 424]);
            assert_eq!(bytes[424..], [0x5a; 88]);
            peer.sample(bytes, ID, 91, &[]).unwrap();
        });
        s.clear_trace();
        let Read::Event { report, .. } = c.read(&dma, &s).unwrap() else {
            panic!()
        };
        assert_eq!(report.timestamp_ns, 91);
        assert_eq!(
            trace(),
            [
                Ok((DmaOp::SyncForCpu, 12, 4)),
                Ok((DmaOp::Read, 12, 4)),
                Err(Fence::DmaRead),
                Ok((DmaOp::SyncForCpu, 0, RECORD)),
                Err(Fence::DmaRead),
                Ok((DmaOp::Read, 0, RECORD)),
                Err(Fence::DmaRead),
                Ok((DmaOp::SyncForCpu, 12, 4)),
                Ok((DmaOp::Read, 12, 4)),
                Err(Fence::DmaRead),
            ]
        );

        s.clear_trace();
        execute(&mut c, &mut peer, command(Change::Remove(ID))).unwrap();
        let ticket = c.prepare(&s, Command::Delete, &mut []).unwrap().ticket;
        c.submit(&s, ticket).unwrap();
        assert!(!c.can_unmap());
        assert!(c.cancel_unsent(&s, ticket).is_err());
        if reset {
            c.lost(&s);
            assert!(!c.can_unmap());
            assert!(c.complete(&s, ticket, Reply::Accepted).is_err());
            assert!(c.read(&dma, &s).is_err());
            c.after_reset(&s);
        } else {
            c.complete(&s, ticket, Reply::Accepted).unwrap();
        }
        assert!(c.can_unmap());
        assert_eq!(c.state(), State::Stopped);
        if !reset {
            // Link loss during transport unmap still quarantines the mapping.
            c.lost(&s);
            assert!(!c.can_unmap());
            assert!(c.read(&dma, &s).is_err());
            c.after_reset(&s);
            assert!(c.can_unmap());
        }
        assert!(c.read(&dma, &s).is_err());
        assert_eq!(trace(), []);
    }
}
