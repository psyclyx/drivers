//! Raw frame vectors, replay/nonce faults, transfer order and geometry.
use proptest::prelude::*;
use rpmb::{Error, Frame, Geometry, Medium, Message, Phase, Plan, Receipt, SIZE};
use rpmb_model::{Fault, ModelConfig, Target, fixture_tag};

fn setup(geometry: Geometry, counter: u32) -> Target {
    let mut d = Target::new(ModelConfig { geometry, counter });
    d.set_provider(fixture_tag);
    d
}

fn wire(frames: &[Frame]) -> Vec<u8> {
    frames.iter().flat_map(|f| f.0).collect()
}
fn exchange(d: &mut Target, requests: &[Frame], response: &mut [Frame]) -> Result<Receipt, Error> {
    let plan = Plan::new(d.config().geometry, requests, response.len())?;
    let mut buffer = vec![0; plan.scratch()];
    for step in plan.steps() {
        let b = &mut buffer[..usize::from(step.count) * SIZE];
        match step.phase {
            Phase::Request => assert!(d.send(&wire(requests), step.reliable)),
            Phase::Result => assert!(d.send(&Frame::RESULT.0, step.reliable)),
            Phase::Response => {
                assert!(d.receive(b));
                for (frame, src) in response.iter_mut().zip(b.as_chunks::<SIZE>().0) {
                    frame.0 = *src;
                }
            }
        }
    }
    plan.verify(response, |frames, tag| fixture_tag(frames) == *tag)
}
fn writes(addr: u16, count: u16, counter: u32) -> Vec<Frame> {
    let mut frames: Vec<_> = (0..count)
        .map(|i| Frame::write(addr, count, counter, &[(i + 1) as u8; 256]))
        .collect();
    let mac = fixture_tag(&frames);
    frames.last_mut().unwrap().set_mac(&mac);
    frames
}

#[test]
fn wire_offsets_and_big_endian_integers() {
    let mut f = Frame::new(
        Message::ReadReply,
        0xa1b2,
        0xc3d4,
        [0x25; 16],
        0x1234_5678,
        0x85,
    );
    f.set_mac(&[0xac; 32]);
    f.set_data(&[0x62; 256]);
    assert_eq!(core::mem::size_of::<Frame>(), 512);
    assert_eq!(&f.0[..196], &[0; 196]);
    assert_eq!(&f.0[196..228], &[0xac; 32]);
    assert_eq!(&f.authenticated()[..256], &[0x62; 256]);
    assert_eq!(&f.0[484..500], &[0x25; 16]);
    assert_eq!(
        &f.0[500..],
        &[
            0x12, 0x34, 0x56, 0x78, 0xa1, 0xb2, 0xc3, 0xd4, 0, 0x85, 4, 0
        ]
    );
    assert_eq!(Frame::RESULT.0[511], 5);
    assert!(Frame::RESULT.0[..511].iter().all(|&b| b == 0));
}

#[test]
fn two_media_write_query_read_and_replay() {
    for geometry in [Geometry::emmc(1, false), Geometry::ufs(3, 512, 16)] {
        let mut target = setup(geometry, 7);
        let mut response = [Frame::EMPTY];
        let request = Frame::counter_request([13; 16]);
        assert_eq!(
            exchange(&mut target, &[request], &mut response)
                .unwrap()
                .counter,
            Some(7)
        );
        let write = writes(509, 3, 7);
        assert_eq!(
            exchange(&mut target, &write, &mut response)
                .unwrap()
                .counter,
            Some(8)
        );
        target.reset();
        assert_eq!(
            exchange(&mut target, &write, &mut response),
            Err(Error::Device(3))
        );
        let read = Frame::read(geometry.medium, 509, 3, [0x51; 16]);
        let mut data = vec![Frame::EMPTY; 3];
        assert_eq!(
            exchange(&mut target, &[read], &mut data).unwrap().counter,
            None
        );
        for (i, f) in data.iter().enumerate() {
            assert_eq!(f.data(), &[(i + 1) as u8; 256]);
        }
    }
}

#[test]
fn missing_result_and_wrong_cmd23_are_rejected() {
    let mut target = setup(Geometry::emmc(1, false), 0);
    let bytes = wire(&writes(1, 2, 0));
    assert!(!target.send(&bytes, false));
    assert!(target.send(&bytes, true));
    assert_eq!(target.counter(), 1);
    assert!(!target.receive(&mut [0; 512]));
    assert!(!target.send(&Frame::RESULT.0, true));
    assert!(target.send(&Frame::RESULT.0, false));
    assert!(target.receive(&mut [0; 512]));
    assert!(!target.receive(&mut [0; 512]));
    assert!(!target.send(&bytes[..511], true));
    assert!(!target.send(&Frame::RESULT.0, false));
}

#[test]
fn failed_mac_does_not_consume_a_write_and_lost_result_does() {
    let mut target = setup(Geometry::ufs(0, 512, 32), 45);
    let mut write = writes(0, 3, 45);
    write[1].0[313] ^= 1;
    let mut response = [Frame::EMPTY];
    assert_eq!(
        exchange(&mut target, &write, &mut response),
        Err(Error::Device(2))
    );
    assert_eq!(target.counter(), 45);
    write[1].0[313] ^= 1;
    assert!(target.send(&wire(&write), false));
    target.reset();
    assert_eq!(target.counter(), 46);
    assert_eq!(
        exchange(&mut target, &write, &mut response),
        Err(Error::Device(3))
    );
}

#[test]
fn reject_bad_replies_and_no_key_status() {
    let cfg = ModelConfig {
        geometry: Geometry::emmc(1, true),
        counter: 8,
    };
    let mut d = Target::new(cfg);
    let mut response = [Frame::EMPTY];
    let read = [Frame::counter_request([9; 16])];
    assert_eq!(
        exchange(&mut d, &read, &mut response),
        Err(Error::Device(7))
    );
    d.set_provider(fixture_tag);
    for (fault, error) in [
        (Fault::Nonce, Error::Nonce),
        (Fault::Mac, Error::Authentication),
        (Fault::Result(6), Error::Device(6)),
    ] {
        d.inject(fault);
        assert_eq!(exchange(&mut d, &read, &mut response), Err(error));
    }
    d.inject(Fault::Counter);
    assert_eq!(
        exchange(&mut d, &writes(1, 1, 8), &mut response),
        Err(Error::Counter)
    );
    let plan = Plan::new(cfg.geometry, &read, 1).unwrap();
    assert_eq!(
        plan.verify(&response, |f, m| fixture_tag(f) == *m),
        Err(Error::Header)
    );
}

#[test]
fn malformed_groups_and_program_key_never_route() {
    let g = Geometry::ufs(1, 65536, 4);
    let mut key = Frame::EMPTY;
    key.0[511] = 1;
    assert_eq!(Plan::new(g, &[key], 1).err(), Some(Error::Unsupported));
    assert_eq!(
        Plan::new(g, &[Frame::RESULT], 1).err(),
        Some(Error::Unsupported)
    );
    assert_eq!(Plan::new(g, &[], 1).err(), Some(Error::Length));
    assert_eq!(
        Plan::new(g, &writes(65535, 2, 0), 1).err(),
        Some(Error::Address)
    );
    assert_eq!(Plan::new(g, &writes(1, 5, 0), 1).err(), Some(Error::Length));
    assert_eq!(Plan::new(g, &writes(1, 2, 0), 2).err(), Some(Error::Length));
    assert_eq!(
        Plan::new(g, &[Frame::read(Medium::Emmc, 4, 2, [0; 16])], 2).err(),
        Some(Error::Header)
    );
    let mut batch = writes(2, 2, 0);
    batch[1].0[505] ^= 1;
    assert_eq!(Plan::new(g, &batch, 1).err(), Some(Error::Header));
    let invalid = Geometry::ufs(4, 256, 1);
    assert_eq!(
        Plan::new(invalid, &[Frame::counter_request([3; 16])], 1).err(),
        Some(Error::Unsupported)
    );
}

#[test]
fn counter_is_saturating_and_expiry_is_explicit() {
    let mut d = setup(Geometry::ufs(1, 512, 8), u32::MAX - 1);
    let mut response = [Frame::EMPTY];
    let result = exchange(&mut d, &writes(1, 1, u32::MAX - 1), &mut response).unwrap();
    assert!(result.expired);
    assert_eq!(result.counter, Some(u32::MAX));
    assert_eq!(
        exchange(&mut d, &writes(1, 1, u32::MAX), &mut response),
        Err(Error::Exhausted)
    );
}

proptest! {
    #[test]
    fn frame_codec(start in any::<u16>(),count in any::<u16>(),nonce in any::<[u8;16]>(),counter in any::<u32>(),result in any::<u16>(),mac in any::<[u8;32]>()) {
        let mut f=Frame::new(Message::ReadReply,start,count,nonce,counter,result);
        f.set_mac(&mac);
        prop_assert_eq!((f.address(),f.count(),f.nonce(),f.counter(),f.result(),f.mac()),(start,count,nonce,counter,result,mac));
    }
    #[test]
    fn all_regions_and_read_sizes(capacity in 0..100_000u32,addr in any::<u16>(),count in 0..300u16,limit in any::<u8>(),region in 0..7u8) {
        let g=Geometry::ufs(region,capacity,limit);
        let request=[Frame::read(g.medium,addr,count,[0;16])];
        let ok=region<4 && count>0 && count<=u16::from(limit) && u32::from(addr)+u32::from(count)<=capacity.min(65536);
        prop_assert_eq!(Plan::new(g,&request,usize::from(count)).is_ok(),ok);
    }
}
