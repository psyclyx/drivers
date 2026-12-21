//! Service I/O against the independent remote producer and consumer.
mod common;
use common::{IPC, layout, running, update};
use google_aoc::{Error, Fault, Invalid, Kind, Unsupported};
use google_aoc_model::{Layout, duplex, mailbox};
use gs_mailbox::{Config, Mailbox};
use ipc::{Occupancy, Packet, Stream};
use proptest::prelude::*;

#[test]
fn queue_full_transitions_and_short_buffers() {
    let table = layout();
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let control = &table.services[0];
    assert!(matches!(
        c.open(0, &mb, 16, &s),
        Err(Error::Invalid(Invalid::Channel))
    ));
    let mut p = c.open(0, &mb, 4, &s).unwrap();
    assert_eq!(p.service().up.unwrap().offset(), control.up.data + IPC);
    assert_eq!(p.service().up.unwrap().bytes(), 48);
    assert_eq!(
        p.occupancy(),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    assert_eq!(p.try_send(&[0; 17]), Err(Error::Invalid(Invalid::Length)));
    assert!(p.try_send(b"one").unwrap());
    assert!(p.try_send(&[0xff; 16]).unwrap());
    assert!(!p.try_send(b"three").unwrap());
    assert_eq!(irqs.with_device(|m, _| m.drain()), 1 << 4);
    update(&s, |b| {
        assert_eq!(control.down.recv(b).unwrap(), b"one");
        assert_eq!(control.down.recv(b).unwrap(), [0xff; 16]);
        assert!(control.up.send(b, b"abc"));
        assert!(control.up.send(b, b""));
        assert!(!control.up.send(b, b"extra"));
    });
    assert_eq!(
        p.try_recv(&mut [0; 2]),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(p.input().unwrap().pending(), 2);
    assert_eq!(irqs.with_device(|m, _| m.posted()), 0);
    let mut buf = [0xa5; 4];
    assert_eq!(p.try_recv(&mut buf), Ok(Some(3)));
    assert_eq!(buf, *b"abc\xa5");
    assert_eq!(irqs.with_device(|m, _| m.drain()), 1 << 4);
    assert_eq!(p.try_recv(&mut buf), Ok(Some(0)));
    assert_eq!(p.try_recv(&mut buf), Ok(None));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 0);
}
#[test]
fn malformed_message_can_be_flushed_without_exposing_following_slot() {
    let table = layout();
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let up = table.services[0].up;
    let mut p = c.open(0, &mb, 2, &s).unwrap();
    update(&s, |b| {
        assert!(up.send(b, b"x"));
        b[up.data] = 17;
        assert!(up.send(b, b"y"));
    });
    let mut dst = [0; 32];
    assert_eq!(p.try_recv(&mut dst), Err(Error::Device(Fault::Length)));
    assert_eq!(dst, [0; 32]);
    assert_eq!(p.discard(1), Ok(1));
    assert_eq!(p.try_recv(&mut dst), Ok(Some(1)));
    assert_eq!(dst[0], b'y');
    update(&s, |b| {
        b[up.header + 12..up.header + 16].copy_from_slice(&5u32.to_le_bytes());
    });
    assert_eq!(p.try_recv(&mut dst), Err(Error::Device(Fault::Counter)));
    update(&s, |b| {
        up.set_empty(b, 2, 24);
    });
    assert_eq!(p.input(), Err(Error::Device(Fault::Counter)));
    update(&s, |b| b[0] = 0);
    assert_eq!(p.try_send(&[]), Err(Error::Device(Fault::Boot)));
}
#[test]
fn queue_uses_monotonic_counts_across_wrap() {
    let table = layout();
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let endpoint = &table.services[0];
    update(&s, |b| {
        endpoint.up.set_empty(b, u32::MAX, 23);
        endpoint.down.set_empty(b, u32::MAX, 23);
        assert!(endpoint.up.send(b, b"wrap"));
        assert!(endpoint.up.send(b, b"again"));
    });
    let mut p = c.open(0, &mb, 0, &s).unwrap();
    assert!(p.try_send(b"out").unwrap());
    assert_eq!(p.output().unwrap().cursor, 0);
    assert_eq!(p.output().unwrap().tx, 0);
    let mut dst = [0; 5];
    assert_eq!(p.try_recv(&mut dst), Ok(Some(4)));
    assert_eq!(&dst[..4], b"wrap");
    assert_eq!(p.try_recv(&mut dst), Ok(Some(5)));
    assert_eq!(&dst, b"again");
    assert_eq!(update(&s, |b| endpoint.down.recv(b)).unwrap(), b"out");
}
#[test]
fn ring_wrap_loss_backpressure_and_push() {
    let table = layout();
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let endpoint = &table.services[1];
    update(&s, |b| {
        endpoint.up.set_empty(b, u32::MAX - 1, 9);
        endpoint.down.set_empty(b, u32::MAX - 2, 12);
        assert!(endpoint.up.send(b, b"0123456789abcdef"));
    });
    let mut p = c.open(1, &mb, 12, &s).unwrap();
    assert_eq!(
        p.try_send(&[1]),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    assert_eq!(
        p.occupancy(),
        Ok(Occupancy {
            lost: 3,
            readable: 13,
            writable: 13
        })
    );
    let mut first = [0; 6];
    assert_eq!(p.try_read(&mut first), Ok(6));
    assert_eq!(&first, b"345678");
    assert_eq!(p.discard(3), Ok(4));
    assert_eq!(p.try_read(&mut first), Ok(3));
    assert_eq!(&first[..3], b"def");
    assert_eq!(p.try_read(&mut first), Ok(0));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 0);
    assert_eq!(p.try_write(b"0123456789abcd"), Ok(13));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 1 << 12);
    assert_eq!(p.try_write(b"more"), Ok(0));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 0);
    assert_eq!(p.overwrite(b"XY"), Ok(2));
    assert_eq!(
        update(&s, |b| endpoint.down.recv(b)).unwrap(),
        b"23456789abcXY"
    );
    assert_eq!(p.occupancy().unwrap().writable, 13);
}
#[test]
fn buffers_direction_and_checked_ranges() {
    let mut full = duplex("buffer", Kind::Buffer, 16, 2);
    let table = Layout::new(&[full]);
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let endpoint = &table.services[0];
    let mut p = c.open(0, &mb, 1, &s).unwrap();
    assert_eq!(
        p.write_buffer(31, &[1, 2]),
        Err(Error::Invalid(Invalid::Length))
    );
    p.write_buffer(29, b"end").unwrap();
    update(&s, |b| {
        assert_eq!(&b[endpoint.down.data + 29..endpoint.down.data + 32], b"end");
        b[endpoint.up.data..endpoint.up.data + 2].copy_from_slice(&[3, 4]);
    });
    let mut got = [0; 2];
    p.read_buffer(0, &mut got).unwrap();
    assert_eq!(got, [3, 4]);
    assert_eq!(
        p.read_buffer(usize::MAX, &mut got),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(p.discard(0), Err(Error::Unsupported(Unsupported::Protocol)));
    full = duplex("input", Kind::Buffer, 16, 1);
    full.down = (0, 0);
    let (sim, mut other) = running(&Layout::new(&[full]));
    assert_eq!(
        other.open(0, &mb, 1, &sim).unwrap().write_buffer(0, &[]),
        Err(Error::Unsupported(Unsupported::Direction))
    );
}
proptest! {
#[test]
fn remote_and_host_follow_a_byte_deque(size in 1u32..129,seq in any::<u32>(),cursor in any::<u8>(),bytes in prop::collection::vec(any::<u8>(),0..302),limit in 1usize..130){
let table=Layout::new(&[duplex("stream",Kind::Ring,size,1)]);
let (s,mut c)=running(&table);
let irqs=mailbox();let mb=Mailbox::new(irqs.mmio(),Config::AOC).unwrap();
let stream=&table.services[0];
let pos=u32::from(cursor)%size;
update(&s,|b|{stream.up.set_empty(b,seq,pos);stream.down.set_empty(b,seq,pos);assert!(stream.up.send(b,&bytes));});
let mut port=c.open(0,&mb,1,&s).unwrap();
let lost=bytes.len().saturating_sub(size as usize);
let n=(bytes.len()-lost).min(limit);
let mut dst=vec![0;limit];
prop_assert_eq!(port.occupancy().unwrap().lost,lost as u32);
prop_assert_eq!(port.try_read(&mut dst).unwrap(),n);
prop_assert_eq!(&dst[..n],&bytes[lost..lost+n]);
let written=port.try_write(&bytes).unwrap();
prop_assert_eq!(written,bytes.len().min(size as usize));
prop_assert_eq!(update(&s,|b|stream.down.recv(b)).unwrap_or_default(),&bytes[..written]);
prop_assert_eq!(irqs.with_device(|m,_|m.drain()),0);
}
#[test]
fn payload_extent_is_validated_before_access(offset in any::<u32>(),size in any::<u32>(),count in any::<u32>()){
let mut table=Layout::new(&[duplex("region",Kind::Buffer,32,1)]);
let h=table.services[0].up.header;
for (i,word) in [offset,size,count].into_iter().enumerate(){
table.bytes[h+4*i..h+4*i+4].copy_from_slice(&word.to_le_bytes());
}
let (s,mut c)=common::world();
update(&s,|b|table.publish(b));
let ok=c.handoff(&s,IPC).is_ok();
let end=u128::from(offset)+u128::from(size)*u128::from(count);
prop_assert_eq!(ok,count==0||size!=0&&offset>=240&&end<=(4096-IPC) as u128);
}
}

#[test]
fn stopped_playback_aligns_at_the_base_without_ringing() {
    let table = layout();
    let (s, mut c) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let ring = table.services[1].down;
    update(&s, |b| ring.set_empty(b, u32::MAX - 2, 8));
    assert_eq!(
        c.open(0, &mb, 1, &s).unwrap().reset_write_pointer(),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    let mut p = c.open(1, &mb, 1, &s).unwrap();
    assert_eq!(p.reset_write_pointer(), Ok(5));
    let pos = p.output().unwrap();
    assert_eq!((pos.cursor, pos.tx, pos.rx), (0, 2, u32::MAX - 2));
    assert_eq!(p.reset_write_pointer(), Ok(13));
    let next = p.output().unwrap();
    assert_eq!((next.cursor, next.tx, next.rx), (0, 15, pos.rx));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 0);
}
