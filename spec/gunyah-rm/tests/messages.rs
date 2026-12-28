//! Bytes on the queue.
use gunyah_rm::{
    Writer,
    event::Event,
    irq, mem,
    mem::{Accept, Access, Attribute, Parcel, Range, Tell, Transfer},
    membuf::{self, Request, Source},
    rpc::{self, Header, Kind},
    vm::{self, Check, Image, Resource, ResourceKind, Stage, Status, StopReason},
};
use proptest::prelude::*;

fn written(f: impl FnOnce(&mut Writer<'_>)) -> Vec<u8> {
    let mut buf = vec![0xee; 20_000];
    let mut w = Writer::new(&mut buf);
    f(&mut w);
    let n = w.finish().unwrap();
    buf[..n].to_vec()
}
fn words(b: &[u8]) -> Vec<u32> {
    let (w, tail) = b.as_chunks::<4>();
    assert_eq!(tail.len(), 0);
    w.iter().map(|w| u32::from_le_bytes(*w)).collect()
}
#[test]
fn split_calls() {
    let payload: Vec<u8> = (0..500u32).map(|i| i as u8).collect();
    let mut out = [0; rpc::MESSAGE];
    let mut joined = vec![];
    for (i, len) in [(0, 240), (1, 240), (2, 44)] {
        let n = rpc::part(&mut out, (mem::LEND, 0x102), &payload, i).unwrap();
        assert_eq!(n, len);
        let (h, part) = Header::unpack(&out[..n]).unwrap();
        let kind = if i == 0 { Kind::Request } else { Kind::More };
        assert_eq!((h.kind, h.more), (kind, 2));
        assert_eq!((h.sequence, h.id), (0x102, mem::LEND));
        joined.extend_from_slice(part);
    }
    assert_eq!(joined, payload);
    assert_eq!(rpc::part(&mut out, (0, 0), &payload, 3), None);
    // An empty call is one header.
    assert_eq!(rpc::part(&mut out, (vm::GET_VMID, 1), &[], 0), Some(8));
    assert_eq!(out[..8], [0x21, 1, 1, 0, 0x24, 0, 0, 0x56]);
    let long = vec![0; rpc::MAX_PAYLOAD + 1];
    assert_eq!(rpc::part(&mut out, (0, 0), &long, 0), None);
    assert!(rpc::part(&mut out, (0, 0), &long[1..], 62).is_some());
    assert_eq!(Header::unpack(&[0x21; 7]), None);
    assert_eq!(Header::unpack(&[0x22; 8]), None);
}
#[test]
fn give_memory() {
    let access = [
        Access {
            vmid: 0x2d,
            rights: mem::READ,
        },
        Access {
            vmid: 3,
            rights: mem::READ | mem::WRITE,
        },
    ];
    let one = [Range {
        base: 0xf14_1000,
        size: 0x1000,
    }];
    let mut p = Parcel {
        io: true,
        label: 8,
        access: &access,
        ranges: &one,
        attributes: &[],
    };
    let b = words(&written(|w| p.give(w, false)));
    let lists = [2, 0x4_002d, 0x6_0003, 1, 0xf14_1000, 0, 0x1000, 0, 0];
    assert_eq!(b[..2], [1, 8]);
    assert_eq!(b[2..], lists);
    let b = words(&written(|w| p.lookup(w)));
    assert_eq!((&b[..2], &b[2..]), (&[1, 8][..], &lists[..]));
    assert!(p.valid(Transfer::Share));
    assert!(!p.valid(Transfer::Donate));
    let many = vec![one[0]; 513];
    let attributes = [Attribute { value: 5, vmid: 6 }];
    p.ranges = &many;
    p.attributes = &attributes;
    let b = written(|w| p.give(w, true));
    assert_eq!(b[..4], [1, 0, 3, 0]);
    assert_eq!(b.len(), 8 + 12 + 4 + 512 * 16 + 8);
    assert_eq!(b[b.len() - 8..], [1, 0, 0, 0, 5, 0, 6, 0]);
    let b = words(&written(|w| mem::append(w, 9, &many[512..], true)));
    assert_eq!(b, [9, 1, 1, 0xf14_1000, 0, 0x1000, 0]);
    let all = [Access { vmid: 4, rights: 7 }];
    p.access = &all;
    assert!(p.valid(Transfer::Donate));
    let bad = [Access { vmid: 4, rights: 8 }];
    p.access = &bad;
    assert!(!p.valid(Transfer::Lend));
    p.access = &[];
    assert!(!p.valid(Transfer::Lend));
    assert_eq!(Transfer::Donate.call(), mem::DONATE);
    assert_eq!(Transfer::from_raw(3), None);
}
#[test]
fn accept_memory() {
    let access = [Access { vmid: 3, rights: 6 }];
    let mut a = Accept {
        handle: 0x11,
        io: false,
        transfer: Transfer::Lend,
        label: Some(0x77),
        access: &access,
        attributes: &[],
        ranges: &[],
        contiguous: false,
        wipe: true,
        map_for: 0,
    };
    assert!(a.piecemeal());
    let b = words(&written(|w| a.write(w, true)));
    // Kind lend; check access and label, wipe, done.
    let flags = 1 << 1 | 1 << 2 | 1 << 5 | 1 << 7;
    assert_eq!(b, [0x11, 1 << 8 | flags << 16, 0x77, 1, 0x6_0003, 0, 0]);
    a.contiguous = true;
    a.access = &[];
    a.label = None;
    a.map_for = 0x2d;
    assert!(!a.piecemeal());
    let b = words(&written(|w| a.write(w, false)));
    assert_eq!(b, [0x11, 1 << 8 | 0x30 << 16, 0, 0, 0x2d << 16, 0]);
    let mut reply = vec![1, 0, 1, 0];
    reply.extend_from_slice(&0x8_0000_0000u64.to_le_bytes());
    reply.extend_from_slice(&0x20_0000u64.to_le_bytes());
    let r = mem::Accepted::parse(&reply).unwrap();
    assert!(r.more);
    let range = Range {
        base: 0x8_0000_0000,
        size: 0x20_0000,
    };
    assert_eq!(r.ranges().collect::<Vec<_>>(), [range]);
    assert_eq!(mem::Accepted::parse(&reply[..19]), None);
    assert_eq!(mem::Accepted::parse(&reply[..4]), None);
}
#[test]
fn hand_back_and_tell() {
    assert_eq!(words(&written(|w| mem::end(w, 5, true))), [5, 1]);
    let b = words(&written(|w| mem::notify(w, 5, Tell::Shared(&[0x2d]), 3)));
    assert_eq!(b, [5, 1, 3, 1, 0x2d]);
    let b = words(&written(|w| mem::notify(w, 5, Tell::Released, 3)));
    assert_eq!(b, [5, 2, 3]);
    let b = words(&written(|w| mem::notify(w, 5, Tell::Accepted, 3)));
    assert_eq!(b, [5, 4, 3]);
    assert_eq!(mem::handle(&[1, 0, 0, 0]), Some(1));
    assert_eq!(mem::handle(&[1, 0, 0, 0, 0]), None);
    assert_eq!(words(&written(|w| irq::lend(w, 3, 40, 2))), [3, 40, 2]);
    assert_eq!(words(&written(|w| irq::accept(w, 3, None))), [3, u32::MAX]);
    assert_eq!(words(&written(|w| irq::accept(w, 3, Some(9)))), [3, 9]);
    let b = words(&written(|w| irq::notify(w, 7, irq::Tell::Lent(&[4, 5]))));
    assert_eq!(b, [7, 1, 2, 4, 5]);
    for (tell, flag) in [(irq::Tell::Released, 2), (irq::Tell::Accepted, 4)] {
        assert_eq!(words(&written(|w| irq::notify(w, 7, tell))), [7, flag]);
    }
}
#[test]
fn machines() {
    assert_eq!(words(&written(|w| vm::only(w, 0x2d))), [0x2d]);
    let image = Image {
        check: Check::Peripheral,
        parcel: 4,
        image: (0, 0x1_0000_0001),
        tree: (0x100, 0x200),
    };
    let b = words(&written(|w| vm::config_image(w, 0x2d, &image)));
    assert_eq!(b, [0x1_002d, 4, 0, 0, 1, 1, 0x100, 0, 0x200, 0]);
    let b = words(&written(|w| vm::auth_image(w, 0x2d, 0x1c)));
    assert_eq!(b, [0x1_002d, 0, 0x1c]);
    let b = words(&written(|w| vm::stop(w, 0x2d, StopReason::Crash, true)));
    assert_eq!(b, [0x1_002d, 2]);
    let s = Status::parse(&[3, 4, 1, 0]).unwrap();
    assert_eq!((s.stage, s.system, s.application), (Stage::Running, 4, 1));
    assert_eq!(Status::parse(&[3, 4, 1]), None);
    let known = (0..=13).filter(|v| Stage::from_raw(*v) != Stage::Unknown(*v));
    assert_eq!(known.count(), 12);
}
#[test]
fn resources() {
    let entry = |kind: u32, irq: u32, virq: u32| {
        let fields = [
            kind | 0x2d << 16,
            1,
            6,
            0xabc,
            1,
            irq,
            virq,
            0x1000,
            0,
            64,
            0,
        ];
        fields.map(u32::to_le_bytes).concat()
    };
    let mut reply = vec![3, 0, 0, 0];
    reply.extend(entry(3, 5, 0x40));
    reply.extend(entry(0, 0, 0));
    reply.extend(entry(9, 0, u32::MAX));
    let all: Vec<Resource> = vm::Resources::parse(&reply).unwrap().iter().collect();
    assert_eq!(
        all[0],
        Resource {
            kind: ResourceKind::QueueReceive,
            partner: 0x2d,
            handle: 1,
            label: 6,
            capability: 0x1_0000_0abc,
            virq: Some(0x40),
            memory: (0x1000, 64),
        }
    );
    assert_eq!((all[1].kind, all[1].virq), (ResourceKind::BellSend, None));
    assert_eq!((all[2].kind, all[2].virq), (ResourceKind::Unknown(9), None));
    assert!(vm::Resources::parse(&reply[..135]).is_none());
    reply[0] = 2;
    assert!(vm::Resources::parse(&reply).is_none());
}
#[test]
fn events() {
    let bytes = |w: &[u32]| w.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<u8>>();
    let b = bytes(&[
        0x11,
        0x0002_0101,
        0x2d,
        8,
        3,
        1,
        0x4_002d,
        2,
        0x1000,
        0,
        0x2000,
        0,
        1,
        0x6_0005,
    ]);
    // Reserved byte of the flags is not looked at.
    let Some(Event::MemShared {
        handle,
        io,
        transfer,
        owner,
        label,
        tag,
        lists,
    }) = Event::parse(0x5110_0011, &b)
    else {
        panic!("shared");
    };
    assert_eq!((handle, io, transfer), (0x11, true, Transfer::Lend));
    assert_eq!((owner, label, tag), (0x2d, 8, 3));
    let access = Access {
        vmid: 0x2d,
        rights: 4,
    };
    assert_eq!(lists.access().collect::<Vec<_>>(), [access]);
    assert_eq!(lists.sizes().collect::<Vec<_>>(), [0x1000, 0x2000]);
    let attribute = Attribute { value: 5, vmid: 6 };
    assert_eq!(lists.attributes().collect::<Vec<_>>(), [attribute]);
    assert_eq!(Event::parse(0x5110_0011, &b[..b.len() - 1]), None);
    let three = bytes(&[7, 0x2d, 3]);
    let by = 0x2d;
    let (handle, tag) = (7, 3);
    let released = Event::MemReleased { handle, by, tag };
    let accepted = Event::MemAccepted { handle, by, tag };
    assert_eq!(Event::parse(0x5110_0012, &three), Some(released));
    assert_eq!(Event::parse(0x5110_0013, &three), Some(accepted));
    assert_eq!(Event::parse(0x5110_0013, &three[..8]), None);
    let lent = Event::IrqLent {
        owner: 7,
        handle: 0x2d,
        label: 3,
    };
    assert_eq!(Event::parse(0x5610_0011, &three), Some(lent));
    let one = bytes(&[9]);
    assert_eq!(Event::parse(0x5610_0002, &one), Some(Event::Shutdown(9)));
    assert_eq!(Event::parse(0x5610_0012, &one), Some(Event::IrqReleased(9)));
    assert_eq!(Event::parse(0x5610_0013, &one), Some(Event::IrqAccepted(9)));
    let b = bytes(&[0x2d, 0x0001_0403]);
    let status = Status::parse(&[3, 4, 1, 0]).unwrap();
    let vmid = 0x2d;
    let event = Event::Status { vmid, status };
    assert_eq!(Event::parse(0x5610_0008, &b), Some(event));
    let b = bytes(&[0x3_002d, 4, 0x55]);
    let exited = Event::Exited {
        vmid,
        kind: 3,
        reason: &[0x55, 0, 0, 0],
    };
    assert_eq!(Event::parse(0x5610_0001, &b), Some(exited));
    assert_eq!(Event::parse(0x5610_0001, &b[..11]), None);
    let text = [0x2d, 0, 2, 0, b'o', b'k'];
    let console = Event::Console(vmid, b"ok");
    assert_eq!(Event::parse(0x5610_0080, &text), Some(console));
    assert_eq!(Event::parse(0x5610_0080, &text[..5]), None);
    assert_eq!(Event::parse(1, &[]), Some(Event::Unknown(1, &[])));
}
#[test]
fn memory_requests() {
    let mut b: Vec<u8> = [5u32, 0, 164, 0x10_0000, 0, 1, 1, 1, 0x6_002d]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    b.extend_from_slice(b"qcom,display");
    b.resize(164, 0);
    let Some(Request::Allocate {
        transaction,
        size,
        source,
        transfer,
        access,
    }) = Request::parse(&b)
    else {
        panic!("allocate");
    };
    assert_eq!((transaction, size), (5, 0x10_0000));
    assert_eq!(source, Source::Heap(b"qcom,display"));
    assert_eq!(transfer, Transfer::Lend);
    let grant = Access {
        vmid: 0x2d,
        rights: 6,
    };
    assert_eq!(access.iter().collect::<Vec<_>>(), [grant]);
    assert_eq!(Request::parse(&b[..163]), None);
    // Free pages have no heap name.
    b.truncate(36);
    b[8] = 36;
    assert_eq!(Request::parse(&b), None);
    b[20] = 2;
    assert!(matches!(
        Request::parse(&b),
        Some(Request::Allocate {
            source: Source::Pages,
            ..
        })
    ));
    let give_up = [6u32, 2, 20, 0x11, 0x22].map(u32::to_le_bytes).concat();
    let request = Request::Relinquish {
        transaction: 6,
        handle: 0x11,
        object: 0x22,
    };
    assert_eq!(Request::parse(&give_up), Some(request));
    let b = words(&written(|w| membuf::allocated(w, 5, Ok((0x11, 0x22)))));
    assert_eq!(b, [5, 1, 24, 0, 0x11, 0x22]);
    let b = words(&written(|w| membuf::allocated(w, 5, Err(-12))));
    assert_eq!(b, [5, 1, 24, (-12i32).cast_unsigned(), 0, 0]);
    let b = words(&written(|w| membuf::relinquished(w, 6)));
    assert_eq!(b, [6, 3, 20, 0, 0]);
}
#[test]
fn a_full_buffer() {
    let mut buf = [0; 7];
    let mut w = Writer::new(&mut buf);
    assert_eq!(w.word(1).finish(), Some(4));
    // Later short fields do not slip in behind a lost one.
    assert_eq!(w.word(2).half(3).finish(), None);
}
proptest! {
    #[test]
    fn any_bytes(id in prop_oneof![
        Just(0x5110_0011u32), Just(0x5610_0001), Just(0x5610_0008), Just(0x5610_0080), any::<u32>()
    ], b in prop::collection::vec(0u8..4, 0..80)) {
        if let Some(Event::MemShared { lists, .. }) = Event::parse(id, &b) {
            prop_assert!(lists.access().count() * 4 <= b.len());
        }
        let _ = (mem::Accepted::parse(&b), vm::Resources::parse(&b), Request::parse(&b));
    }
}
