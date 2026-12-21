//! Generic dynamic heap service vectors.
use proptest::prelude::*;
use qmi::{
    Header, Message, Status,
    memshare::{
        self, Alignment, Allocate, Allocation, Block, Blocks, Capacity, Key, Processor, Query,
        Release, Request, Response,
    },
};
const KEY: Key = Key {
    client: 9,
    processor: Processor::Audio,
};
const BLOCK: Block = Block {
    address: 0x1122_3344_5566_7788,
    bytes: 0x1020,
};
#[test]
fn allocation_fields() {
    let r = Request::Allocate(Allocate {
        bytes: 4096,
        key: KEY,
        sequence: 5,
        contiguous: Some(true),
        alignment: Alignment::new(4096),
    });
    let mut bytes = [0; 64];
    let n = r.write(&mut bytes, 4).unwrap();
    assert_eq!(
        &bytes[..n],
        &[
            0, 4, 0, 0x22, 0, 39, 0, 1, 4, 0, 0, 16, 0, 0, 2, 4, 0, 9, 0, 0, 0, 3, 4, 0, 1, 0, 0,
            0, 4, 4, 0, 5, 0, 0, 0, 16, 1, 0, 1, 17, 4, 0, 11, 0, 0, 0
        ]
    );
    assert_eq!(Request::parse(Message::parse(&bytes[..n]).unwrap()), Ok(r));
    for i in [24, 26, 38, 42] {
        let mut invalid = bytes;
        invalid[i] = 255;
        assert!(Request::parse(Message::parse(&invalid[..n]).unwrap()).is_err());
    }
}
#[test]
fn one_region_response() {
    let mut bytes = [0; memshare::SINGLE_RESPONSE];
    let response = Response::Allocation(Allocation {
        status: Status::OK,
        sequence: Some(5),
        blocks: Some(Blocks::new(&[BLOCK]).unwrap()),
    });
    let n = response
        .write(&mut bytes, Header::request(4, memshare::ALLOCATE))
        .unwrap();
    assert_eq!(n, bytes.len());
    assert_eq!(
        &bytes[n - 16..],
        &[
            17, 13, 0, 1, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x20, 0x10, 0, 0
        ]
    );
    assert_eq!(
        Response::parse(Message::parse(&bytes).unwrap()),
        Ok(response)
    );
    bytes[n - 13] = 2;
    assert!(Response::parse(Message::parse(&bytes).unwrap()).is_err());
}
#[test]
fn largest_lists() {
    let mut bytes = [0; memshare::MAX_REQUEST];
    let entries = [BLOCK; 65];
    assert!(Blocks::new(&entries).is_err());
    let blocks = Blocks::new(&entries[..64]).unwrap();
    let req = Request::Free(Release {
        blocks,
        client: Some(KEY.client),
        processor: Some(KEY.processor),
    });
    assert_eq!(req.write(&mut bytes, 7).unwrap(), bytes.len());
    let parsed = Request::parse(Message::parse(&bytes).unwrap()).unwrap();
    assert_eq!(parsed, req);
    let Request::Free(free) = parsed else {
        unreachable!()
    };
    assert_eq!(free.blocks.get(usize::MAX), None);
    let mut out = [0; memshare::MAX_RESPONSE];
    let reply = Response::Allocation(Allocation {
        status: Status::OK,
        sequence: Some(7),
        blocks: Some(free.blocks),
    });
    assert_eq!(
        reply
            .write(&mut out, Header::request(4, memshare::ALLOCATE))
            .unwrap(),
        out.len()
    );
    assert_eq!(Response::parse(Message::parse(&out).unwrap()), Ok(reply));
    assert!(
        reply
            .write(&mut out, Header::request(1, memshare::FREE))
            .is_err()
    );
}
#[test]
fn query_and_free() {
    let mut bytes = [0; 64];
    for req in [
        Request::Query(Query {
            client: KEY.client,
            processor: None,
        }),
        Request::Free(Release {
            blocks: Blocks::new(&[]).unwrap(),
            client: None,
            processor: None,
        }),
    ] {
        let n = req.write(&mut bytes, 1).unwrap();
        assert_eq!(
            Request::parse(Message::parse(&bytes[..n]).unwrap()),
            Ok(req)
        );
    }
    for reply in [
        Response::Capacity(Capacity {
            status: Status::OK,
            bytes: Some(0),
        }),
        Response::Free(Status::failure(41)),
        Response::Allocation(Allocation {
            status: Status::failure(2),
            sequence: None,
            blocks: None,
        }),
    ] {
        let header = Header::request(3, reply.id());
        let n = reply.write(&mut bytes, header).unwrap();
        assert_eq!(
            Response::parse(Message::parse(&bytes[..n]).unwrap()),
            Ok(reply)
        );
    }
}
#[test]
fn alignment_and_extent_bounds() {
    for n in 0..=4097u32 {
        let a = Alignment::new(n);
        assert_eq!(a.is_some(), n >= 2 && n.is_power_of_two());
        if let Some(a) = a {
            assert_eq!(Alignment::parse(a.raw()), Ok(a));
            assert_eq!(a.bytes(), n);
        }
    }
    for (address, bytes) in [(u64::MAX, 1), (0, 0), (u64::MAX - 7, 8)] {
        assert!(Block { address, bytes }.end().is_none());
    }
}
proptest! {
    #[test]
    fn packed_address_pairs(data in proptest::collection::vec((any::<u64>(),any::<u32>()),0..=64)){
        let entries=data.iter().map(|&(address,bytes)|Block{address,bytes}).collect::<Vec<_>>();
        let request=Request::Free(Release{blocks:Blocks::new(&entries).unwrap(),client:None,processor:Some(Processor::Modem)});
        let mut bytes=[0;memshare::MAX_REQUEST];
        let n=request.write(&mut bytes,1).unwrap();
        prop_assert_eq!(Request::parse(Message::parse(&bytes[..n]).unwrap()),Ok(request));
    }
    #[test]
    fn allocation_bits(bytes:u32,client:u32,sequence:u32,contiguous in proptest::option::of(any::<bool>()),alignment in 0..=11u32){
        let request=Request::Allocate(Allocate{bytes,key:Key{client,..KEY},sequence,contiguous,alignment:Some(Alignment::parse(alignment).unwrap())});
        let mut raw=[0;64];
        let n=request.write(&mut raw,1).unwrap();
        prop_assert_eq!(Request::parse(Message::parse(&raw[..n]).unwrap()),Ok(request));
    }
}
