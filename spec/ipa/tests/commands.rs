//! Independent immediate command sequences in little-endian word order.
use hw::BusAddr;
use ipa::{
    Error, Ip, MAX_TAG,
    command::{
        self, Bank, Clear, Command as C, Dma, Init, Location, Lookup, Nat, Pipeline, Region, Table,
        Task, Update, Write,
    },
    nat,
};
use proptest::prelude::*;

fn golden(c: C, opcode: u16, words: &[u64]) {
    let enc = c.encode().unwrap();
    let bytes = words
        .iter()
        .flat_map(|x| x.to_le_bytes())
        .collect::<Vec<_>>();
    assert_eq!(enc.opcode(), opcode);
    assert_eq!(enc.bytes(), bytes);
    assert_eq!(command::size(opcode), Some(bytes.len()));
    assert_eq!(C::decode(opcode, &bytes), Ok(c));
    assert_eq!(C::decode(opcode, &bytes[1..]), Err(Error::Length));
    assert!(C::decode(opcode | 0x8000, &bytes).is_err());
}
const REGION: Region = Region {
    system: BusAddr(0x1_0000_0000),
    local: 0x440,
    size: 0x50,
};
const LOOKUP: Lookup = Lookup {
    table: 3,
    base: Location::system(BusAddr(0x3_4000_0000)),
    extra: Location::local(0x480),
    entries: 1023,
    collisions: 24,
};
#[test]
fn filter_route_and_header() {
    let plain = Region {
        system: BusAddr(0x3_1000_0100),
        local: 0x180,
        size: 0x20,
    };
    for (op, table) in [
        (3, Table::Filter(Ip::V4)),
        (4, Table::Filter(Ip::V6)),
        (7, Table::Route(Ip::V4)),
        (8, Table::Route(Ip::V6)),
    ] {
        golden(
            C::Table(Init {
                table,
                hash: REGION,
                plain,
            }),
            op,
            &[0x1_0000_0000, 0x1_8002_0044_0050, 0x3_1000_0100],
        );
        golden(
            C::Table(Init {
                table,
                hash: Region::EMPTY,
                plain,
            }),
            op,
            &[0, 0x1_8002_0000_0000, 0x3_1000_0100],
        );
    }
    golden(C::LocalHeader(REGION), 9, &[0x1_0000_0000, 0x44_0050]);
    golden(
        C::SystemHeader(BusAddr(0x3_4000_0000)),
        10,
        &[0x3_4000_0000],
    );
}
#[test]
fn pipeline_ops_and_extended_offsets() {
    golden(
        C::Register(Write {
            offset: 0xa_2340,
            value: 0x1f,
            mask: 0xff,
            pipeline: Pipeline::FULL,
        }),
        0x40c,
        &[0x1f_2340_5000, 255],
    );
    golden(
        C::barrier(Pipeline {
            skip: false,
            clear: Clear::Source,
        }),
        0x20c,
        &[0, 0],
    );
    golden(
        C::Memory(Dma {
            region: REGION,
            read: true,
            clear: true,
            pipeline: Pipeline::HPS,
        }),
        19,
        &[0x1_0440_0050_8000, 0x1_0000_0000],
    );
    golden(
        C::Memory(Dma {
            region: REGION,
            read: false,
            clear: false,
            pipeline: Pipeline::SKIP,
        }),
        0x113,
        &[0x440_0050_0000, 0x1_0000_0000],
    );
    golden(C::Packet(25), 16, &[25]);
    golden(C::Tag(MAX_TAG), 20, &[0xffff_ffff_ffff_0000]);
    golden(
        C::Task(Task {
            address: 0x4000,
            length: 33,
            packet: 44,
            complete: true,
            end: true,
            flush: false,
            lock: true,
            unlock: false,
        }),
        0x111,
        &[0x4000_0021_5800, 44],
    );
}
#[test]
fn nat_track_and_updates() {
    let n = Nat {
        rules: LOOKUP,
        index: Location::local(0x800),
        extra: Location::system(BusAddr(0x3_5000_0000)),
        pdn: 0xabc,
    };
    golden(
        C::Nat(n),
        5,
        &[0x3_4000_0000, 0x480, 0x800, 0x3_5000_0000, 0xabc_0183_ff63],
    );
    golden(C::Track(LOOKUP), 23, &[0x3_4000_0000, 0x480, 0x0183_ff23]);
    let up = Update::new(LOOKUP, Bank::TrackExtra, 2, 4, 0xabcd).unwrap();
    golden(C::Update(up), 14, &[0xab_cd00_0000_8453]);
    for kind in 0..6 {
        let b = Bank::parse(kind).unwrap();
        let end = nat::size(LOOKUP, b) / b.stride();
        let last = Update::new(LOOKUP, b, end as u16 - 1, b.stride() as u8 - 2, 1).unwrap();
        assert_eq!(last.offset + 2, nat::size(LOOKUP, b));
        assert_eq!(Update::new(LOOKUP, b, end as u16, 0, 1), Err(Error::Range));
        assert_eq!(Update::new(LOOKUP, b, 0, 1, 1), Err(Error::Range));
    }
}
#[test]
fn rejects_empty_tables_and_wrapping_ranges() {
    for c in [
        C::Tag(MAX_TAG + 1),
        C::Packet(32),
        C::Register(Write {
            offset: 4 << 18,
            value: 1,
            mask: 1,
            pipeline: Pipeline::HPS,
        }),
        C::Register(Write {
            offset: 3,
            value: 1,
            mask: 1,
            pipeline: Pipeline::HPS,
        }),
        C::Table(Init {
            table: Table::Route(Ip::V4),
            hash: Region::EMPTY,
            plain: Region::EMPTY,
        }),
        C::LocalHeader(Region::EMPTY),
        C::LocalHeader(Region {
            size: 4096,
            ..REGION
        }),
        C::LocalHeader(Region {
            local: 65500,
            ..REGION
        }),
        C::Memory(Dma {
            region: Region {
                system: BusAddr(u64::MAX),
                ..REGION
            },
            read: true,
            clear: false,
            pipeline: Pipeline::SKIP,
        }),
        C::Memory(Dma {
            region: REGION,
            read: false,
            clear: true,
            pipeline: Pipeline::SKIP,
        }),
        C::Track(Lookup { table: 8, ..LOOKUP }),
        C::Track(Lookup {
            entries: 4096,
            ..LOOKUP
        }),
        C::Track(Lookup {
            collisions: 1024,
            ..LOOKUP
        }),
    ] {
        assert!(c.encode().is_err());
    }
    assert_eq!(C::decode(511, &[]), Err(Error::Opcode));
    assert_eq!(C::decode(0x60c, &[0; 16]), Err(Error::Opcode));
    assert_eq!(C::decode(20, &1u64.to_le_bytes()), Err(Error::Reserved));
}
proptest! {
 #[test]
 fn round_trip_write(off in 0..1u32<<18,mask in any::<u32>(),value in any::<u32>(),skip in any::<bool>()){
 let c=C::Register(Write{offset:off*4,mask,value,pipeline:Pipeline{skip,clear:Clear::Source}});
 let e=c.encode().unwrap();prop_assert_eq!(C::decode(e.opcode(),e.bytes()),Ok(c));
 }
 #[test]
 fn accept_only_canonical_commands(opcode in 0u16..2048,bytes in any::<[u8;40]>()){
 let src=&bytes[..command::size(opcode).unwrap_or_default()];
 if let Ok(c)=C::decode(opcode,src){let enc=c.encode().unwrap();prop_assert_eq!(enc.opcode(),opcode); prop_assert_eq!(enc.bytes(),src);}
 }
}
