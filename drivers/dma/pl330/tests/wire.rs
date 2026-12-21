//! Pure instruction offsets and byte encodings.
mod common;
use common::{FIFO, LINE};
use dma::{Cyclic, Direction, Transfer};
use hw::{AmbaId, BusAddr, Segment};
use pl330::{Binding, Capabilities, Quirks, Unsupported, regs as r, wire::Encoding};
use proptest::prelude::*;
fn encoding(quirks: Quirks) -> Encoding {
    let caps = Capabilities::decode(
        AmbaId(0x0024_1330),
        r::Config(31 << 12 | 1),
        r::Data(31 << 20 | 3),
        0,
        0,
    )
    .unwrap();
    Encoding {
        caps,
        quirks,
        binding: Binding {
            channel: 0,
            event: 0,
            request: Some(LINE),
        },
        extended: true,
    }
}
#[test]
fn exact_request_variants() {
    let segments = [Segment::new(BusAddr(0x400), 16)];
    let x = Transfer::Scatter {
        direction: Direction::ToDevice,
        peripheral: FIFO,
        segments: &segments,
    };
    for (quirks, expected) in [
        (Quirks::NONE, &[0x35, 248, 0x32, 248, 7, 0x2b, 248][..]),
        (Quirks::SAMSUNG, &[0x32, 248, 7, 11, 0x35, 248]),
        (Quirks::NO_FLUSHP, &[0x32, 248, 7, 0x2b, 248]),
    ] {
        let mut code = Vec::new();
        let p = encoding(quirks)
            .assemble(x, 64, |i, b| {
                assert_eq!(code.len(), i);
                code.extend_from_slice(b);
            })
            .unwrap();
        assert_eq!(&code[..12], &[0xbc, 0, 0, 4, 0, 0, 0xbc, 2, 0, 0x18, 0, 0]);
        assert_eq!(&code[18..p.bytes - 4], expected);
        assert_eq!(&code[p.bytes - 4..], &[0x13, 0x34, 0, 0]);
        assert_eq!((p.read_high, p.write_high), (0, 3));
    }
}
#[test]
fn cyclic_address_rollover_normalizes_one_past() {
    let ring = Cyclic {
        buffer: Segment::new(BusAddr(0x0002_ffff_fc00), 1024),
        period: 128,
    };
    let plan = encoding(Quirks::SAMSUNG)
        .measure(common::transfer(ring), 512)
        .unwrap();
    assert_eq!(plan.position(0), ring.buffer.addr);
    assert_eq!(plan.position(0xffff_ff00), ring.buffer.addr.offset(768));
}
proptest! {
    #[test]
    fn copied_lengths(n in 1u32..1_000_000){
        let t=Transfer::Copy{source:Segment::new(BusAddr(0x1000),n),destination:BusAddr(0x20_0000)};
        let e=encoding(Quirks::NONE);
        let plan=e.measure(t,4096).unwrap();
        let mut size=0;
        prop_assert_eq!(e.assemble(t,plan.bytes,|i,b|{assert_eq!(size,i);size+=b.len();}),Ok(plan));
        prop_assert_eq!(size,plan.bytes);
        let short=e.assemble(t,size-1,|_,_|panic!("partial publication"));
        prop_assert_eq!(short,Err(Unsupported::Capacity.into()));
    }
    #[test]
    fn cyclic_program_is_self_contained(period in 1u32..5000,count in 1u32..300){
        let ring=Cyclic{buffer:Segment::new(BusAddr(0x2000),period*4*count),period:period*4};
        let mut code=Vec::new();
        let p=encoding(Quirks::SAMSUNG).assemble(common::transfer(ring),512,|_,b|code.extend_from_slice(b));
        if count>256{
            prop_assert_eq!(p,Err(Unsupported::Loop.into()));
            prop_assert!(code.is_empty());
        }else{
            let len=p.unwrap().bytes;
            prop_assert_eq!(code[len-2],0x2c);
            prop_assert_eq!(usize::from(code[len-1]),len-2);
            prop_assert_eq!(u32::from(code[15])+1,count);
        }
    }
}
