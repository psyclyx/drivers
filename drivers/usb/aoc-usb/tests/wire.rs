//! External USB descriptors and packed service messages.
mod common;
use aoc_usb::{
    Device, Direction, Invalid, Ring, Unsupported,
    wire::{Command, compatible},
};
use common::*;
use hw::BusAddr;
use proptest::prelude::*;
use usb::{Configuration, ParseContext, Speed};

#[test]
fn searches_every_alt_and_respects_class() {
    for (class, kind, expected) in [(1, 1, true), (1, 2, false), (0xff, 1, false)] {
        let bytes: [u8; 34] = [
            9, 2, 34, 0, 1, 1, 0, 128, 50, 9, 4, 0, 0, 0, class, 2, 0, 0, 9, 4, 0, 1, 1, class, 2,
            0, 0, 7, 5, 129, kind, 64, 0, 1,
        ];
        let c = Configuration::<2, 1, 0>::parse(
            &bytes,
            bytes.len(),
            ParseContext::new(Speed::High, 0x200),
        )
        .unwrap();
        assert_eq!(compatible(&c), expected);
    }
}

#[test]
fn no_truncation_or_boundary_crossing() {
    for (base, good) in [
        (0, false),
        (0x40, true),
        (0xffc0, false),
        (0x1f000, true),
        (0xffff_e000, true),
    ] {
        let ring = Ring {
            first: BusAddr(base),
            ..RING
        };
        assert_eq!(ring.validate().is_ok(), good);
    }
    for base in [0xffff_f000, 1 << 32, u64::MAX - 63] {
        let ring = Ring {
            first: BusAddr(base),
            ..RING
        };
        assert_eq!(ring.validate(), Err(Unsupported::Address.into()));
    }
    for ring in [
        Ring { free: 508, ..RING },
        Ring {
            per_segment: 4,
            ..RING
        },
        Ring {
            max_packet: 1025,
            ..RING
        },
    ] {
        assert_eq!(ring.validate(), Err(Invalid::Ring.into()));
    }
}

proptest! {
    #[test]
    fn slot_fields(bus in any::<u16>(),number in any::<u8>(),slot in any::<u8>(),connected in any::<bool>(),counter in any::<u8>()){
        let d=Device{bus,number,slot};
        let mut bytes=[0xcc;20];
        let r=Command::Connection(Some(d),connected).encode(counter,&mut bytes);
        prop_assert_eq!(r.is_ok(),bus!=0 && (1..128).contains(&number)&&slot!=0);
        if r.is_ok(){
            prop_assert_eq!(bytes[1],counter);
            prop_assert_eq!(&bytes[8..10],&bus.to_le_bytes());
            prop_assert_eq!(&bytes[10..18],&[number,0,slot,0,u8::from(connected),0,0,0]);
        } else {prop_assert_eq!(bytes,[0xcc;20]);}
        prop_assert_eq!(bytes[18],0xcc);
    }
    #[test]
    fn all_segment_sizes_and_boundaries(base in any::<u32>(),segments in 1u32..128,max in 1u16..1025){
        let first=u64::from(base)&!63;
        let ring=Ring{first:BusAddr(first),segments,max_packet:max,free:segments*255-1,..RING};
        let valid=first!=0 && (0..segments).all(|i|{
            let addr=first+u64::from(i)*4096;
            addr>>16==(addr+4095)>>16 && u32::try_from(addr+4095).is_ok()
        });
        prop_assert_eq!(ring.validate().is_ok(),valid);
    }
    #[test]
    fn short_destinations_never_partially_change(n in 0usize..44,counter in any::<u8>()){
        let mut bytes=[0xa5;44];
        prop_assert_eq!(Command::Isoch(Direction::Capture,RING).encode(counter,&mut bytes[..n]),Err(Invalid::Buffer.into()));
        prop_assert_eq!(bytes,[0xa5;44]);
    }
}
