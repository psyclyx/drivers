//! Stateful tables and sparse traffic matrices.
use hw::ByteSource;
use ipa::{
    Error,
    nat::{Flow, Index, Ipv4, Ipv6, Pdn},
    stats::{Counter, Drops, Tethering, Traffic},
};
use proptest::prelude::*;
const FLOW: Flow = Flow {
    redirect: false,
    enabled: true,
    time: 0x70_6050,
    protocol: 17,
};
#[test]
fn ipv4_nat_and_pdn() {
    let entry = Ipv4 {
        private: 0x0a00_0004,
        target: 0xc000_0201,
        next: 299,
        public_port: 8443,
        private_port: 32768,
        target_port: 443,
        ip_checksum: 0xcafe,
        flow: FLOW,
        previous: 14,
        index: 20,
        pdn: 3,
        transport_checksum: 0x1234,
    };
    let out = entry.encode().unwrap();
    assert_eq!(out[..].u64_at(16), 0x1170_6050_8000_cafe);
    assert_eq!(out[..].u64_at(24), 0x1234_3000_0014_000e);
    assert_eq!(Ipv4::read(&out[..], 0), Ok(entry));
    assert_eq!(Ipv4::read(&out[..], 1), Err(Error::Length));
    assert_eq!(Ipv4 { pdn: 16, ..entry }.encode(), Err(Error::Range));
    let i = Index { entry: 1, next: 18 };
    assert_eq!(i.encode(), [1, 0, 18, 0]);
    assert_eq!(Index::read(&i.encode()[..], 0), Ok(i));
    let p = Pdn {
        address: 2,
        source: 5,
        destination: 6,
    };
    let b = p.encode();
    assert_eq!(b[..].u64_at(8), 6);
    assert_eq!(Pdn::read(&b[..], 0), Ok(p));
}
#[test]
fn tracking() {
    let entry = Ipv6 {
        source: 0x2001_0db8_0000_0000_0000_0000_0000_0001,
        destination: 2,
        flow: FLOW,
        next: 255,
        destination_port: 65535,
        source_port: 2000,
        outbound: true,
        inbound: false,
        previous: 445,
    };
    let out = entry.encode().unwrap();
    assert_eq!(out[..].u64_at(8), 0x2001_0db8_0000_0000);
    assert_eq!(out[..].u64_at(40), 0x0040_07d0_ffff_00ff);
    assert_eq!(out[..].u64_at(48), 0x01bd_0000_0000_0000);
    assert_eq!(Ipv6::read(&out[..], 0), Ok(entry));
    assert_eq!(Ipv6::read(&out[..], usize::MAX), Err(Error::Length));
    assert_eq!(
        Ipv6 {
            flow: Flow {
                time: 1 << 24,
                ..FLOW
            },
            ..entry
        }
        .encode(),
        Err(Error::Range)
    );
}
#[test]
fn packed_stats() {
    let mut src = [0; 48];
    src[24..32].copy_from_slice(&(1u64 << 33).to_le_bytes());
    src[32] = 3;
    src[36] = 4;
    src[40] = 5;
    assert_eq!(
        Traffic::quota(&src[..], 0x8000_0008, 31),
        Ok(Traffic {
            ipv4_bytes: 1 << 33,
            ipv4_packets: 3,
            ipv6_bytes: 5,
            ipv6_packets: 4
        })
    );
    assert_eq!(Traffic::quota(&src[..], 1, 31), Err(Error::Range));
    assert_eq!(
        Drops::read(&0x1234_5680_abcd_ef12u64.to_le_bytes()[..], 0x80, 7),
        Ok(Drops {
            bytes: 0x80_abcd_ef12,
            packets: 0x12_3456
        })
    );
    let counter = Counter {
        hash: 2,
        packets: 33,
        bytes: 0x1_4000_aaaa,
    };
    src[32..].copy_from_slice(&counter.encode());
    assert_eq!(Counter::read(&src[..], 3), Ok(counter));
    assert_eq!(Counter::read(&src[..], 0), Err(Error::Range));
    assert_eq!(Counter::read(&src[..], 4), Err(Error::Length));
}
#[test]
fn sparse_matrix() {
    let mut d = [0; 32];
    d[2] = 0x100;
    d[5] = 0x8000_0010;
    let t = Tethering::new(&d);
    assert_eq!(t.sources(), 0x24);
    assert_eq!(t.bytes(), 88);
    let mut dst = [0x22; 90];
    t.initialize(&mut dst).unwrap();
    assert_eq!(dst[..].u64_at(0), 0x2_0000_0100);
    assert_eq!(dst[..].u64_at(8), 0x5_8000_0010);
    assert_eq!(dst[88], 0x22);
    assert_eq!(t.offset(2, 8), Some(16));
    assert_eq!(t.offset(5, 31), Some(64));
    assert_eq!(t.offset(5, 29), None);
    dst[76] = 42;
    assert_eq!(t.read(&dst[..], 5, 31).unwrap().ipv6_packets, 42);
    assert_eq!(t.initialize(&mut dst[..87]), Err(Error::Capacity));
}
proptest! {
 #[test]
 fn arbitrary_matrices(m in any::<[u32;32]>(),i in 0..35u8,j in 0..35u8){
 let t=Tethering::new(&m);
 if let Some(offset)=t.offset(i,j){
 prop_assert!(offset+24<=t.bytes());
 let mut dst=vec![0xaa;t.bytes()];t.initialize(&mut dst).unwrap();
 let row=(0..i).filter(|&x|m[usize::from(x)]!=0).count();
 let mask=dst[..].u32_at(row*8);prop_assert_eq!(mask,m[usize::from(i)]);
 prop_assert_eq!(offset,dst[..].u32_at(row*8+4) as usize*8+24*(mask & ((1<<j)-1)).count_ones() as usize);
 }
 }
}
