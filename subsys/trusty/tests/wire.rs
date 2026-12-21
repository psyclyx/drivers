//! Independent ABI checks.
use hw::{BusAddr, dma::HostDma};
use proptest::prelude::*;
use trusty::{Cache, Id, Request, Service, pages};
proptest! {
#[test]
fn identity(x in any::<u64>(), v in 0..=6u32, n in any::<u32>()){
let [l,h,s]=Request::memory(Service::Start,Id(x).compat(v),n).args;
let z=if v<4{x&0x0000_ffff_ffff_f000}else{x};
prop_assert_eq!([l,h,s],[z as u32,(z>>32) as u32,n]);
}
#[test]
fn physical(a in any::<u64>(),aligned in any::<bool>()){
let p=if aligned{a& !4095}else{a};
let d=HostDma::new([0u8;4096],BusAddr(p));
prop_assert_eq!(pages(&d).is_some(),p.is_multiple_of(4096) && p<=u64::MAX-4096);
}
}
#[test]
fn attributes() {
    assert_eq!(
        [
            Cache::Device,
            Cache::Posted,
            Cache::Uncached,
            Cache::WriteBack,
            Cache::Cached
        ]
        .map(Cache::attributes),
        [(0, 16), (4, 20), (68, 36), (238, 44), (255, 44)]
    );
}
