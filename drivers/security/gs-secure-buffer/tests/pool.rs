//! Lease lifetimes, preflight and independent firmware address resolution.
use gs_secure_buffer::{
    Config, Controller, Error, Fault, Invalid, Kind, Placement, State, Unsupported, wire,
};
use gs_secure_buffer_model::{Injection, Model};
use hw::{BusAddr, DmaBuffer, NopHal, Segment, dma::HostDma};
use proptest::prelude::*;

const PAGE: usize = 4096;
const CFG: Config = Config {
    protection_id: 41,
    alignment: 4096,
    kind: Kind::Chunks,
    video_padding: false,
    dynamic: false,
};
const EMPTY: Segment = Segment::new(BusAddr(0), 0);
fn page(base: u64) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0xff; PAGE], BusAddr(base))
}

#[test]
fn lend_and_retry() {
    let mut c = Controller::<_, 1>::new();
    let mut bus = Model::default();
    let mut chunks = [page(0x3000), page(0x1000), page(0x8000)];
    let mut scratch = [EMPTY; 4];
    let token = c
        .reserve(
            &NopHal,
            CFG,
            9000,
            Placement::First,
            &mut chunks,
            &mut scratch,
        )
        .unwrap();
    assert_eq!(c.window(&token), Err(Error::Invalid(Invalid::State)));
    bus.inject(Injection::Reject);
    assert_eq!(
        c.lend(&NopHal, &mut bus, &token),
        Err(Error::Device(Fault::Transfer(hw::Kind::Device)))
    );
    assert_eq!(c.state(&token), Ok(State::Reserved));
    let w = c.lend(&NopHal, &mut bus, &token).unwrap();
    assert_eq!(c.window(&token), Ok(w));
    for (offset, phys) in [(0, 0x3000), (0x1000, 0x1000), (0x2fff, 0x8fff)] {
        assert_eq!(
            bus.translate(41, w.addr.offset(offset)),
            Some(BusAddr(phys))
        );
    }
    assert_eq!(bus.translate(41, w.addr.offset(0x3000)), None);
    assert_eq!(bus.translate(42, w.addr), None);
    assert!(c.release(&NopHal, &token).is_err());
    bus.inject(Injection::Reject);
    assert!(c.reclaim(&NopHal, &mut bus, &token).is_err());
    assert_eq!(c.state(&token), Ok(State::Reclaiming));
    assert!(c.window(&token).is_err());
    c.reclaim(&NopHal, &mut bus, &token).unwrap();
    let b = c.release(&NopHal, &token).unwrap();
    assert_eq!(b.segments[3], EMPTY);
    assert!(b.pages.iter().all(|p| p.bytes().iter().all(|&v| v == 0)));
    assert_eq!(c.state(&token), Err(Error::Invalid(Invalid::Lease)));
    let next = c
        .reserve(&NopHal, CFG, 9000, Placement::First, b.pages, b.segments)
        .unwrap();
    assert_ne!(c.state(&token), Ok(State::Reserved));
    assert!(c.lend(&NopHal, &mut bus, &token).is_err());
    assert_eq!(c.lend(&NopHal, &mut bus, &next), Ok(w));
    c.reclaim(&NopHal, &mut bus, &next).unwrap();
    c.release(&NopHal, &next).unwrap();
}

#[test]
fn lost_lend() {
    let mut chunks = [page(0x3000)];
    let mut scratch = [EMPTY];
    let mut c = Controller::<_, 1>::new();
    let mut service = Model::default();
    let l = c
        .reserve(&NopHal, CFG, 1, Placement::First, &mut chunks, &mut scratch)
        .unwrap();
    service.inject(Injection::Lost);
    assert_eq!(c.lend(&NopHal, &mut service, &l), Err(Error::Gone));
    assert_eq!(service.grants().len(), 1);
    assert_eq!(c.state(&l), Ok(State::Quarantined));
    assert!(c.release(&NopHal, &l).is_err());
    assert!(c.reclaim(&NopHal, &mut service, &l).is_err());
    drop(service);
    c.after_reset(&NopHal);
    c.release(&NopHal, &l).unwrap();
}

#[test]
fn duplicate_handles_pin_both_buffers() {
    let mut left = [page(0x10000)];
    let mut right = [page(0x20000)];
    let mut one = [EMPTY];
    let mut two = [EMPTY];
    let mut pool = Controller::<_, 2>::new();
    let mut service = Model::default();
    let first = pool
        .reserve(&NopHal, CFG, 77, Placement::First, &mut left, &mut one)
        .unwrap();
    let second = pool
        .reserve(&NopHal, CFG, 77, Placement::First, &mut right, &mut two)
        .unwrap();
    pool.lend(&NopHal, &mut service, &first).unwrap();
    service.inject(Injection::Duplicate);
    assert_eq!(
        pool.lend(&NopHal, &mut service, &second),
        Err(Error::Device(Fault::Handle))
    );
    for key in [&first, &second] {
        assert_eq!(pool.state(key), Ok(State::Quarantined));
        assert!(pool.release(&NopHal, key).is_err());
    }
    assert_eq!(pool.occupied(), 2);
}

#[test]
fn fixed_holes_and_upper_limit() {
    let mut chunks = [page(0x1000), page(0x3000), page(0x5000)];
    let mut scratch = [EMPTY; 3];
    let mut c = Controller::<_, 3>::new();
    let mut b = Model::default();
    let dynamic = Config {
        dynamic: true,
        ..CFG
    };
    let mut keys = Vec::new();
    for ((d, s), placement) in chunks.chunks_mut(1).zip(scratch.chunks_mut(1)).zip([
        Placement::At(BusAddr(wire::BASE)),
        Placement::At(BusAddr(wire::END - 4096)),
        Placement::First,
    ]) {
        keys.push(c.reserve(&NopHal, dynamic, 17, placement, d, s).unwrap());
    }
    for (key, base) in keys
        .iter()
        .zip([wire::BASE, wire::END - 4096, wire::BASE + 4096])
    {
        assert_eq!(c.dynamic(key).unwrap().0.addr, BusAddr(base));
        assert_eq!(
            c.lend(&NopHal, &mut b, key),
            Err(Error::Unsupported(Unsupported::Dynamic))
        );
        assert!(c.window(key).is_err());
    }
    let p = c.release(&NopHal, &keys[0]).unwrap();
    let l = c
        .reserve(&NopHal, dynamic, 17, Placement::First, p.pages, p.segments)
        .unwrap();
    assert_eq!(c.dynamic(&l).unwrap().0.addr, BusAddr(wire::BASE));
    assert!(c.release(&NopHal, &keys[0]).is_err());
}

#[test]
fn reject_before_scrubbing() {
    for base in [0x3000, 0x4001, u64::MAX - 4095] {
        let mut pages = [page(0x3000), page(base)];
        let mut scratch = [EMPTY; 2];
        let mut c = Controller::<_, 2>::new();
        assert!(
            c.reserve(
                &NopHal,
                CFG,
                5000,
                Placement::First,
                &mut pages,
                &mut scratch
            )
            .is_err()
        );
        assert_eq!(c.occupied(), 0);
        assert_eq!(pages[0].read_u32_le(0), u32::MAX);
    }
}

#[test]
fn overlapping_reservations() {
    let mut left = [page(0x3000), page(0x6000)];
    let mut one = [EMPTY; 2];
    let mut right = [page(0x4000)];
    let mut two = [EMPTY];
    let mut alias = [page(0x6000)];
    let mut three = [EMPTY];
    let mut pool = Controller::<_, 2>::new();
    let token = pool
        .reserve(&NopHal, CFG, 6000, Placement::First, &mut left, &mut one)
        .unwrap();
    assert_eq!(
        pool.reserve(
            &NopHal,
            CFG,
            1,
            Placement::At(BusAddr(wire::BASE + 4096)),
            &mut right,
            &mut two
        )
        .unwrap_err(),
        Error::Invalid(Invalid::Overlap)
    );
    assert_eq!(
        pool.reserve(&NopHal, CFG, 1, Placement::First, &mut alias, &mut three)
            .unwrap_err(),
        Error::Invalid(Invalid::Overlap)
    );
    assert_eq!(pool.occupied(), 1);
    pool.release(&NopHal, &token).unwrap();
}

proptest! {
    #[test]
    fn sizing(n:u32, shift in 12..=24u32, chunks:bool, video:bool){
        let a=1u32<<shift;
        let cfg=Config{kind:if chunks {Kind::Chunks}else{Kind::Contiguous},video_padding:video,alignment:a,..CFG};
        let expected=(u64::from(n)+if !chunks && video {512}else{0}).div_ceil(u64::from(a))*u64::from(a);
        if n==0 || expected>3<<30 {
            prop_assert!(cfg.layout(n).is_err());
        } else {
            let plan=cfg.layout(n).unwrap();
            prop_assert_eq!(u64::from(plan.bytes),expected);
            prop_assert_eq!(plan.chunk_size*plan.count,plan.bytes);
            prop_assert_eq!(plan.chunk_size,if chunks {a}else{plan.bytes});
        }
    }
    #[test]
    fn tags(a:u32, id:u32){
        let packed=wire::tag(a,id).to_le_bytes();
        prop_assert_eq!(&packed[..4],&id.to_le_bytes());
        prop_assert_eq!(&packed[4..],&a.to_le_bytes());
    }
}

#[test]
fn unsupported_legacy_and_lost_reclaim() {
    let mut c = Controller::<_, 1>::new();
    let mut pages = [page(0x1000)];
    let mut scratch = [EMPTY];
    let token = c
        .reserve(
            &NopHal,
            Config {
                kind: Kind::Contiguous,
                video_padding: true,
                ..CFG
            },
            1800,
            Placement::First,
            &mut pages,
            &mut scratch,
        )
        .unwrap();
    let mut legacy = Model::new(gs_secure_buffer_model::ModelConfig {
        api: 4,
        ..Default::default()
    });
    assert_eq!(
        c.lend(&NopHal, &mut legacy, &token),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    let mut service = Model::default();
    c.lend(&NopHal, &mut service, &token).unwrap();
    service.inject(Injection::Lost);
    assert_eq!(c.reclaim(&NopHal, &mut service, &token), Err(Error::Gone));
    assert_eq!(service.grants().len(), 0);
    assert_eq!(c.state(&token), Ok(State::Reclaiming));
    assert!(c.release(&NopHal, &token).is_err());
    drop(service);
    c.after_reset(&NopHal);
    c.release(&NopHal, &token).unwrap();
}
