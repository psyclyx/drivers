//! Monitor handoff, routing and interlock.
mod common;
use common::{rgb, world};
use exynos_dpp::{
    Channel, Error, Fault, Frame, Invalid, Protection, Unsupported, regs::RDMA_MST_SECURITY,
};
use exynos_dpp_model::{Stall, monitor};
use hw::Kind;
use proptest::prelude::*;

#[test]
fn shared_route() {
    let (left, mut first) = world(Channel::Graphics(5));
    let (right, mut last) = world(Channel::Video(11));
    let mut a = monitor(&left, left.mmio());
    let mut b = monitor(&right, right.mmio());
    let mut p = Protection::new(0).unwrap();
    let mut routes = Vec::new();
    let mut route = |v| routes.push(v);
    p.set(&mut first, &mut a, true, &mut route).unwrap();
    p.set(&mut first, &mut a, true, &mut route).unwrap();
    p.set(&mut last, &mut b, true, &mut route).unwrap();
    assert_eq!(p.mask(), (1 << 5) | (1 << 11));
    p.set(&mut first, &mut a, false, &mut route).unwrap();
    assert_eq!(p.mask(), 1 << 11);
    assert!(p.active());
    right.run(last.recover(&right)).unwrap();
    right.with_device(|d, _| assert_eq!(d.reg(0, RDMA_MST_SECURITY), 0));
    p.set(&mut last, &mut b, false, &mut route).unwrap();
    assert!(!p.active());
    assert_eq!(routes, [true, false]);
    left.with_device(|d, _| {
        assert_eq!(
            d.calls,
            [
                [0x8200_2010, 0, 8, 1, 0, 0, 0, 0],
                [0x8200_2010, 0, 8, 0, 0, 0, 0, 0]
            ]
        );
    });
    right.with_device(|d, _| {
        assert_eq!(
            d.calls,
            [
                [0x8200_2010, 0, 29, 1, 0, 0, 0, 0],
                [0x8200_2010, 0, 29, 0, 0, 0, 0, 0]
            ]
        );
    });
}
#[test]
fn refused() {
    let (s, mut c) = world(Channel::Video(7));
    let mut m = monitor(&s, s.mmio());
    let mut p = Protection::new(0).unwrap();
    let mut route = Vec::new();
    let rejected = Err(Error::Device(Fault::Protection(0xffff_fffd)));
    s.with_device(|d, _| d.inject(Some(Stall::Refuse)));
    assert_eq!(p.set(&mut c, &mut m, true, |v| route.push(v)), rejected);
    assert_eq!(route, [true, false]);
    assert!(!p.active());
    s.with_device(|d, _| d.inject(None));
    p.set(&mut c, &mut m, true, |v| route.push(v)).unwrap();
    s.with_device(|d, _| d.inject(Some(Stall::Refuse)));
    assert_eq!(p.set(&mut c, &mut m, false, |v| route.push(v)), rejected);
    assert_eq!(route, [true, false, true]);
    assert_eq!(p.mask(), 1 << 7);
    assert_eq!(p.uncertain(), 0);
}
#[test]
fn interlock() {
    let (s, mut c) = world(Channel::Video(13));
    let mut p = Protection::new(0).unwrap();
    let mut m = monitor(&s, s.mmio());
    let mut routes = vec![];
    s.with_device(|d, _| d.inject(Some(Stall::Security)));
    assert_eq!(
        p.set(&mut c, &mut m, true, |v| routes.push(v)),
        Err(Error::Device(Fault::Security(1)))
    );
    assert_eq!(p.uncertain(), 1 << 13);
    assert!(p.active());
    let src = rgb();
    let frame = Frame::linear(&src);
    assert_eq!(c.submit(&s, &frame), Err(Error::Invalid(Invalid::State)));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.submit(&s, &frame), Err(Error::Invalid(Invalid::State)));
    s.with_device(|d, _| d.inject(None));
    p.set(&mut c, &mut m, true, |v| routes.push(v)).unwrap();
    assert_eq!(p.uncertain(), 0);
    c.submit(&s, &frame).unwrap();
    assert_eq!(
        p.set(&mut c, &mut m, false, |v| routes.push(v)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(routes, [true]);
}
#[test]
fn lost_reply() {
    let (s, mut c) = world(Channel::Graphics(0));
    let mut p = Protection::new(0).unwrap();
    let mut m = monitor(&s, s.mmio());
    let mut routes = vec![];
    p.set(&mut c, &mut m, true, |v| routes.push(v)).unwrap();
    let mut broken = smccc_model::Model::default();
    broken.replies.push_back(Err(Kind::Timeout));
    assert_eq!(
        p.set(&mut c, &mut broken, false, |v| routes.push(v)),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert_eq!(p.uncertain(), 1);
    assert_eq!(p.mask(), 1);
    assert_eq!(routes, [true]);
    p.set(&mut c, &mut m, false, |v| routes.push(v)).unwrap();
    assert!(!p.active());
    assert_eq!(routes, [true, false]);
}
#[test]
fn invalid_targets() {
    assert!(Protection::new(1 << 14).is_err());
    for channel in [
        Channel::Corner,
        Channel::Writeback,
        Channel::Video(14),
        Channel::Graphics(15),
    ] {
        let (s, mut c) = world(channel);
        let mut m = monitor(&s, s.mmio());
        assert_eq!(
            Protection::new(0)
                .unwrap()
                .set(&mut c, &mut m, true, |_| panic!()),
            Err(Error::Unsupported(Unsupported::Protection))
        );
        s.with_device(|d, _| assert_eq!(d.calls.len(), 0));
    }
}
proptest! {
    #[test]
    fn service_ids(index in any::<u8>(),video in any::<bool>()){
        let ids=[3,4,5,6,7,8,9,25,26,27,28,29,30,31];
        let channel=if video{Channel::Video(index)}else{Channel::Graphics(index)};
        prop_assert_eq!(channel.protection(),ids.get(index as usize).map(|v|(index,*v)));
    }
    #[test]
    fn ownership(mask in 0..0x4000u16,index in 0..14u8){
        let (s,mut c)=world(Channel::Graphics(index));
        let mut m=monitor(&s,s.mmio());
        let other=mask&!(1<<index);
        let mut p=Protection::new(other).unwrap();
        let mut route=Vec::new();
        p.set(&mut c,&mut m,true,|v|route.push(v)).unwrap();
        prop_assert_eq!(p.mask(),mask|(1<<index));
        p.set(&mut c,&mut m,false,|v|route.push(v)).unwrap();
        prop_assert_eq!(p.mask(),other);
        prop_assert_eq!(route,if other==0{vec![true,false]}else{vec![]});
    }
}
