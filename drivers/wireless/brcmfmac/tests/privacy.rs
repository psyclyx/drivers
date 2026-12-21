//! Firmware scan-MAC command framing, failure and delayed completion.
mod common;
use brcmfmac::{
    Control, Error, Fault, Flow, Invalid, Slot,
    wire::wl::scan::{Address, Scans},
};
use brcmfmac_model::{Fault as Inject, Station};
use common::*;
use eth::MacAddr;
use hw::time::us;
use proptest::prelude::*;

fn setup(s: &S) -> Control<D> {
    s.with_device(|m, _| m.station = Some(Station::new(KEY.source.0, vec![])));
    Control::new(s.alloc(256, 128), s.alloc(256, 128))
}

#[test]
fn firmware_layout_and_mask_validation() {
    assert_eq!(
        Address::LINUX.encode().unwrap(),
        [
            2, 0, 16, 0, 2, 0, 0, 0, 0, 0, 252, 255, 255, 255, 255, 255, 9, 0, 0, 0,
        ]
    );
    for address in [
        Address {
            base: MacAddr([0; 6]),
            ..Address::LINUX
        },
        Address {
            base: MacAddr([1, 2, 3, 4, 5, 6]),
            ..Address::LINUX
        },
        Address {
            random: [255; 6],
            ..Address::LINUX
        },
        Address {
            scans: Scans::NONE,
            ..Address::LINUX
        },
        Address {
            scans: Scans::PER_PROBE,
            ..Address::LINUX
        },
        Address {
            scans: Scans(65),
            ..Address::LINUX
        },
    ] {
        assert_eq!(address.encode(), Err(Invalid::Command.into()));
    }
}

#[test]
fn scan_classes_and_rotation_persist_until_disabled() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut control = setup(&s);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert!(matches!(
        s.run(c.scan_address(Address::LINUX)),
        Err(Error::Device(Fault::Command { status: -2, .. }))
    ));
    s.run(c.scan_privacy(true)).unwrap();
    let base = MacAddr([2, 3, 4, 5, 6, 7]);
    let scans = Scans::ROAM | Scans::PREFERRED | Scans::PER_PROBE | Scans::PER_CHANNEL;
    let choice = Address::from_keep_mask(base, [255, 255, 15, 0, 0, 0], scans);
    s.run(c.scan_address(choice)).unwrap();
    s.with_device(|m, _| {
        let peer = m.station.as_mut().unwrap();
        assert_eq!(
            peer.scan_address,
            Some((base.0, [0, 0, 0, 255, 255, 255], 54))
        );
        peer.reject = Some((0, -23));
    });
    assert!(matches!(
        s.run(c.scan_address(Address::LINUX)),
        Err(Error::Device(Fault::Command { status: -23, .. }))
    ));
    s.run(c.scan_privacy(false)).unwrap();
    s.with_device(|m, _| assert_eq!(m.station.as_ref().unwrap().scan_address, None));
}

#[test]
fn delayed_address_reply_drains_before_disable() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut control = setup(&s);
    {
        let mut c = control.session(&mut radio, &s, 0, |_| panic!());
        s.run(c.scan_privacy(true)).unwrap();
        s.with_device(|m, _| m.inject(Inject::Pause));
        assert!(
            s.run_within(us(1), c.scan_address(Address::LINUX))
                .is_none()
        );
    }
    assert!(control.pending());
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(s.run(c.scan_privacy(false)), Err(Invalid::Busy.into()));
    s.run(c.finish(&mut [])).unwrap();
    s.with_device(|m, _| {
        let info = m.station.as_ref().unwrap().scan_address.unwrap();
        assert_eq!(info, (Address::LINUX.base.0, Address::LINUX.random, 9));
    });
    s.run(c.scan_privacy(false)).unwrap();
    assert!(!control.pending());
}

proptest! {
    #[test]
    fn keep_mask_never_releases_prefix_or_address_class(keep in any::<[u8;6]>(),random in any::<[u8;6]>()) {
        let base=MacAddr([2,3,4,5,6,7]);
        let mask=Address::from_keep_mask(base,keep,Scans::PREFERRED);
        let data=mask.encode().unwrap();
        let result:[u8;6]=core::array::from_fn(|i|(base.0[i]&!data[10+i])|(random[i]&data[10+i]));
        prop_assert_eq!(result[0]&3,2);
        for i in 0..6 {
            if keep[i]!=0 {
                prop_assert_eq!(result[i],base.0[i]);
            }else if i!=0{
                prop_assert_eq!(result[i],random[i]);
            }
        }
    }
}
