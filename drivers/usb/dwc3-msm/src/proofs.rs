//! Bounds on the wrapper's role, wake and offload operations.
use crate::{
    Inputs, Link, Notice, Orientation, Role, Route, Session, Suspend, Wake,
    dbm::{Flags, Pipe},
    gsi::{Channel, Layout},
};
use hw::{BusAddr, Segment};

#[kani::proof]
fn role_selection() {
    let i = Inputs {
        id_grounded: kani::any(),
        vbus: kani::any(),
        data_capable: kani::any(),
        route: Route::Usb2,
    };
    let role = i.session().map(|s| s.role);
    assert_eq!(role == Some(Role::Host), i.id_grounded);
    assert_eq!(
        role == Some(Role::Device),
        !i.id_grounded && i.vbus && i.data_capable
    );
}

#[kani::proof]
fn p3_edges() {
    let mask: u32 = kani::any();
    let u3 = kani::any();
    let notice = Notice::decode(mask, u3);
    assert_eq!(notice, Notice::decode(mask & 0x303c, u3));
    assert_eq!(notice.p3.is_none(), mask & 12 == 0);
    if mask & 12 == 12 {
        assert_eq!(notice.p3, Some(u3));
    }
    assert_eq!(notice.wake_gadget, mask & 0x2000 != 0);
}

fn wake() -> Wake {
    match kani::any::<u8>() {
        0 => Wake::None,
        1 => Wake::Phy,
        _ => Wake::Power,
    }
}
#[kani::proof]
fn power_routing() {
    let session = Session {
        role: if kani::any() {
            Role::Host
        } else {
            Role::Device
        },
        route: if kani::any() {
            Route::Usb2
        } else {
            Route::Usb3(Orientation::Normal)
        },
    };
    let sleep = Suspend {
        link: match kani::any::<u8>() {
            0 => Link::Low,
            1 => Link::Full,
            2 => Link::High,
            3 => Link::Super,
            _ => Link::Empty,
        },
        usb2: wake(),
        usb3: wake(),
    };
    let mask = sleep.power_mask(session);
    assert_eq!(mask & !0x1028, 0);
    assert_eq!(mask & 0x20 != 0, sleep.usb2 == Wake::Power);
    if mask & 0x1008 != 0 {
        assert!(!sleep.suspend_ss(session));
        assert_eq!(session.role, Role::Host);
        assert_eq!(sleep.usb3, Wake::Power);
        assert!(session.route.super_speed());
    }
}

#[kani::proof]
fn dbm_endpoint() {
    let pipe = Pipe {
        channel: kani::any(),
        endpoint: kani::any(),
        fifo: Segment::new(BusAddr(kani::any()), kani::any()),
        flags: Flags(kani::any()),
        ioc: kani::any(),
    };
    if let Ok(v) = pipe.encode() {
        assert!(pipe.channel < 8);
        assert!(!pipe.ioc || pipe.channel < 4);
        assert!(pipe.endpoint >= 2 && pipe.endpoint < 32);
        assert_eq!((v >> 1) & 31, u32::from(pipe.endpoint));
        assert_eq!(v & !0x73f, 0);
        assert!(pipe.channel != 7 || v & 0x100 == 0);
    }
}

#[kani::proof]
fn gsi_geometry() {
    let c = Channel {
        interrupt: kani::any(),
        endpoint: kani::any(),
        buffers: kani::any(),
        kib: kani::any(),
        payload: Segment::new(BusAddr(kani::any()), kani::any()),
    };
    let core = BusAddr(kani::any());
    let ring = BusAddr(kani::any());
    if let Ok(info) = c.info(core, ring) {
        let trbs = if c.is_in() { 2 } else { 1 } * u32::from(c.buffers) + 2;
        assert_eq!(u32::from(info.len), trbs * 16);
        assert_eq!(info.last.0 + 16, ring.0 + u64::from(info.len));
        assert_eq!(info.last.0 >> 16, ring.0 >> 16);
        assert_eq!(info.start & 0xffff_ffff_ffff, ring.0);
        assert_eq!((info.start >> 48) & 31, u64::from(c.interrupt));
        assert!(info.depcmd.0 >= core.0 + 0xc82c && info.depcmd.0 < core.0 + 0xca00);
        assert!(info.count.0 >= core.0 + 0xc41c && info.count.0 < core.0 + 0xc600);
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn gsi_layout() {
    let layout = Layout {
        control: kani::any(),
        doorbell_lo: kani::any(),
        doorbell_hi: kani::any(),
        ring_lo: kani::any(),
        ring_hi: kani::any(),
        status: kani::any(),
    };
    let n: usize = kani::any();
    if layout.valid(n) {
        assert!(n > 0 && n < 32);
        assert!(layout.control >= 0x60 && layout.control < 0x800);
        assert!(layout.control != layout.status);
        let a = usize::from(layout.ring_lo);
        let b = usize::from(layout.ring_hi);
        assert!(a + n * 4 <= b || b + n * 4 <= a);
        assert!(a + n * 4 <= 0x800 && b + n * 4 <= 0x800);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn external_interrupts_are_distinct_and_follow_line_state() {
    use crate::wake::{Pins, Utmi};
    use hw::irq::Trigger;
    let s = Session {
        role: Role::Host,
        route: Route::Usb3(Orientation::Normal),
    };
    let sleep = Suspend {
        link: match kani::any::<u8>() {
            0 => Link::Low,
            1 => Link::High,
            2 => Link::Full,
            3 => Link::Super,
            _ => Link::Empty,
        },
        usb2: Wake::Phy,
        usb3: Wake::Phy,
    };
    let [dp, dm, ss]: [u8; 3] = kani::any();
    let pins = Pins {
        utmi: Some(Utmi::Separate { dp, dm }),
        pipe: Some(ss),
    };
    let Ok(mut plan) = pins.plan(s, sleep) else {
        assert!(dp == dm || dp == ss || dm == ss);
        return;
    };
    assert!(dp != dm && dp != ss && dm != ss);
    match sleep.link {
        Link::Low => assert_eq!(plan.next(), Some((dm, Trigger::Falling))),
        Link::High | Link::Full => assert_eq!(plan.next(), Some((dp, Trigger::Falling))),
        Link::Super | Link::Empty => {
            assert_eq!(plan.next(), Some((dp, Trigger::Rising)));
            assert_eq!(plan.next(), Some((dm, Trigger::Rising)));
        }
    }
    assert_eq!(plan.next(), Some((ss, Trigger::High)));
    assert_eq!(plan.next(), None);
}
