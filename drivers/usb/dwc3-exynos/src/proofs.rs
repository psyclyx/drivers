//! Role resolution, capability and lane ownership.
use crate::{Peripheral, Port, Role, Route, Signals, Topology, Version};
use dp::alt::Pin;
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;

#[kani::proof]
fn connector_roles() {
    let s = Signals {
        host_ready: kani::any(),
        host: kani::any(),
        device: kani::any(),
        data: kani::any(),
    };
    let role = s.role();
    assert_eq!(role == Some(Role::Host), s.host_ready && s.host && s.data);
    assert_eq!(
        role == Some(Role::Device),
        !(s.host_ready && s.host) && s.device && s.data
    );
    let mode = kani::any::<u32>() & 3;
    if let Some(r) = role {
        assert_eq!(
            r.supported(mode),
            mode == 2 || mode + 1 == 3 - r.capability()
        );
    }
}

#[kani::proof]
fn lanes_are_exclusive() {
    let pin = match kani::any::<u8>() {
        0 => Some(Pin::C),
        1 => Some(Pin::D),
        2 => Some(Pin::E),
        3 => Some(Pin::F),
        _ => None,
    };
    let s = Signals {
        host_ready: kani::any(),
        host: true,
        device: true,
        data: true,
    };
    let speed = if kani::any() {
        Speed::SuperPlus
    } else {
        Speed::High
    };
    let route = Route::resolve(Orientation::Cc2, s, speed, pin).unwrap();
    let usb = route.effective().unwrap();
    assert_eq!(Some(usb.role), s.role());
    assert!(usb.maximum <= speed);
    assert_eq!(
        usb.maximum.is_superspeed(),
        speed.is_superspeed() && !matches!(pin, Some(Pin::C | Pin::E))
    );
    assert!(!usb.maximum.is_superspeed() || route.pipe());
    let isolated = route.isolated().unwrap();
    assert!(!isolated.pipe() && isolated.display.is_none());
    assert_eq!(isolated.effective().unwrap().role, usb.role);
    assert_eq!(isolated.isolated(), Some(isolated));
}

#[kani::proof]
fn independent_revision_quirks() {
    let id = kani::any();
    let n = kani::any();
    let Some(v) = Version::parse(id, n) else {
        return;
    };
    assert!(!(v.v170() && v.v180_190()));
    assert!(!v.rx_threshold() || v.legacy());
    assert!(!v.v180_190() || (!v.disable_rx_detect() && !v.legacy()));
}

#[kani::proof]
fn shared_hub_prevents_pipe_shutdown() {
    let mut t = Topology::EMPTY;
    t.add(
        Peripheral {
            port: Port::Usb2,
            autosuspend: kani::any(),
            audio: kani::any(),
        },
        true,
    );
    let allow = t.autosuspend();
    let hub = Peripheral {
        port: Port::Hub,
        audio: false,
        autosuspend: kani::any(),
    };
    t.add(hub, true);
    assert!(!t.drop_pipe() && t.hs_wake());
    assert_eq!(t.autosuspend(), allow && hub.autosuspend);
    t.add(
        Peripheral {
            port: Port::Usb2,
            audio: true,
            autosuspend: true,
        },
        false,
    );
    assert_eq!(t.allows_offload(), allow && hub.autosuspend);
    assert!(!t.drop_pipe());
}
