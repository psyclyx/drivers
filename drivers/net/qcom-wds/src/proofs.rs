//! Packet session invariants.
use crate::{
    Binding, Config, Data, Family, Flow, Map, Network, Quality, State, Timeouts,
    controller::private::{Operation, Service},
    network::prefix,
};
use hw::NopHal;
use qmi::{data::Endpoint, radio::Method, wds};

fn selected() -> Data {
    let config = Config {
        binding: Binding::Implicit,
        family: Family::V4,
        subscription: None,
    };
    let mut d = Data::new(config).unwrap();
    d.set(&NopHal, State::Ready);
    d
}

#[kani::proof]
fn contiguous_prefix() {
    let m: u32 = kani::any();
    let tail = !m;
    assert_eq!(prefix(m).is_some(), tail & tail.wrapping_add(1) == 0);
    if let Some(n) = prefix(m) {
        assert!(n <= 32);
        assert_eq!(m.count_ones(), u32::from(n));
    }
}
#[kani::proof]
fn mtu_range() {
    let n: u32 = kani::any();
    let family = if kani::any() { Family::V4 } else { Family::V6 };
    let lo = if family == Family::V4 { 68 } else { 1280 };
    let r = wds::runtime::Settings {
        mtu: Some(n),
        ..Default::default()
    };
    let net = Network::read(family, &r);
    assert_eq!(net.is_ok(), (lo..=65535).contains(&n));
    if let Ok(v) = net {
        assert_eq!(v.mtu(), Some(n as u16));
        assert_eq!(v.family(), family);
    }
}
#[kani::proof]
fn map_binding() {
    let map = Map {
        endpoint: Endpoint {
            kind: kani::any(),
            interface: kani::any(),
        },
        mux: kani::any(),
    };
    assert_eq!(
        map.validate().is_ok(),
        map.endpoint.kind != 0 && map.mux != 255
    );
}
#[kani::proof]
fn ownership() {
    let mut d = selected();
    let handle: u32 = kani::any();
    let candidate: u32 = kani::any();
    wds::Start::commit(&mut d, &NopHal, &wds::Started { handle }).unwrap();
    assert_eq!(d.handle(), Some(handle));
    assert!(!d.can_stop());
    assert!(d.network().is_none());
    assert_eq!(
        wds::Stop::check(
            &d,
            wds::StopSettings {
                handle: candidate,
                disable_autoconnect: None
            }
        )
        .is_ok(),
        handle == candidate
    );
    assert!(wds::Start::check(&d, wds::StartSettings::default()).is_err());
}
#[kani::proof]
fn selected_family() {
    let d = selected();
    let requested: u8 = kani::any();
    let auth: u8 = kani::any();
    let settings = wds::StartSettings {
        family: Some(requested),
        auth: Some(auth),
        ..Default::default()
    };
    assert_eq!(
        wds::Start::check(&d, settings).is_ok(),
        requested == wds::IPV4 && auth < 4
    );
}
#[kani::proof]
fn deadlines() {
    let id: u16 = kani::any();
    let t = Timeouts::LINUX;
    let b = Data::deadline(id, t);
    if id == wds::Start::ID {
        assert_eq!(b, t.activate);
    } else if id == wds::Stop::ID {
        assert_eq!(b, t.deactivate);
    } else {
        assert_eq!(b, t.control);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn unique_flows() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let mut flows = [Flow::new(a), Flow::new(b)];
    let mapping = Map {
        endpoint: Endpoint {
            kind: 4,
            interface: 1,
        },
        mux: 2,
    };
    assert_eq!(Quality::new(mapping, None, &mut flows).is_ok(), a != b);
}
