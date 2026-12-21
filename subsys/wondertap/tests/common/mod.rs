//! Synthetic IBSS profiles used independently of the physical provider.
use eth::MacAddr;
use wlan::{Channel, Definition, Width};
use wondertap::{Features, Fixed, Guard, Preamble, Profile};

pub(crate) const fn mac(id: u8) -> MacAddr {
    MacAddr([2, 0, 0, 0, 0, id])
}
pub(crate) fn profile(id: u8) -> Profile {
    Profile {
        mac: mac(id),
        bssid: MacAddr([2, 10, 2, 3, 4, 5]),
        country: *b"ZZ",
        channel: Definition::single(Channel::from_mhz(5180).unwrap()).unwrap(),
        rate: Fixed {
            preamble: Preamble::He,
            width: Width::Mhz20,
            guard: Guard::Auto,
            streams: 2,
            mcs: 11,
        },
        features: Features::AMSDU | Features::RATE_ADAPTATION | Features::AMPDU,
    }
}
