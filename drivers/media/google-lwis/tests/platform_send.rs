//! Bound platform futures on concrete Send service adapters.
use google_lwis::platform::power::{Power, Resource, Sequence, Step};
use google_lwis_model::platform::Services;
const R: [Resource; 8] = [
    Resource::Runtime(1),
    Resource::Clock(2),
    Resource::Regulator {
        id: 9,
        uv: Some(1_200_000),
    },
    Resource::Gpio(7),
    Resource::Pins(4),
    Resource::Gpio(5),
    Resource::Phy(2),
    Resource::Clock(3),
];
const PROGRAMS: [Sequence<'static>; 2] = [
    Sequence {
        up: &[
            Step::new(0),
            Step::new(1),
            Step::new(2).settle(5),
            Step::new(3).settle(2),
            Step::new(4),
            Step::new(5).pulse().settle(3),
            Step::new(6),
        ],
        down: &[
            Step::new(6),
            Step::new(4),
            Step::new(5),
            Step::new(3),
            Step::new(2),
            Step::new(1),
            Step::new(0),
        ],
    },
    Sequence {
        up: &[
            Step::new(0),
            Step::new(7),
            Step::new(2).settle(5),
            Step::new(3).settle(2),
            Step::new(4),
        ],
        down: &[
            Step::new(4),
            Step::new(3),
            Step::new(2),
            Step::new(7),
            Step::new(0),
        ],
    },
];
use google_lwis::platform::{
    clocks::{Clocks, Rate},
    dpm::{Bandwidth, Dpm, Family, Profile, Setting, Startup},
};
const PROFILE: Profile<'static> = Profile {
    owner: 5,
    manager: false,
    startup: Startup::Legacy(Family::Cam),
    blocks: &[2, 3],
};
const HZ: Setting = Setting::Frequency {
    family: Family::Cam,
    hz: 123_456_789,
};
const BW: Bandwidth = Bandwidth {
    read: 390,
    write: 309,
    peak: 0,
    realtime: 35,
};
use google_lwis::platform::slc::{Cache, Partition};
const TABLE: [Partition<u16>; 3] = [
    Partition {
        key: 9,
        id: 5,
        kib: 2,
    },
    Partition {
        key: 10,
        id: 6,
        kib: 2,
    },
    Partition {
        key: 11,
        id: 7,
        kib: 4,
    },
];

use hw::{NopHal, testing::assert_send};
fn measure(f: impl core::future::Future + Send) -> usize {
    assert_send(&f);
    let bytes = core::mem::size_of_val(&f);
    drop(f);
    bytes
}

#[test]
fn platform_futures_are_send_and_bounded() {
    let h = NopHal::new();
    let mut service = Services::default();
    let mut storage = [0; 10];
    let mut power = Power::new(&R, &PROGRAMS, &mut storage).unwrap();
    let mut rates = [BW; 2];
    let mut dpm = Dpm::new(&mut rates, PROFILE).unwrap();
    let mut clocks = Clocks::new(&[8u16, 1]).unwrap();
    let mut provider = clock_model::Model::default();
    let mut cache = Cache::new(1, &TABLE).unwrap();
    let sizes = [
        measure(power.acquire(&mut service, &h, 0, 1)),
        measure(power.release(&mut service, &h, 0, 1)),
        measure(power.resume(&mut service, &h)),
        measure(power.abort(&mut service, &h)),
        measure(dpm.start(&mut service, &h)),
        measure(dpm.update(&mut service, &h, &[HZ])),
        measure(dpm.stop(&mut service, &h)),
        measure(clocks.update(&mut provider, &mut (), &h, &[Rate { index: 1, hz: 1 }])),
        measure(clocks.stop(&mut provider, &mut (), &h)),
        measure(cache.acquire(&mut service, &h, 1)),
        measure(cache.stop(&mut service, &h)),
    ];
    eprintln!("google-lwis platform future sizes {sizes:?}");
    assert!(sizes.iter().all(|x| *x < 4096));
}
