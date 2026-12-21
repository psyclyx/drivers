//! Sleep mode, message RAM and asynchronous clock tests.
use hw::{BusAddr, Mmio, time::us};
use proptest::prelude::*;
use qcom_rpm_stats::{
    Boot, Config, Controller, Error, Fault, Invalid, Layout, MasterConfig, Masters, Timeouts,
    Version, Wait, locate,
};
use qcom_rpm_stats_model::{
    BOOT_BASE, CLOCK_BASE, Injection, MASTER_BASE, Model, ModelConfig, SLEEP_BASE,
};
use sim::{DMA_BASE, Sim};
#[test]
fn directory_and_modes() {
    let mut d = Model::new(ModelConfig {
        offset: 0x120,
        ..ModelConfig::default()
    });
    assert!(d.load(
        SLEEP_BASE + 48,
        &[
            u32::from_le_bytes(*b"CXSD"),
            2,
            100,
            0,
            200,
            0,
            123,
            0,
            u32::MAX
        ]
    ));
    let s = Sim::new(d, DMA_BASE);
    let m = s.mmio();
    assert_eq!(
        locate(&m, Layout::Rpm, BusAddr(0x1100)),
        Ok(BusAddr(0x1120))
    );
    assert_eq!(locate(&m, Layout::Rpmh, BusAddr(0)), Ok(BusAddr(0x120)));
    assert_eq!(
        locate(&m, Layout::Legacy, BusAddr(0x500)),
        Ok(BusAddr(0x500))
    );
    let c = Controller::new(
        m.window(SLEEP_BASE),
        Config {
            layout: Layout::Rpm,
            span: 96,
        },
    )
    .unwrap();
    let record = c.read(1).unwrap();
    assert_eq!(record.kind(), *b"CXSD");
    assert_eq!(record.counters.observe(255).unwrap().asleep, 123);
    assert_eq!(record.votes, Some(u32::MAX));
    assert_eq!(c.read(2), Err(Error::Invalid(Invalid::Index(2))));
    let newer = Controller::new(
        m.window(SLEEP_BASE),
        Config {
            layout: Layout::Rpmh,
            span: 96,
        },
    )
    .unwrap();
    assert_eq!(newer.count(), 3);
    assert_eq!(newer.read(2).unwrap().votes, None);
}
#[test]
fn master_layouts() {
    let mut d = Model::default();
    let record = [
        7, 19, 0x44, 1, 90, 2, 110, 3, 130, 4, 1, 11, 9, 15, 900, 0, 830, 0, 199, 0,
    ];
    assert!(d.load(MASTER_BASE + 4096, &record));
    let s = Sim::new(d, DMA_BASE);
    let m = s.mmio();
    let cfg = MasterConfig {
        version: Version::V2,
        count: 2,
        stride: 4096,
        span: 8192,
    };
    let v2 = Masters::new(m.window(MASTER_BASE), cfg).unwrap();
    let status = v2.read(1).unwrap();
    assert_eq!((status.active, status.shutdowns), (7, 19));
    let more = status.detail.unwrap();
    assert_eq!(more.shutdown_request, 0x0001_0000_0044);
    assert_eq!(more.bringup_ack, 0x0004_0000_0082);
    assert_eq!((more.reason, more.sleep_ticks, more.wake_ticks), (1, 11, 9));
    assert_eq!(more.xo.count, 15);
    assert_eq!(more.xo.observe(1000).unwrap().asleep, 299);
    let v1 = Masters::new(
        m.window(MASTER_BASE),
        MasterConfig {
            version: Version::V1,
            ..cfg
        },
    )
    .unwrap();
    let legacy = v1.read(1).unwrap();
    assert_eq!((legacy.active, legacy.shutdowns), (19, 7));
    assert_eq!(legacy.detail, None);
}
#[test]
fn reject_torn_record() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let c = Controller::new(
        m.window(SLEEP_BASE),
        Config {
            layout: Layout::Legacy,
            span: 96,
        },
    )
    .unwrap();
    s.with_device(|d, _| d.inject(Some(Injection::Change(SLEEP_BASE + 12))));
    assert_eq!(c.read(0), Err(Error::Device(Fault::Changed)));
    assert_eq!(c.read(0).unwrap().counters.last_entered, 1 << 32);
    let cfg = MasterConfig {
        version: Version::V2,
        count: 1,
        stride: 80,
        span: 80,
    };
    let masters = Masters::new(m.window(MASTER_BASE), cfg).unwrap();
    s.with_device(|d, _| d.inject(Some(Injection::Change(MASTER_BASE + 72))));
    assert_eq!(masters.read(0), Err(Error::Device(Fault::Changed)));
    assert_eq!(masters.read(0).unwrap().detail.unwrap().xo.accumulated, 1);
}
#[test]
fn boot_and_wrap() {
    let mut device = Model::new(ModelConfig {
        start: u32::MAX,
        ..ModelConfig::default()
    });
    assert!(device.load(BOOT_BASE, &[1, 50, 3, 12, 8, 20]));
    let s = Sim::new(device, DMA_BASE);
    let m = s.mmio();
    let boot = Boot::new(
        m.window(BOOT_BASE),
        m.window(CLOCK_BASE),
        32768,
        Timeouts::LINUX,
    )
    .unwrap();
    assert_eq!(boot.markers(false).unwrap().loading, None);
    let markers = boot.markers(true).unwrap();
    assert_eq!(markers.loading, Some((8, 20)));
    assert_eq!(markers.kernel, 12);
    assert_eq!(s.run_within(us(75), boot.ticks(&s)), Some(Ok(1)));
    assert_eq!(boot.elapsed_ns(u32::MAX - 32760, 7), 1_000_000_000);
}
#[test]
fn zero_and_changing_clock() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let boot = Boot::new(
        m.window(BOOT_BASE),
        m.window(CLOCK_BASE),
        32768,
        Timeouts::LINUX,
    )
    .unwrap();
    for fault in [Injection::Zero, Injection::Unstable] {
        s.with_device(|d, _| d.inject(Some(fault)));
        assert!(matches!(
            s.run_within(us(80), boot.ticks(&s)),
            Some(Err(Error::Timeout {
                waiting_for: Wait::Counter,
                ..
            }))
        ));
    }
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(boot.ticks(&s)), Err(Error::Gone));
}
#[test]
fn reject_bad_mapping() {
    let m = hw::testing::ZeroMmio;
    assert!(
        Controller::new(
            m,
            Config {
                layout: Layout::Rpmh,
                span: 95
            }
        )
        .is_err()
    );
    for (count, stride, span) in [
        (0, 80, 80),
        (2, 80, 159),
        (1, 79, 4096),
        (2, 81, 900),
        (usize::MAX, 80, usize::MAX),
    ] {
        assert!(
            Masters::new(
                m,
                MasterConfig {
                    version: Version::V2,
                    count,
                    stride,
                    span
                }
            )
            .is_err()
        );
    }
    assert!(Boot::new(m, m, 0, Timeouts::LINUX).is_err());
    assert_eq!(Layout::Rpm.address(BusAddr(u64::MAX - 3), 0), None);
    assert_eq!(Layout::Rpm.address(BusAddr(0), 3), None);
    assert_eq!(Version::V2.decode(&[0; 79]), None);
    assert_eq!(Layout::Legacy.decode(&[0; 47]), None);
}
proptest! {
#[test]
fn arbitrary_records(data in any::<[u8;80]>()){
let m=Version::V2.decode(&data).unwrap();
prop_assert_eq!(m.active,u32::from_le_bytes(data[..4].try_into().unwrap()));
let d=m.detail.unwrap();
prop_assert_eq!(d.xo.accumulated,u64::from_le_bytes(data[72..].try_into().unwrap()));
let s=Layout::Rpm.decode(&data).unwrap();
prop_assert_eq!(s.votes,Some(u32::from_le_bytes(data[32..36].try_into().unwrap())));
prop_assert_eq!(s.kind(),<[u8;4]>::try_from(&data[..4]).unwrap());
}
#[test]
fn offsets(count in 1..=16usize,index in 0..=20usize,stride in any::<usize>(),span in any::<usize>()){
let cfg=MasterConfig{version:Version::V2,count,stride,span};
let end=(index as u128)*(stride as u128)+80;
prop_assert_eq!(cfg.offset(index).is_ok(),index<count&&stride>=80&&stride%4==0&&end<=span as u128);
}
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let boot = Boot::new(
        hw::testing::ZeroMmio,
        hw::testing::ZeroMmio,
        32768,
        Timeouts::LINUX,
    )
    .unwrap();
    {
        let f = boot.ticks(&h);
        hw::testing::assert_send(&f);
        println!("ticks {}", size_of_val(&f));
    }
}
