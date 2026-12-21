//! Frequency map, rate requests, asynchronous completion and FVP.
use gs_dvfs::{
    Controller, Error, Fault, Invalid, Map, Margin, Member, Point, Rates, State, Unsupported, Wait,
    constraints::{self, Row},
    ctrl,
};
use gs_dvfs_model::{Plugin, VOLTAGES, domain};
use hw::{
    Bound, NopHal,
    hal::block_on,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
#[test]
fn packed_directory() {
    let d = domain(0);
    assert_eq!(
        d.initial(),
        Some(Point {
            khz: 1_000_000,
            uv: 800_000
        })
    );
    assert_eq!(d.member(0), Ok(Member::Pll(0x9024_0400, 0x00c0, 1)));
    assert_eq!(d.member(1), Ok(Member::Clock(0x9110_0200)));
    assert!(d.member(2).is_err());
    assert_eq!(d.layout().gear, 1);
    assert_eq!(d.select(500_001, 1_200_000), d.level(1));
    assert_eq!(
        d.select(1, 499_000),
        Err(Error::Invalid(Invalid::Frequency))
    );
    assert_eq!(
        domain(1).level(1),
        Ok(Point {
            khz: 750_000,
            uv: 750_000
        })
    );
    assert_eq!(domain(1).select(10, 1_000_000).unwrap().khz, 375_000);
    assert_eq!(ctrl::index(0x0b04_0012), Ok(18));
    assert!(ctrl::index(0x0b03_0001).is_err());
}
#[test]
fn invalid_offsets() {
    assert!(Map::new(&VOLTAGES[..11], 2).is_err());
    for (word, value) in [
        (5, 0xfffc),
        (5, 4),
        (5, 0x31),
        (4, 0xffff_9120),
        (0, 0x0802_0102),
        (12, 0),
    ] {
        let mut data = VOLTAGES;
        data[word] = value;
        assert!(matches!(
            Map::new(&data, 2).unwrap().domain(0),
            Err(Error::Device(Fault::Map))
        ));
    }
    let mut data = VOLTAGES;
    data[22] = 0x0103_ffff;
    let d = Map::new(&data, 2).unwrap().domain(0).unwrap();
    for i in [0, 1] {
        assert_eq!(d.member(i), Err(Error::Device(Fault::Map)));
    }
}
#[test]
fn queue() {
    let mut c = Controller::new(domain(0), false);
    let mut p = Plugin::default();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    s.advance(ms(567));
    s.run(async {
        assert_eq!(c.start(&mut p, &s).await, Ok(1_000_000));
        c.initial(&mut p, &s, 500_000).await.unwrap();
        c.margin(&mut p, &s, Margin::Percent(-2)).await.unwrap();
        c.policy(&mut p, &s, 0xaa).await.unwrap();
        assert_eq!(p.log[0], [0, 0, 1, 567]);
        assert_eq!(p.log[1], [0, 500_000, 5, 3]);
        assert_eq!(p.log[2], [0x0b00_0000, 0xffff_fffe, 2, 567]);
        assert_eq!(p.margin[0], -2);
        assert_eq!(p.initial[0], 500_000);
        assert_eq!(p.policy[0], 0xaa);
        let before = p.log.len();
        assert!(c.set_rate(&mut p, &s, 499_999).await.is_err());
        assert!(c.margin(&mut p, &s, Margin::Microvolts(99)).await.is_err());
        assert_eq!(p.log.len(), before);
        c.set_rate(&mut p, &s, 1_500_000).await.unwrap();
        assert_eq!(c.rate(&mut p, &s).await, Ok(1_500_000));
        p.reject = Some(0xfb);
        assert_eq!(
            c.set_rate(&mut p, &s, 500_000).await,
            Err(Error::Device(Fault::Status(0xfb)))
        );
        assert_eq!(p.running[0], 1_500_000);
        assert_eq!(
            c.request(&mut p, 500_000),
            Err(Error::Unsupported(Unsupported::Async))
        );
        c.stop(&s).unwrap();
        assert_eq!(c.state(), State::Stopped);
        p.gone = true;
        assert_eq!(c.start(&mut p, &s).await, Err(Error::Gone));
        assert_eq!(c.state(), State::Failed);
    });
}
#[test]
fn fast_vote_and_cap() {
    let mut c = Controller::new(domain(0), true);
    let mut p = Plugin::default();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    s.run(c.start(&mut p, &s)).unwrap();
    p.ceiling[0] = 1_000_000;
    c.request(&mut p, 1_500_000).unwrap();
    assert_eq!(
        c.rates(&p),
        Ok(Rates {
            requested: 1_500_000,
            running: 1_000_000
        })
    );
    let bound = Bound::new(us(30), us(2));
    let result = s
        .run_within(us(35), c.wait_running(&p, &s, 1_500_000, bound))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Rate,
            ..
        })
    ));
    assert!(c.stop(&s).is_err());
    assert!(s.run(c.set_rate(&mut p, &s, 500_000)).is_err());
    c.request(&mut p, 500_000).unwrap();
    s.run(c.wait_running(&p, &s, 500_000, bound)).unwrap();
    c.release(&mut p).unwrap();
    assert_eq!(p.requested, [0; 2]);
    c.stop(&s).unwrap();
}
#[test]
fn failed_doorbell_preserves_vote() {
    let mut c = Controller::new(domain(1), true);
    let mut p = Plugin::default();
    run(c.start(&mut p, &NopHal)).unwrap();
    p.fail_notify = true;
    assert!(c.request(&mut p, 750_000).is_err());
    assert_eq!(
        c.rates(&p),
        Ok(Rates {
            requested: 750_000,
            running: 375_000
        })
    );
    assert!(c.voted());
    assert!(c.release(&mut p).is_err());
    assert!(c.stop(&NopHal).is_err());
    p.fail_notify = false;
    c.release(&mut p).unwrap();
    c.stop(&NopHal).unwrap();
}
#[test]
fn constraints() {
    let mut p = Plugin {
        constraints: true,
        ..Plugin::default()
    };
    let rows = [
        Row {
            khz: 800_000,
            constraint_khz: 400_000,
        },
        Row {
            khz: 700_000,
            constraint_khz: 300_000,
        },
    ];
    run(constraints::upload(&mut p, &NopHal, &rows, 700_000)).unwrap();
    run(constraints::active(&mut p, &NopHal, 4, false)).unwrap();
    assert_eq!(
        p.log,
        [
            [0, 800_000, 5, 400_000],
            [1, 700_000, 5, 300_000],
            [2, 700_000, 5, 1],
            [4, 0, 5, 2]
        ]
    );
}
#[test]
fn firmware_map() {
    let mut fw = gs_acpm_model::Firmware::new(Plugin::default());
    fw.add(3, gs_acpm::Kind::Queue, 8, 4, true);
    fw.set(
        gs_acpm_model::CONFIG.init as usize,
        gs_acpm::regs::FVMAP,
        0x4000,
    );
    for (i, value) in VOLTAGES.into_iter().enumerate() {
        fw.set(0x4000, hw::Reg::new(i * 4), value);
    }
    let s = Sim::new(fw, DMA_BASE);
    let mut ipc = gs_acpm_model::bind(s.mmio(), gs_acpm_model::CONFIG).unwrap();
    ipc.start(&s).unwrap();
    let mut words = [0; 26];
    let region = ipc.fvmap(gs_dvfs::map::BYTES as u32).unwrap().unwrap();
    ipc.read(&s, region, 0, &mut words).unwrap();
    let d = Map::new(&words, 2).unwrap().domain(0).unwrap();
    assert_eq!(d.initial(), domain(0).initial());
    let mut c = Controller::new(d, false);
    let mut queue = ipc.channel::<4, _>(3, &s).unwrap();
    s.run(c.start(&mut queue, &s)).unwrap();
    s.run(c.margin(&mut queue, &s, Margin::Microvolts(-6250)))
        .unwrap();
    s.with_device(|fw, _| assert_eq!(fw.service.margin[0], -6250));
    c.stop(&s).unwrap();
    ipc.stop(&s).unwrap();
}
proptest! {
    #[test]
    fn checked_map(data in proptest::collection::vec(any::<u32>(),0..64),index:u8){
        if let Ok(map)=Map::new(&data,2)&&let Ok(d)=map.domain(index){
            for i in 0..d.layout().members{let _=d.member(i);}
            prop_assert_eq!(d.points().len(),usize::from(d.layout().levels));
        }
    }
    #[test]
    fn percentage(uv in 0u32..=2_000_000,margin in -100i8..=100){
        let expected=i64::from(uv)+i64::from(uv)*i64::from(margin)/100;
        prop_assert_eq!(Margin::Percent(margin).apply(uv),Ok(u32::try_from(expected).unwrap()));
    }
}
#[test]
fn futures() {
    use gs_acpm_model::{CONFIG, Firmware, bind};
    let mut driver = Controller::new(domain(0), true);
    let regs = Firmware::default().presets();
    let h = NopHal;
    let mut ipc = bind(hw::testing::PresetMmio(&regs), CONFIG).unwrap();
    ipc.start(&h).unwrap();
    {
        let mut b = ipc.channel::<4, _>(3, &h).unwrap();
        let f = driver.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let mut b = ipc.channel::<4, _>(3, &h).unwrap();
        let f = driver.set_rate(&mut b, &h, 500_000);
        hw::testing::assert_send(&f);
        println!("rate {}", size_of_val(&f));
    }
    let table = ipc.table(7, &h).unwrap();
    let f = driver.wait_running(&table, &h, 500_000, Bound::new(ms(1), us(5)));
    hw::testing::assert_send(&f);
    println!("wait {}", size_of_val(&f));
}
