//! Multi-channel freeze, payloads and power transitions.
use gs_ppc::{
    Config, Controller, Counts, Error, Fault, Invalid, State,
    regs::{BIT_REGVALUE, CCNT, PMNC},
};
use gs_ppc_model::{Injection, Model, ModelConfig, STRIDE};
use hw::{Mmio, time::us};
use sim::{DMA_BASE, Sim};
#[test]
fn grouped() {
    let s = Sim::new(
        Model::new(ModelConfig {
            hz: [1_000_000, 2_000_000, 3_000_000, 4_000_000, 5_000_000],
        }),
        DMA_BASE,
    );
    let mmio = s.mmio();
    let windows: [_; 5] = core::array::from_fn(|i| mmio.window(i * STRIDE));
    let mut c = Controller::new(
        windows,
        Config {
            groups: [2, 3],
            continuous: false,
        },
    );
    c.start(&s).unwrap();
    assert_eq!(c.sample(&s), Err(Invalid::Time.into()));
    s.with_device(|banks, cx| {
        for (i, n) in [8, 9, 10, 4, 10].into_iter().enumerate() {
            banks.traffic(cx, i, i as u32 * 11, n);
        }
    });
    s.advance(us(100));
    let a = c.sample(&s).unwrap();
    assert_eq!(a.groups[0].index, 1);
    assert_eq!(a.groups[1].index, 4);
    assert_eq!(
        a.groups[1].count,
        Counts {
            ccnt: 500,
            pmcnt0: 44,
            pmcnt1: 10
        }
    );
    assert_eq!(a.groups[0].count, a.raw[1]);
    assert_eq!(a.elapsed_ns, 100_000);
    s.advance(us(50));
    let b = c.sample(&s).unwrap();
    assert_eq!(
        b.groups[1].count,
        Counts {
            ccnt: 250,
            ..Counts::default()
        }
    );
    let records = s.records();
    let last_freeze = probe::query::writes(&records, 4 * STRIDE + PMNC.offset)
        .filter(|(_, v)| *v == u64::from(BIT_REGVALUE))
        .count();
    assert_eq!(last_freeze, 2);
    assert_eq!(probe::query::count_reads(&records, CCNT.offset), 2);
    c.stop(&s).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.unfrozen, 0);
        assert_eq!(d.invalid, 0);
        for i in 0..5 {
            assert!(!d.running(i));
        }
    });
}
#[test]
fn rollover() {
    let s = Sim::new(Model::<1>::default(), DMA_BASE);
    let mut c = Controller::new(
        [s.mmio()],
        Config {
            groups: [1],
            continuous: true,
        },
    );
    c.start(&s).unwrap();
    s.advance(us(50));
    let max = Counts {
        ccnt: u32::MAX,
        pmcnt0: u32::MAX,
        pmcnt1: u32::MAX,
    };
    s.with_device(|d, cx| d.inject(cx, 0, Injection::Load(max)));
    let a = c.sample(&s).unwrap();
    assert_eq!(a.raw, [max]);
    s.with_device(|d, cx| d.traffic(cx, 0, 5, 3));
    s.advance(us(10));
    let b = c.sample(&s).unwrap();
    assert_eq!(b.raw[0].ccnt, 9);
    assert_eq!(
        b.groups[0].count,
        Counts {
            ccnt: 10,
            pmcnt0: 5,
            pmcnt1: 3
        }
    );
    c.suspend(&s).unwrap();
    s.with_device(|d, cx| d.inject(cx, 0, Injection::Reset));
    s.advance(us(500));
    c.resume(&s).unwrap();
    s.advance(us(10));
    let resumed = c.sample(&s).unwrap();
    assert_eq!(resumed.elapsed_ns, 10_000);
    assert_eq!(
        resumed.groups[0].count,
        Counts {
            ccnt: 10,
            ..Counts::default()
        }
    );
}
#[test]
fn interrupted() {
    let s = Sim::new(Model::<2>::default(), DMA_BASE);
    let mmio = s.mmio();
    let mut c = Controller::new(
        [mmio.window(0), mmio.window(STRIDE)],
        Config {
            groups: [2],
            continuous: false,
        },
    );
    s.with_device(|d, cx| d.inject(cx, 1, Injection::Lock(true)));
    assert_eq!(c.start(&s), Err(Fault::Enable(1).into()));
    assert_eq!(c.state(), State::Failed);
    assert!(!s.with_device(|d, _| d.running(0)));
    c.stop(&s).unwrap();
    s.with_device(|d, cx| d.inject(cx, 1, Injection::Lock(false)));
    c.start(&s).unwrap();
    s.advance(us(1));
    s.with_device(|d, cx| d.inject(cx, 0, Injection::Lock(true)));
    assert_eq!(c.sample(&s), Err(Fault::Enable(0).into()));
    assert_eq!(c.stop(&s), Err(Fault::Enable(0).into()));
    s.with_device(|d, cx| d.inject(cx, 0, Injection::Lock(false)));
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    s.advance(us(2));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.sample(&s), Err(Error::Gone));
}
#[test]
fn validation() {
    let s = Sim::new(Model::<1>::default(), DMA_BASE);
    for groups in [[0, 1], [1, 1], [1, usize::MAX]] {
        let mut c = Controller::new(
            [s.mmio()],
            Config {
                groups,
                continuous: false,
            },
        );
        assert_eq!(c.start(&s), Err(Invalid::Layout.into()));
    }
    assert_eq!(s.records().len(), 0);
}
