//! Arbiters with several buses: v8 as on canoe, and v7.
use gpio::Trigger;
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_spmi::{Config, Controller, Error, Invalid, Layout, Source, State, Unsupported, Version};
use qcom_spmi_model::{ArbModel, ModelConfig, Qpnp, bus_windows, map_v8, windows};
use sim::{DMA_BASE, Sim};
use spmi::Peripheral;
use spmi_model::Ram;

const RTC: Peripheral = Peripheral::new(0, 0x62).unwrap();
const HAPTICS: Peripheral = Peripheral::new(7, 0xf0).unwrap();
// The same page on both buses must reach different targets.
const SHARED: Peripheral = Peripheral::new(3, 0x88).unwrap();
/// The second bus starts inside a summary group.
const COUNTS: [u16; 4] = [40, 12, 0, 0];
const V8: u32 = 0x8000_0000;
const V7: u32 = 0x7000_0000;

fn world(version: u32) -> ArbModel {
    let mut d = ArbModel::new(ModelConfig { version, ee: 0 }).with_counts(COUNTS);
    d.assign(3, RTC, 2, false);
    d.assign(38, RTC, 0, true);
    d.assign(39, SHARED, 0, true);
    d.assign(40, SHARED, 0, true);
    d.assign(51, HAPTICS, 0, true);
    d.bus.attach(RTC, Qpnp::new(Ram::default()));
    d.bus.attach(SHARED, Qpnp::new(Ram([1; 256])));
    d.secondary.attach(SHARED, Qpnp::new(Ram([2; 256])));
    d.secondary.attach(HAPTICS, Qpnp::new(Ram::default()));
    d
}

#[test]
fn both_buses() {
    for version in [V7, V8] {
        let s = Sim::new(world(version), DMA_BASE);
        let m = s.mmio();
        let mut a = Controller::<_, 64>::with_capacity(bus_windows(&m, 0), Config::canoe(0));
        let mut b = Controller::<_, 64>::with_capacity(bus_windows(&m, 1), Config::canoe(1));
        a.start(&s).unwrap();
        b.start(&s).unwrap();
        // The local write channel wins and numbers are global.
        assert_eq!((a.writer(RTC), b.writer(HAPTICS)), (Ok(38), Ok(51)));
        assert_eq!(
            a.writer(HAPTICS),
            Err(Error::Unsupported(Unsupported::Peripheral(HAPTICS.id())))
        );
        let stride = if version == V8 { 0x200 } else { 0x1000 };
        assert_eq!(b.write_window(HAPTICS), Ok((51 * stride, stride)));
        s.run_within(ms(20), async {
            assert_eq!(SHARED.byte(&mut a, &s, 4).await, Ok(1));
            assert_eq!(SHARED.byte(&mut b, &s, 4).await, Ok(2));
            RTC.write(&mut a, &s, 0x40, &[1, 2, 3, 4, 5, 6, 7, 8])
                .await
                .unwrap();
            let mut out = [0; 8];
            RTC.read(&mut a, &s, 0x40, &mut out).await.unwrap();
            assert_eq!(out, [1, 2, 3, 4, 5, 6, 7, 8]);
        })
        .unwrap();
    }
}

#[test]
fn interrupts_stay_on_their_bus() {
    for (version, summary) in [(V7, true), (V8, true), (V8, false)] {
        let s = Sim::new(world(version), DMA_BASE);
        let m = s.mmio();
        let mut a = Controller::<_, 64>::with_capacity(bus_windows(&m, 0), Config::canoe(0));
        let mut b = Controller::<_, 64>::with_capacity(bus_windows(&m, 1), Config::canoe(1));
        a.start(&s).unwrap();
        b.start(&s).unwrap();
        s.with_device(|d, _| d.show_summary(summary));
        let line = |page, bit| Source { page, bit };
        s.run_within(ms(20), async {
            a.enable(&s, line(SHARED, 1), Trigger::Both).await.unwrap();
            b.enable(&s, line(SHARED, 2), Trigger::Both).await.unwrap();
            b.enable(&s, line(HAPTICS, 1), Trigger::Rising)
                .await
                .unwrap();
            let (pa, pb) = (a.pic::<1>().unwrap(), b.pic::<2>().unwrap());
            s.with_device(|d, _| {
                d.secondary
                    .target::<Qpnp<Ram>>(SHARED)
                    .unwrap()
                    .input(1 << 2);
                d.secondary
                    .target::<Qpnp<Ram>>(HAPTICS)
                    .unwrap()
                    .input(1 << 1);
                assert!(!d.bus_asserted(0) && d.bus_asserted(1));
            });
            assert_eq!(pa.take_irq().unwrap().count(), 0);
            let mut seen = Vec::new();
            for event in pb.take_irq().unwrap() {
                seen.push(event.source());
                b.on_irq(&s, event).await.unwrap();
            }
            assert_eq!(seen, [line(SHARED, 2), line(HAPTICS, 1)]);
            s.with_device(|d, _| assert!(!d.bus_asserted(1)));
            a.disable(&s, line(SHARED, 1)).await.unwrap();
            a.stop(&s).unwrap();
        })
        .unwrap();
    }
}

#[test]
fn topology_errors() {
    let run = |cfg: Config, counts, tables: bool| {
        let sim = Sim::new(world(V8).with_counts(counts), DMA_BASE);
        let regs = sim.mmio();
        let w = if tables {
            bus_windows(&regs, 1)
        } else {
            windows(&regs)
        };
        let mut c = Controller::<_, 16>::with_capacity(w, cfg);
        let result = c.start(&sim);
        assert_eq!(c.state() == State::Running, result.is_ok());
        result
    };
    let config = Err(Error::Invalid(Invalid::Config));
    assert_eq!(run(Config::canoe(1), COUNTS, true), Ok(()));
    // Not implemented, beyond the arbiter, without its table windows.
    assert_eq!(run(Config::canoe(2), COUNTS, true), config);
    assert_eq!(run(Config::canoe(4), COUNTS, true), config);
    assert_eq!(run(Config::canoe(1), COUNTS, false), config);
    // More channels than the numbering space, then than the caller's table.
    assert_eq!(run(Config::canoe(1), [8191, 2, 0, 0], true), config);
    assert_eq!(
        run(Config::canoe(1), [40, 17, 0, 0], true),
        Err(Error::Invalid(Invalid::Capacity))
    );
}

fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(world(V8), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut c = Controller::<_, 64>::with_capacity(bus_windows(&m, 1), Config::canoe(1));
            c.start(&s)?;
            let src = Source {
                page: HAPTICS,
                bit: 1,
            };
            c.enable(&s, src, Trigger::Rising).await?;
            let pic = c.pic::<1>()?;
            s.with_device(|d, _| {
                d.secondary
                    .target::<Qpnp<Ram>>(HAPTICS)
                    .unwrap()
                    .input(1 << 1);
            });
            for event in pic.take_irq()? {
                c.on_irq(&s, event).await?;
            }
            HAPTICS.write(&mut c, &s, 0x40, &[7; 8]).await?;
            HAPTICS.read(&mut c, &s, 0x40, &mut [0; 8]).await?;
            c.disable(&s, src).await?;
            c.stop(&s)
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = walk(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

proptest! {
    /// linux: pmic_arb_offset_v7, pmic_arb_offset_v8.
    #[test]
    fn offsets(apid in 0..8192u16, ee in 0..6u8, map in any::<u32>()) {
        let v8 = Layout::V8;
        prop_assert_eq!(v8.offset(apid, ee, false), 0x200 * usize::from(apid));
        prop_assert_eq!(
            v8.offset(apid, ee, true),
            0x40000 * usize::from(ee) + 0x20 * usize::from(apid)
        );
        let (v7, small) = (Layout::V7, apid % 1024);
        prop_assert_eq!(v7.version, Version::V7);
        prop_assert_eq!(v7.offset(small, ee, false), 0x1000 * usize::from(small));
        prop_assert_eq!(
            v7.offset(small, ee, true),
            0x8000 * usize::from(ee) + 0x20 * usize::from(small)
        );
        prop_assert_eq!(u32::from(v8.count(map)), map % 8192);
        prop_assert_eq!(u32::from(v7.count(map)), map % 2048);
    }
}
