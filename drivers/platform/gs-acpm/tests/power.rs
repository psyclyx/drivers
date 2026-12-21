//! Firmware layout, coherent snapshots, time accounting and removal.
use cpuidle::exynos::{Counters, PowerStats};
use gs_acpm::{
    Error, Fault, Invalid,
    power::{Bin, Client, Domain, Mode, Range, Resource, Retries, Snapshot, Table, Transition},
};
use gs_acpm_model::{CONFIG, Firmware, Injection, bind};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
#[test]
fn firmware_lines() {
    let mut fw = Firmware::default();
    let mut data = [0u32; 172];
    data[43] = 0x1234_5678;
    data[90] = 0x8000_0000;
    data[91] = u32::MAX;
    data[95] = 5;
    data[99] = 7;
    data[103] = 12;
    data[171] = 44;
    fw.export(b"FLEXPMU_DBG", &data);
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    let flex = ctl.flexpmu().unwrap().unwrap();
    assert_eq!(
        flex.sample(&s).unwrap(),
        Counters {
            ap_down: u32::MAX,
            mif_down: 5,
            early: 1 << 31,
            mif_request: 0x34
        }
    );
    let idle = flex.sequence(&s, true).unwrap();
    assert_eq!(idle.ap, [0, 7]);
    assert_eq!(idle.mif, [0, 12]);
    assert_eq!(flex.record(&s, 42).unwrap(), [0, 44]);
    assert_eq!(flex.record(&s, 43), Err(Invalid::Size.into()));
    s.with_device(|d, _| d.vanish());
    assert_eq!(flex.sample(&s), Err(Error::Gone));
}
#[test]
fn changing() {
    let mut fw = Firmware::default();
    fw.export(b"PMU_STATS", &[u32::MAX, 2, 30, 0, 1, 0, 2, 0]);
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    let table = Table::Pmu;
    let mut storage = [0; 16];
    let offset = ctl.find(table.name()).unwrap().unwrap().start() as usize;
    for (changes, ok) in [(0, true), (4, true), (5, false), (6, false)] {
        s.with_device(|d, _| {
            d.set(offset, hw::Reg::new(0), u32::MAX);
            d.inject(Some(Injection::Mutate {
                offset,
                remaining: changes,
            }));
        });
        let r = ctl.snapshot(&s, table, &mut storage, Retries::LINUX);
        if ok {
            assert_eq!(
                r.unwrap(),
                Some(Snapshot::Pmu(Resource {
                    count: (2u64 << 32) | u64::from(u32::MAX.wrapping_add(u32::from(changes))),
                    total: 30,
                    begin: 1,
                    end: 2,
                }))
            );
        } else {
            assert_eq!(r, Err(Fault::Unstable.into()));
        }
    }
    assert_eq!(
        ctl.snapshot(&s, table, &mut storage[..15], Retries::LINUX),
        Err(Invalid::Size.into())
    );
    assert_eq!(
        ctl.snapshot(&s, table, &mut storage, Retries { comparisons: 0 }),
        Err(Invalid::Config.into())
    );
}
#[test]
fn independent() {
    let mut fw = Firmware::default();
    fw.export(b"SOC_STATS", &[0; 179]);
    fw.export(b"CORE_STATS", &[0; 96]);
    fw.export(b"FLEXPMU_DBG", &[0; 95]);
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    assert!(matches!(ctl.flexpmu(), Err(Error::Device(Fault::Region))));
    let mut storage = [0; 360];
    assert_eq!(
        ctl.snapshot(&s, Table::Soc, &mut storage, Retries::LINUX),
        Err(Invalid::Size.into())
    );
    assert_eq!(
        ctl.snapshot(&s, Table::Fvp, &mut storage, Retries::LINUX),
        Ok(None)
    );
    assert!(matches!(
        ctl.snapshot(&s, Table::Core, &mut storage, Retries::LINUX),
        Ok(Some(Snapshot::Core(_)))
    ));
}
#[test]
fn sizes() {
    // Compiled from acpm_power_stats.h for AArch64.
    for (table, bytes) in [
        (Table::Soc, 720),
        (Table::Core, 384),
        (Table::Fvp, 2496),
        (Table::Pmu, 32),
        (Table::Latency, 128),
    ] {
        assert_eq!(table.words() * 4, bytes);
        assert_eq!(table.scratch() * 2, bytes);
        let data = vec![0; bytes / 4 + 1];
        assert!(table.decode(&data).is_err());
        assert!(table.decode(&data[1..]).is_ok());
        assert!(table.decode(&data[2..]).is_err());
    }
}
#[test]
fn records() {
    let mut soc = [0; 180];
    for (i, w) in soc.iter_mut().step_by(2).enumerate() {
        *w = i as u32;
    }
    let Snapshot::Soc(view) = Table::Soc.decode(&soc).unwrap() else {
        panic!()
    };
    let last = view.low_power(Mode::Stop);
    assert_eq!(
        last.residency,
        Resource {
            count: 24,
            total: 27,
            begin: 28,
            end: 29
        }
    );
    assert_eq!(last.early, 25);
    assert_eq!(last.errors, 26);
    assert_eq!(view.mif(Mode::Sicd).count, 30);
    assert_eq!(view.mif_request(Client::Aur).count, 62);
    assert_eq!(view.slc(Mode::Sleep).count, 70);
    assert_eq!(view.slc_request().end, 89);
    let Snapshot::Core(cores) = Table::Core.decode(&soc[..96]).unwrap() else {
        panic!()
    };
    assert_eq!(cores.cluster(2).unwrap().count, 8);
    assert_eq!(cores.cpu(8).unwrap().end, 47);
    assert!(cores.cluster(3).is_none() && cores.cpu(usize::MAX).is_none());
    let Snapshot::Latency(lat) = Table::Latency.decode(&soc[..32]).unwrap() else {
        panic!()
    };
    let range = lat.get(Transition::SlcUp);
    assert_eq!(
        range,
        Range {
            total: 12,
            count: 13,
            minimum: 14,
            maximum: 15
        }
    );
    assert_eq!(range.average_ns(1000), Some(923_076));
    assert_eq!(Range { count: 0, ..range }.average_ns(1), None);
}
#[test]
fn histogram() {
    let mut data = [0; 624];
    let last = &mut data[520..];
    last[0] = 44;
    last[2] = 42;
    last[40] = 7;
    last[42] = 9;
    last[80] = 5;
    last[82] = 100;
    last[83] = 200;
    last[85] = 400;
    last[102] = 200;
    last[103] = u32::MAX;
    let Snapshot::Fvp(fvp) = Table::Fvp.decode(&data).unwrap() else {
        panic!()
    };
    let h = fvp.domain(Domain::Aur);
    assert_eq!(h.current(), 200);
    assert_eq!(h.changed(), 5);
    assert_eq!(
        h.bins(23).collect::<Vec<_>>(),
        [
            Bin {
                frequency: 100,
                count: 7,
                ticks: 44
            },
            Bin {
                frequency: 200,
                count: 9,
                ticks: 60
            }
        ]
    );
    assert_eq!(fvp.domain(Domain::Cluster2).bins(10).count(), 0);
    data.fill(1);
    let Snapshot::Fvp(fvp) = Table::Fvp.decode(&data).unwrap() else {
        panic!()
    };
    assert_eq!(fvp.domain(Domain::Mif).bins(23).count(), 20);
}
proptest! {
#[test]
fn residency(total:u64,begin:u64,end:u64,now:u64,hz in 1u32..=u32::MAX){
    let resource=Resource{total,begin,end,count:0};
    let inc=if now>=begin&&begin>end{u128::from(now-begin)}else{0};
    let ticks=(u128::from(total)+inc).min(u128::from(u64::MAX));
    prop_assert_eq!(u128::from(resource.ticks(now)),ticks);
    prop_assert_eq!(u128::from(resource.nanos(now,hz)),(ticks*1_000_000_000/u128::from(hz)).min(u128::from(u64::MAX)));
}
#[test]
fn pair(words in any::<[u32;8]>()){
    let Snapshot::Pmu(r)=Table::Pmu.decode(&words).unwrap() else{panic!()};
    for (i,v) in [r.count,r.total,r.begin,r.end].into_iter().enumerate(){
        prop_assert_eq!(v as u32,words[i*2]);
        prop_assert_eq!((v>>32) as u32,words[i*2+1]);
    }
}
}
