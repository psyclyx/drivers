//! Real SMEM layouts, repeated scans and removal at every access.
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_sleep_stats::{Binding, Config, Controller, Error, Record, Slot, Source};
use qcom_sleep_stats_model::{Action, Model as Producer};
use qcom_smem::{Config as Params, Controller as Smem, Target, regs::TCSR};
use qcom_smem_model::{Model, firmware};
use rpmh_stats::item;
use sim::{DMA_BASE, FlatRegs, Sim};
const RECORD: Record = Record {
    version: 1,
    count: 8,
    last_entered: 80,
    last_exited: 50,
    accumulated: 24,
};
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn shared(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mmio = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(500), async {
            let mut smem = Smem::new(mmio, s.alloc(32768, 4096), Params::APPS).unwrap();
            s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2, 3], 650));
            smem.start(&s).await.map_err(kind)?;
            let mut producer = Producer::new(DMA_BASE, 120);
            let mut bindings = Vec::new();
            for host in [2, 3] {
                let source = Source {
                    partition: Some(host),
                    item: item::ISLAND,
                };
                let entry = smem
                    .ensure(&s, Target::Private(host), source.item, 32)
                    .await
                    .map_err(kind)?;
                bindings.push(Slot::new(Binding {
                    source,
                    offset: entry.offset(),
                    len: entry.len(),
                }));
                producer.write(
                    &s,
                    entry.offset(),
                    Record {
                        count: u32::from(host),
                        ..RECORD
                    },
                );
            }
            let mem = smem.memory().map_err(kind)?;
            let mut c = Controller::new(&mut bindings, Config::new(1000)).unwrap();
            c.start(&s, mem).unwrap();
            c.collect(&s, mem, || producer.read(&s))
                .await
                .map_err(kind)?;
            for (i, v) in c.slots().iter().enumerate() {
                let sample = v.sample().unwrap();
                assert_eq!(sample.record.count, 2 + i as u32);
                assert_eq!(sample.total, ms(64));
            }
            c.stop(&s);
            smem.stop(&s);
            Ok(())
        })
        .expect("SMEM hung");
    (s, result)
}
#[test]
fn private_partitions() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = shared(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::sync(&trace, TCSR).count(), 0);
    assert_eq!(audit::fences(&trace, TCSR).count(), 0);
    assert!(plan.accesses() > 8);
    println!("SMEM {}", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match shared(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
#[test]
fn counter_removal() {
    for lost in 1..=3 {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mem = s.alloc(64, 64);
        let mut producer = Producer::new(DMA_BASE, 120);
        producer.vanish_at(lost);
        producer.actions.extend([
            Action::Write(0, RECORD),
            Action::Write(
                0,
                Record {
                    count: 13,
                    ..RECORD
                },
            ),
        ]);
        let mut slots = [Slot::new(Binding {
            source: Source {
                partition: None,
                item: item::APPS,
            },
            offset: 0,
            len: 32,
        })];
        let mut c = Controller::new(&mut slots, Config::new(1000)).unwrap();
        c.start(&s, &mem).unwrap();
        let r = s
            .run_within(ms(10), c.collect(&s, &mem, || producer.read(&s)))
            .expect("hung");
        assert_eq!(r, Err(Error::Gone));
        assert_eq!(producer.reads, lost);
        assert!(c.slots()[0].sample().is_none());
    }
}
