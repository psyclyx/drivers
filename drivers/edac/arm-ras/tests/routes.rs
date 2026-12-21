//! Feed hotplug transitions to a GICv3 distributor.
use arm_ras::routes::{Line, Route, Routes};
use gic::{Config, Distributor, Firmware, Priorities};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

#[test]
fn hotplug() {
    let model = gic_model::ModelConfig {
        cpus: 4,
        ..gic_model::ModelConfig::default()
    };
    let s = Sim::new(gic_model::GicModel::new(model), DMA_BASE);
    let cfg = Config::for_iidr(model.iidr, &Firmware::default(), false);
    let d = Distributor::new(s.mmio(), cfg).unwrap();
    s.run(d.init(&s, &Priorities::new(false, d.security_disabled()), 0))
        .unwrap();
    let lines = [
        Line {
            irq: 57,
            affinity: 0b1010,
        },
        Line {
            irq: 62,
            affinity: 0b0100,
        },
    ];
    let routes = Routes::new(&lines).unwrap();
    let mut previous = 0;
    for (next, targets) in [
        (1, [None, None]),
        (9, [Some(3), None]),
        (15, [Some(3), Some(2)]),
        (7, [Some(1), Some(2)]),
        (5, [None, Some(2)]),
        (0, [None, None]),
    ] {
        for r in routes.changes(previous, next) {
            let enabled = d.is_enabled(r.irq).unwrap();
            let current = enabled.then(|| d.routing(r.irq).unwrap() as u8);
            if let Some(cpu) = r.target(current) {
                assert_eq!(r.enable, !enabled);
                s.run(d.route(&s, r.irq, u64::from(cpu))).unwrap();
                if r.enable {
                    d.enable(r.irq).unwrap();
                }
            } else {
                assert!(enabled);
                s.run(d.mask(&s, r.irq)).unwrap();
            }
        }
        for (l, t) in lines.iter().zip(targets) {
            assert_eq!(d.is_enabled(l.irq).unwrap(), t.is_some());
            if let Some(cpu) = t {
                assert_eq!(d.routing(l.irq).unwrap(), u64::from(cpu));
                routes.check(l.irq, cpu, next).unwrap();
            }
            for cpu in [0, 1, 2, 3, 64, 255] {
                assert_eq!(
                    routes.check(l.irq, cpu, next).is_ok(),
                    cpu < 64 && l.affinity & next & (1 << cpu) != 0
                );
            }
        }
        previous = next;
    }
}
#[test]
fn invalid_lines() {
    let l = Line {
        irq: 77,
        affinity: 1,
    };
    assert!(Routes::new(&[]).is_err());
    assert!(Routes::new(&[l, l]).is_err());
    assert!(Routes::new(&[Line { affinity: 0, ..l }]).is_err());
    assert!(Routes::new(&[l]).unwrap().check(78, 0, 1).is_err());
}
proptest! {
    #[test]
    fn eligible(allowed in 1..=u64::MAX, old: u64, new: u64, current: Option<u8>) {
        let l = [Line { irq: 33, affinity: allowed }];
        let r = Routes::new(&l).unwrap().changes(old, new).next();
        let eligible = allowed & new;
        let expected = Route { irq: 33, enable: allowed & old == 0, eligible };
        prop_assert_eq!(r, (((old ^ new) & allowed) != 0).then_some(expected));
        let mut choices = (0..64).filter(|cpu| eligible & (1u64 << cpu) != 0);
        let keep = current.filter(|&c| choices.clone().any(|cpu| cpu == c));
        prop_assert_eq!(expected.target(current), keep.or_else(|| choices.next()));
    }
}
