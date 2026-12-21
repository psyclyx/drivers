//! Change thresholds without losing a pending interrupt or resetting policy.
use core::pin::pin;
use gs_tmu::{Controller, Error, Fault, Invalid, Trip, Trips, calibration::Calibration};
use gs_tmu_model::{Interrupted, Plugin};
use hw::exec::step;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Interruption, Sim};

const TEMPLATE: Trips = [
    Some(Trip {
        threshold: 40,
        hysteresis: 1,
        interrupt: false,
    }),
    None,
    None,
    None,
    Some(Trip {
        threshold: 70,
        hysteresis: 4,
        interrupt: true,
    }),
    None,
    None,
    Some(Trip {
        threshold: 90,
        hysteresis: 90,
        interrupt: true,
    }),
];
const HOT: [u8; 8] = [40, 0, 0, 0, 70, 0, 0, 90];
const COLD: [u8; 8] = [41, 0, 0, 0, 58, 0, 0, 82];

fn setup(trip_control: bool) -> (Controller, Plugin) {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Controller::new(2).unwrap();
    let mut fw = Plugin::new(2);
    fw.trip_control = trip_control;
    sim.run(p.start(&mut fw, &sim)).unwrap();
    let mut zone = p.zone(&mut fw, &sim, 1).unwrap();
    sim.run(zone.configure(&TEMPLATE)).unwrap();
    sim.run(zone.enable(true)).unwrap();
    fw.sensors[1].sample(72);
    fw.sensors[1].sample(50);
    (p, fw)
}
fn check(fw: &Plugin, thresholds: [u8; 8]) {
    let z = &fw.sensors[1];
    assert!(z.enabled && !z.trips_paused);
    assert_eq!(z.thresholds, thresholds);
    assert_eq!(z.mask, 0x90);
    assert_eq!(z.hysteresis, [0, 0, 0, 0, 4, 0, 0, 90]);
    assert_eq!(z.pending, 0x10);
    assert_eq!(z.counts, [0, 0, 0, 0, 1, 0, 0, 0]);
    assert!(!fw.sensors[0].enabled);
}

#[test]
fn absolute() {
    let cal = Calibration::EMPTY;
    let offsets = [1999, i32::MIN, 0, 0, -11001, 0, 0, -8000];
    let thresholds = cal.thresholds(&TEMPLATE, offsets).unwrap();
    assert_eq!(thresholds, COLD);
    assert_eq!(
        cal.trips(&TEMPLATE, offsets),
        Err(Error::Invalid(Invalid::Trip))
    );
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for modern in [true, false] {
        let (mut p, mut fw) = setup(modern);
        check(&fw, HOT);
        for set in [true, true, false, false] {
            let table = cal
                .thresholds(&TEMPLATE, if set { offsets } else { [0; 8] })
                .unwrap();
            let start = fw.log.len();
            sim.run(p.zone(&mut fw, &sim, 1).unwrap().retune(table))
                .unwrap();
            let ops = &fw.log[start..];
            let gate = if modern { 0x1a } else { 0x13 };
            assert_eq!(ops.len(), if modern { 3 } else { 4 });
            assert_eq!(ops[0], [0, 0x1001a, 0, 0]);
            assert_eq!(ops[ops.len() - 3], [0, 0x10000 | gate, 0, 0]);
            assert_eq!(ops.last(), Some(&[0, 0x10000 | gate, 1, 0]));
            check(&fw, if set { COLD } else { HOT });
        }
        fw.sensors[1].sample(94);
        assert_eq!(fw.sensors[1].counts, [0, 0, 0, 0, 2, 0, 0, 1]);
    }
}

#[test]
fn cancel() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for modern in [true, false] {
        let last = if modern { 6 } else { 8 };
        for cut in 1..=last {
            let (mut p, mut fw) = setup(modern);
            let mut interruption = Interruption::new(cut);
            {
                let mut port = Interrupted {
                    plugin: &mut fw,
                    interruption: &mut interruption,
                };
                let mut zone = p.zone(&mut port, &sim, 1).unwrap();
                assert!(step(pin!(zone.retune(COLD))).is_pending());
            }
            assert!(interruption.hit());
            assert_eq!(p.paused(), Some(1));
            assert!(matches!(
                p.zone(&mut fw, &sim, 0),
                Err(Error::Invalid(Invalid::State))
            ));
            if (last - 4..last).contains(&cut) {
                assert_eq!(fw.sensors[1].trips_paused, modern);
                assert_eq!(fw.sensors[1].enabled, modern);
                fw.sensors[1].sample(100);
            }
            sim.run(p.thaw(&mut fw, &sim)).unwrap();
            assert_eq!(p.paused(), None);
            check(&fw, if cut >= last - 2 { COLD } else { HOT });
            sim.run(p.zone(&mut fw, &sim, 1).unwrap().retune(COLD))
                .unwrap();
            check(&fw, COLD);
        }
    }
}
#[test]
fn rejection() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for modern in [true, false] {
        let last = if modern { 2 } else { 3 };
        for index in 0..=last {
            let (mut p, mut fw) = setup(modern);
            fw.fail = Some((fw.log.len() + index, 4));
            let result = sim.run(p.zone(&mut fw, &sim, 1).unwrap().retune(COLD));
            assert_eq!(result, Err(Error::Device(Fault::Status(4))));
            if index == last {
                // Confirmed pauses must be recovered, even on ERR_REQ_TYPE.
                assert_eq!(p.paused(), Some(1));
                fw.fail = Some((fw.log.len(), 0xfe));
                assert_eq!(
                    sim.run(p.thaw(&mut fw, &sim)),
                    Err(Error::Device(Fault::Status(-2)))
                );
                assert_eq!(p.paused(), Some(1));
                sim.run(p.start(&mut fw, &sim)).unwrap();
                check(&fw, COLD);
            } else {
                check(&fw, HOT);
            }
            assert_eq!(p.paused(), None);
        }
    }
    let (mut p, mut fw) = setup(true);
    fw.fail = Some((fw.log.len(), 0xfe));
    sim.run(p.zone(&mut fw, &sim, 1).unwrap().retune(COLD))
        .unwrap();
    check(&fw, COLD);
}
proptest! {
    #[test]
    fn millicelsius(offset in prop_oneof![any::<i32>(),-100_000..300_000i32]){
        let mut offsets=[0;8];
        offsets[4]=offset;
        let result=Calibration::EMPTY.thresholds(&TEMPLATE,offsets);
        let mc=70_000+i64::from(offset);
        if (0..256_000).contains(&mc) {
            let mut expected=HOT;
            expected[4]=u8::try_from(mc/1000).unwrap();
            prop_assert_eq!(result, Ok(expected));
        } else {
            prop_assert_eq!(result,Err(Error::Invalid(Invalid::Trip)));
        }
    }
}
