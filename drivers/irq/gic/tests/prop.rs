//! Property tests of the driver against the model: any set of pending
//! SPIs with any priorities is delivered exactly once each, highest
//! priority first (lowest INTID among equals).

mod common;

use common::*;
use gic::Trigger;
use gic_model::ModelConfig;
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    #[test]
    fn delivery_is_ordered_and_exactly_once(
        irqs in prop::collection::btree_map(32u32..288, 0u8..15, 1..24),
        split: bool,
    ) {
        let mut w = world_with(ModelConfig::default(), gic::Config { split_eoi: split, ..config(ModelConfig::default()) });
        bring_up(&mut w);
        for (&i, &p) in &irqs {
            // Five priority bits (the low three are RAZ), all below PMR 0xf0.
            w.dist.set_priority(i, p << 4).unwrap();
            w.dist.set_trigger(i, Trigger::Edge).unwrap();
            w.dist.enable(i).unwrap();
            w.sim.with_device(|m, _| m.pulse(0, i));
        }
        let mut got = Vec::new();
        while let Some(i) = w.cpu.ack() {
            got.push(i);
            w.cpu.eoi(i);
            prop_assert!(got.len() <= irqs.len());
        }
        let mut want: Vec<(u8, u32)> = irqs.iter().map(|(&i, &p)| (p, i)).collect();
        want.sort_unstable();
        let want: Vec<u32> = want.into_iter().map(|(_, i)| i).collect();
        prop_assert_eq!(got, want);
        prop_assert_eq!(w.cpu.running_priority(), 0xff);
    }
}
