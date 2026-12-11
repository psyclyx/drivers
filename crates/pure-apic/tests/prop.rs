//! Property tests through the driver and the model.

mod common;

use common::*;
use proptest::prelude::*;
use pure_apic::wire::vector::processor_priority;
use pure_apic::{DeliveryMode, Dest, Ipi, Polarity, Route, Trigger};
use pure_apic_model::ModelConfig;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// Any set of self-IPIs under any task priority: every vector whose
    /// class is above the task priority's is taken exactly once, in an
    /// order where each one beats the priority it was taken at; the rest
    /// stay requested. EOI always ends the most recent (highest) one.
    #[test]
    fn delivery_is_ordered_and_exactly_once(
        vectors in prop::collection::btree_set(0x20u8..=0xfd, 1..24),
        tpr in 0u8..0xf0,
    ) {
        let mut w = world(ModelConfig::default());
        bring_up(&mut w);
        w.apic.set_task_priority(tpr);
        for &v in &vectors {
            w.apic.try_send(&w.sim, Ipi::to(Dest::SelfOnly, v)).unwrap();
        }
        let mut taken = Vec::new();
        let mut stack: Vec<u8> = Vec::new();
        loop {
            while let Some(v) = accept(&w.sim, 0) {
                let ppr = processor_priority(tpr, stack.last().copied());
                prop_assert!(v >> 4 > ppr >> 4, "{v:#x} taken at PPR {ppr:#x}");
                prop_assert_eq!(w.apic.processor_priority(), processor_priority(tpr, Some(v)));
                stack.push(v);
                taken.push(v);
            }
            let Some(top) = stack.pop() else { break };
            prop_assert!(w.apic.isr(top));
            w.apic.eoi();
            prop_assert!(!w.apic.isr(top));
        }
        let mut want: Vec<u8> = vectors.iter().copied().filter(|v| v >> 4 > tpr >> 4).collect();
        let mut got = taken.clone();
        got.sort_unstable();
        want.sort_unstable();
        prop_assert_eq!(got, want);
        for &v in &vectors {
            prop_assert_eq!(w.apic.irr(v), v >> 4 <= tpr >> 4);
        }
    }

    /// Whatever the driver writes into the redirection table reads back as
    /// the same route, and only the pin written changes.
    #[test]
    fn redirection_entries_roundtrip(
        pin in 0u8..24,
        vector in 0x20u8..=0xfe,
        mode in prop::sample::select(&[0u32, 1, 2, 4, 5, 7][..]),
        logical: bool,
        dest in 0u32..=0xff,
        level: bool,
        low: bool,
    ) {
        let mut w = world(ModelConfig::default());
        bring_up(&mut w);
        let route = Route {
            vector,
            mode: DeliveryMode::from_bits(mode),
            logical,
            dest,
            trigger: if level { Trigger::Level } else { Trigger::Edge },
            polarity: if low { Polarity::Low } else { Polarity::High },
            // Keep it masked so nothing is delivered from a floating line.
            masked: true,
        };
        w.io.set_route(pin, route).unwrap();
        prop_assert_eq!(w.io.route(pin).unwrap(), route);
        for other in (0..24).filter(|&p| p != pin) {
            prop_assert!(w.io.route(other).unwrap().masked);
            prop_assert_eq!(w.io.route(other).unwrap().vector, 0);
        }
    }
}
