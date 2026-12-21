//! Timing around level-triggered GPIO acknowledgements.
use gpio::{Gpio, Interrupt, Level, Line, Trigger};
use proptest::prelude::*;

#[derive(Default)]
struct Bank {
    high: bool,
    pending: bool,
    armed: Option<Trigger>,
    on_ack: Option<bool>,
    read_error: bool,
}
impl Gpio for Bank {
    type Pin = ();
    type Error = ();
    fn get(&self, (): ()) -> Result<bool, ()> {
        if self.read_error {
            Err(())
        } else {
            Ok(self.high)
        }
    }
    fn set(&mut self, (): (), _: bool) -> Result<(), ()> {
        Err(())
    }
}
impl Interrupt for Bank {
    fn interrupt(&mut self, (): (), t: Trigger) -> Result<(), ()> {
        self.armed = Some(t);
        self.pending = t.asserted(self.high, self.high);
        Ok(())
    }
    fn mask(&mut self, (): ()) -> Result<(), ()> {
        self.armed = None;
        Ok(())
    }
    fn take_irq(&mut self, (): ()) -> Result<bool, ()> {
        assert_eq!(self.armed, None);
        if let Some(new) = self.on_ack.take() {
            self.high = new;
        }
        Ok(core::mem::take(&mut self.pending))
    }
}

proptest! {
    #[test]
    fn persistent_level_and_transition_during_ack(
        active_low in any::<bool>(), initial in any::<bool>(),
        target in any::<bool>(), at_ack in any::<bool>(),
    ) {
        let l=Line{pin:(),active_low};
        let mut g=Bank{high:initial,on_ack:Some(at_ack),..Bank::default()};
        let armed=l.arm_level(&mut g,target).unwrap();
        if initial^active_low==target {
            prop_assert_eq!(armed,Level::Pending);
            prop_assert_eq!(g.armed,None);
            prop_assert_eq!(g.high,at_ack);
        } else {
            prop_assert_eq!(armed,Level::Armed);
            let physical=target^active_low;
            prop_assert_eq!(g.armed,Some(if physical {Trigger::High} else {Trigger::Low}));
            g.high=physical;
            g.pending=true;
        }
        prop_assert_eq!(l.mask_level(&mut g),Ok(at_ack^active_low));
        prop_assert_eq!(g.armed,None);
        prop_assert!(!g.pending);
    }
}

#[test]
fn mask_reconciles_unconfirmed_sample() {
    let l = Line {
        pin: (),
        active_low: false,
    };
    let mut g = Bank {
        high: true,
        read_error: true,
        ..Bank::default()
    };
    assert_eq!(l.arm_level(&mut g, true), Err(()));
    assert_eq!(g.armed, Some(Trigger::High));
    assert!(g.pending);
    g.read_error = false;
    assert_eq!(l.mask_level(&mut g), Ok(true));
    assert_eq!(g.armed, None);
    assert!(!g.pending);
}
