//! Futures dropped at every platform request and inside the reset hold.
mod common;
use common::{bounded, clean, world};
use hw::time::{ms, us};
use m31_eusb2::{Role, State};
use m31_eusb2_model::resources;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut phy) = world();
    let mut cut = Interruption::new(nth);
    s.with_device(|m, _| m.enable_debugger(true));
    let mut set = async |resource, on| {
        cut.around(|| s.with_device(|m, cx| m.resource(cx.now(), resource, on)))
            .await
    };
    let outcome = s.run_within(ms(100), async {
        phy.start(&s, &mut set, Role::Device, true).await?;
        phy.start(&s, &mut set, Role::Host, true).await?;
        phy.suspend(&s, &mut set).await?;
        phy.resume(&s, &mut set).await?;
        phy.disconnect(&s, &mut set, false).await?;
        phy.stop(&s, &mut set).await
    });
    if let Some(result) = outcome {
        assert_eq!(nth, 0);
        result.unwrap();
    } else {
        bounded(&s, phy.stop(&s, &mut set)).unwrap();
    }
    assert_eq!(cut.hit(), nth != 0);
    assert_eq!(phy.state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(m.held(), [], "boundary {nth}");
        assert!(m.debugger(), "boundary {nth}");
        assert_eq!(m.violations(), [""; 0], "boundary {nth}");
    });
    cut.count()
}

#[test]
fn every_interrupted_request_is_reconciled() {
    let count = exercise(0);
    assert!(count >= 40);
    println!("request boundaries {count}");
    for nth in 1..=count {
        exercise(nth);
    }
}

#[test]
fn a_cut_reset_pulse_is_held_in_full_on_the_way_down() {
    let (s, mut phy) = world();
    let mut set = resources(&s);
    let start = phy.start(&s, &mut set, Role::Device, false);
    assert!(s.run_within(us(1550), start).is_none());
    bounded(&s, phy.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.held(), []));
    clean(&s);
}
