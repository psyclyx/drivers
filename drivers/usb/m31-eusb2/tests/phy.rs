//! Bring-up, suspend and the debugger hand-over against the model.
mod common;
use common::{BOARD, bounded, bring_up, clean, config, sim, world};
use hw::{Mmio, Reg, time::us};
use m31_eusb2::{
    Config, Controller, Error, Fault, Invalid, Reference, Resource, Role, State, Unsupported,
    Write, regs as r,
};
use m31_eusb2_model::resources;
use probe::fault::{DropWrites, Faulty};
use proptest::prelude::*;

#[test]
fn both_reference_rates_reach_operation() {
    for hz in [19_200_000, 38_400_000] {
        let reference = Reference::from_hz(hz).unwrap();
        let s = sim(reference);
        let mut phy = Controller::new(s.mmio(), Config::new(reference)).unwrap();
        bring_up(&s, &mut phy, Role::Device);
        assert_eq!(phy.state(), State::Running(Role::Device));
        assert_eq!(s.now().as_nanos(), 1_600_000);
        clean(&s);
    }
    assert_eq!(
        Reference::from_hz(24_000_000),
        Err(Error::Unsupported(Unsupported::Reference(24_000_000)))
    );
}

#[test]
fn board_writes_follow_the_tuning_and_other_fields_survive() {
    let s = sim(Reference::Mhz19_2);
    let mut phy = Controller::new(s.mmio(), Config::new(Reference::Mhz19_2)).unwrap();
    bring_up(&s, &mut phy, Role::Device);
    assert_eq!(s.mmio().read(r::XCFGI_39_32), 0x52);
    assert_eq!(s.mmio().read(r::XCFGI_71_64), 0xa7);
    assert_eq!(s.mmio().read(r::XCFGI_159_152), r::SE0_TIMEOUT_EN);

    let (s, mut phy) = world();
    bring_up(&s, &mut phy, Role::Device);
    for write in BOARD {
        assert_eq!(s.mmio().read(Reg::<u32>::new(write.offset)), write.value);
    }
    clean(&s);
}

#[test]
fn bad_board_writes_fail_before_io() {
    let (s, _) = world();
    for offset in [1, 0x29c, usize::MAX] {
        let bad = [Write::new(0, offset)];
        let cfg = Config {
            overrides: &bad,
            ..config()
        };
        assert!(matches!(
            Controller::new(s.mmio(), cfg),
            Err(Error::Invalid(Invalid::Register(x))) if x == offset
        ));
    }
    assert_eq!(s.records(), []);
}

#[test]
fn bus_suspend_keeps_supplies_repeater_and_registers() {
    use Resource::{EudDetect, Repeater, Vdd, Vdda12};
    let (s, mut phy) = world();
    let mut set = resources(&s);
    for role in [Role::Device, Role::Host] {
        bring_up(&s, &mut phy, role);
        let writes = s.trace().len();
        bounded(&s, phy.suspend(&s, &mut set)).unwrap();
        assert_eq!(phy.state(), State::Suspended(role));
        s.with_device(|m, _| assert_eq!(m.held(), [Vdd, Vdda12, EudDetect, Repeater]));
        let start = s.now();
        bounded(&s, phy.resume(&s, &mut set)).unwrap();
        assert_eq!(s.now().since(start), us(1500));
        assert_eq!(s.trace().len(), writes);
        s.with_device(|m, _| assert!(m.operational()));
        bounded(&s, phy.disconnect(&s, &mut set, false)).unwrap();
        assert_eq!(phy.state(), State::Stopped);
        s.with_device(|m, _| assert_eq!(m.held(), []));
    }
    clean(&s);
}

#[test]
fn power_down_order_is_the_vendors() {
    use Resource::{EudDetect, RefClk, RefClkSrc, Refgen, Repeater, Vdd, Vdda12};
    let (s, mut phy) = world();
    bring_up(&s, &mut phy, Role::Device);
    let before = s.with_device(|m, _| m.transitions().len());
    bounded(&s, phy.stop(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        let order: Vec<_> = m.transitions()[before..].iter().map(|x| x.0).collect();
        assert_eq!(
            order,
            [RefClk, RefClkSrc, EudDetect, Vdda12, Vdd, Refgen, Repeater]
        );
    });
    clean(&s);
}

#[test]
fn a_live_debugger_keeps_the_device_role_untouched() {
    let (s, mut phy) = world();
    let mut set = resources(&s);
    s.with_device(|m, _| m.enable_debugger(true));
    bounded(&s, phy.start(&s, &mut set, Role::Device, true)).unwrap();
    assert_eq!(phy.state(), State::Debugger);
    s.with_device(|m, _| assert!(m.debugger_alive()));
    // Unplugging with the debugger live keeps everything on.
    bounded(&s, phy.disconnect(&s, &mut set, true)).unwrap();
    assert_eq!(phy.state(), State::Debugger);
    s.with_device(|m, _| assert!(m.debugger_alive()));
    assert_eq!(s.trace(), []);
    // The debugger let go. A normal start needs no power cycle.
    s.with_device(|m, _| m.enable_debugger(false));
    bring_up(&s, &mut phy, Role::Device);
    clean(&s);
}

#[test]
fn a_host_session_borrows_the_phy_from_the_debugger() {
    let (s, mut phy) = world();
    let mut set = resources(&s);
    for suspended in [false, true] {
        s.with_device(|m, _| m.enable_debugger(true));
        bounded(&s, phy.start(&s, &mut set, Role::Host, true)).unwrap();
        s.with_device(|m, _| assert!(m.operational() && !m.debugger()));
        if suspended {
            bounded(&s, phy.suspend(&s, &mut set)).unwrap();
        }
        bounded(&s, phy.disconnect(&s, &mut set, false)).unwrap();
        assert_eq!(phy.state(), State::Debugger);
        s.with_device(|m, _| assert!(m.debugger_alive()));
    }
    bounded(&s, phy.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.held(), []));
    clean(&s);
}

#[test]
fn every_refused_request_unwinds_and_allows_a_restart() {
    for resource in [
        Resource::Refgen,
        Resource::Vdd,
        Resource::Vdda12,
        Resource::EudDetect,
        Resource::Repeater,
        Resource::RefClkSrc,
        Resource::RefClk,
        Resource::PhyReset,
        Resource::DebuggerOff,
    ] {
        for enable in [true, false] {
            let (s, mut phy) = world();
            let mut set = resources(&s);
            s.with_device(|m, _| {
                m.enable_debugger(true);
                m.refuse(resource, enable);
            });
            let error = bounded(&s, async {
                phy.start(&s, &mut set, Role::Host, true).await?;
                phy.stop(&s, &mut set).await
            })
            .unwrap_err();
            assert_eq!(error, Error::Device(Fault::Resource { resource, enable }));
            assert_eq!(phy.state(), State::Failed);
            bounded(&s, phy.stop(&s, &mut set)).unwrap();
            s.with_device(|m, _| {
                assert_eq!(m.held(), []);
                assert!(m.debugger());
                m.enable_debugger(false);
            });
            bring_up(&s, &mut phy, Role::Device);
            clean(&s);
        }
    }
}

#[test]
fn a_dropped_write_is_reported() {
    let (s, _) = world();
    let mmio = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: r::FSEL_SEL.offset,
        },
    );
    let mut phy = Controller::new(mmio, config()).unwrap();
    let error = bounded(&s, phy.start(&s, &mut resources(&s), Role::Device, false)).unwrap_err();
    assert_eq!(
        error,
        Error::Device(Fault::Readback {
            offset: r::FSEL_SEL.offset,
            wanted: 1,
            got: 0
        })
    );
    s.with_device(|m, _| assert_eq!(m.held(), []));
}

#[test]
fn calls_out_of_order_change_nothing() {
    let (s, mut phy) = world();
    let mut set = resources(&s);
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(bounded(&s, phy.suspend(&s, &mut set)), state);
    assert_eq!(bounded(&s, phy.resume(&s, &mut set)), state);
    assert_eq!(bounded(&s, phy.disconnect(&s, &mut set, false)), state);
    s.with_device(|m, _| assert_eq!(m.transitions(), []));
    bring_up(&s, &mut phy, Role::Device);
    let again = bounded(&s, phy.start(&s, &mut set, Role::Host, false));
    assert_eq!(again, state);
    s.with_device(|m, _| assert!(m.operational()));
}

proptest! {
    #[test]
    fn any_session_ends_clean(steps in proptest::collection::vec(0u8..6, 1..24)) {
        let (s, mut phy) = world();
        let mut set = resources(&s);
        for step in steps {
            let debugger = s.with_device(|m, _| m.debugger());
            let result = match step {
                0 => bounded(&s, phy.start(&s, &mut set, Role::Device, debugger)),
                1 => bounded(&s, phy.start(&s, &mut set, Role::Host, debugger)),
                2 => bounded(&s, phy.suspend(&s, &mut set)),
                3 => bounded(&s, phy.resume(&s, &mut set)),
                4 => bounded(&s, phy.disconnect(&s, &mut set, debugger)),
                _ => {
                    // The boot loader or a debugger client flips the enable
                    // only while the PHY is not in use.
                    if matches!(phy.state(), State::Attached | State::Stopped | State::Debugger) {
                        s.with_device(|m, _| m.enable_debugger(!debugger));
                    }
                    Ok(())
                }
            };
            prop_assert!(matches!(result, Ok(()) | Err(Error::Invalid(Invalid::State))));
            if matches!(phy.state(), State::Running(_)) {
                prop_assert!(s.with_device(|m, _| m.operational()));
            }
        }
        bounded(&s, phy.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.held(), []);
            assert_eq!(m.violations(), [""; 0]);
        });
    }
}
