//! AOSP mode changes retain a single controller claim until settled.
use hw::time::ms;
use i2c_model::{SimI2c, TargetBus};
use nci::Tag;
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{ADDRESS, Config, Controller, Error, Fault, Invalid, Port, Shutdown, State, Wait};
use st21nfc_model::{ModelConfig, Script, St21};

fn fixture(reply: Script) -> (Sim<FlatRegs>, Controller, SimI2c) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut ctrl = Controller::new(Config::new(ADDRESS));
    ctrl.handoff(&h);
    let mut target = St21::new(ModelConfig::default());
    target.script(reply);
    let bus = SimI2c::new(TargetBus::new().with(ADDRESS, target));
    (h, ctrl, bus)
}
#[test]
fn confirmed() {
    for (mode, v) in [
        (Shutdown::Off, 0),
        (Shutdown::CardEmulation, 1),
        (Shutdown::Charging, 2),
    ] {
        let (h, mut c, mut bus) = fixture(
            Script::expect(0xf02, &[2, v])
                .notify(0xf10, &[2])
                .reply(&[0]),
        );
        let mut buf = [0; 258];
        let mut count = 0;
        let mut port = Port::new(&mut bus, &h, &mut buf);
        h.run(c.close(&mut port, mode, |p| {
            assert_eq!(p.tag, Tag::Notification(0xf10));
            count += 1;
        }))
        .unwrap();
        assert_eq!(count, 1);
        assert_eq!(c.state(), State::Stopped);
        assert!(!c.must_reset());
        assert!(h.now().since(hw::Instant::ZERO) >= ms(50));
        assert_eq!(
            h.run(c.close(&mut port, mode, |_| panic!())),
            Err(Invalid::State.into())
        );
        assert_eq!(bus.bus.target_mut::<St21>(ADDRESS).unwrap().remaining(), 0);
    }
}
#[test]
fn ambiguous() {
    let (h, mut c, mut bus) = fixture(Script::expect(0xf02, &[2, 0]));
    let mut buf = [0; 258];
    let mut port = Port::new(&mut bus, &h, &mut buf).gate(|| Ok(false));
    assert_eq!(
        h.run(c.close(&mut port, Shutdown::Off, |_| panic!())),
        Err(Error::Timeout {
            waiting_for: Wait::Close,
            timeout: hw::Timeout {
                after: ms(100),
                last: Some(0)
            }
        })
    );
    assert!(c.must_reset());
    assert_eq!(c.state(), State::Stopped);
    let (h, mut c, mut bus) = fixture(Script::expect(0xf02, &[2, 0]).reply(&[4]));
    let mut port = Port::new(&mut bus, &h, &mut buf);
    assert_eq!(
        h.run(c.close(&mut port, Shutdown::Off, |_| panic!())),
        Err(Fault::Status(4).into())
    );
    assert!(c.must_reset());
}
#[test]
fn cancelled_during_settle() {
    let (h, mut c, mut bus) = fixture(Script::expect(0xf02, &[2, 1]).reply(&[0]));
    let mut buf = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut buf);
    assert!(
        h.run_within(
            ms(10),
            c.close(&mut io, Shutdown::CardEmulation, |_| panic!())
        )
        .is_none()
    );
    assert_eq!(c.state(), State::Closing);
    assert!(c.must_reset());
    assert_eq!(
        h.run(c.start_on(&mut io, |_| panic!())),
        Err(Invalid::Interrupted.into())
    );
}
