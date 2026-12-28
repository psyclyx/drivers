//! Setup, cables and the headset sequences.
mod common;
use common::{ADDRESS, World};
use hw::{Instant, time::ms};
use i2c::{Addr, ErrorKind};
use wcd939x_usbss::{
    Cable, Config, Controller, Error, Fault, Invalid, Mode, Orientation, Power, State, Threshold,
    regs::Reg,
};
use wcd939x_usbss_model::{Fault as F, ModelConfig};

#[test]
fn start_programs_the_protection() {
    let mut w = World::up();
    assert_eq!(w.c.state(), State::Running);
    w.expect(&[
        (Reg::FsmOverride, 0x77),
        (Reg::DpEn, 0x08),
        (Reg::DnEn, 0x08),
        (Reg::DpBias, 0xcf),
        (Reg::DnBias, 0xcf),
        (Reg::Mg1Bias, 0xcf),
        (Reg::Mg2Bias, 0xcf),
        // Version 2.0 clears bit 1.
        (Reg::Mg1En, 0x0c),
        (Reg::Mg2En, 0x0c),
        (Reg::AuxpCtl, 0xc1),
        (Reg::AuxpThresh, 0xe0),
        (Reg::AuxmThresh, 0xe0),
        (Reg::FunctionEnable, 0x05),
        (Reg::Equalizer1, 0x40),
        (Reg::CpldoCtl2, 0xff),
        (Reg::SwitchEnable, 0x98),
        (Reg::SwitchSelect0, 0x14),
        (Reg::SsCntl, 0x0d),
    ]);
    let mut w = World::new(
        Config {
            threshold: Threshold::V4_2,
            sbu_pulldowns: false,
            ..Config::new(ADDRESS)
        },
        ModelConfig {
            second: false,
            ..ModelConfig::default()
        },
    );
    w.start();
    w.attach(Cable::Usb);
    w.expect(&[
        (Reg::FsmOverride, 0x7f),
        (Reg::DpEn, 0x0c),
        (Reg::DnEn, 0x0c),
        (Reg::Mg1En, 0x0e),
        (Reg::Mg1Bias, 0xce),
        (Reg::Mg2Bias, 0xce),
        (Reg::DpBias, 0xcf),
    ]);
}

#[test]
fn start_undoes_what_firmware_left() {
    let mut w = World::new(Config::new(ADDRESS), ModelConfig::default());
    w.chip().set(Reg::SsCntl, 0x1c);
    w.chip().set(Reg::SwitchEnable, 0xff);
    w.chip().set(Reg::SwitchSelect0, 0x40);
    w.start();
    assert_eq!(w.h.now(), Instant::ZERO + ms(10));
    assert!(!w.c.in_standby());
    w.expect(&[
        (Reg::SsCntl, 0x0d),
        (Reg::SwitchEnable, 0x98),
        (Reg::SwitchSelect0, 0x14),
    ]);
}

#[test]
fn usb_uses_the_equalizer_and_repeats_nothing() {
    let mut w = World::up();
    w.attach(Cable::Usb);
    w.expect(&[(Reg::Equalizer1, 0xc0), (Reg::SwitchEnable, 0x98)]);
    let before = w.b.transfers;
    w.attach(Cable::Usb);
    assert_eq!(w.b.transfers, before);
    w.detach(Cable::Usb);
    // The data switches stay closed for charger detection.
    w.expect(&[(Reg::Equalizer1, 0x40), (Reg::SwitchEnable, 0x98)]);
    w.attach(Cable::Usb);
    w.request(Mode::Standby);
    w.detach(Cable::Usb);
    w.expect(&[(Reg::Equalizer1, 0x40), (Reg::SwitchEnable, 0x80)]);
}

#[test]
fn the_charger_moves_with_the_switches_open() {
    let mut w = World::up();
    w.chip().clear_writes();
    w.attach(Cable::Charger);
    assert_eq!(
        w.chip().writes(),
        &[(0x403, 0x80), (0x404, 0x28), (0x403, 0x98)]
    );
    assert!(w.c.attached(Cable::Charger));
    w.chip().clear_writes();
    w.detach(Cable::Charger);
    assert_eq!(
        w.chip().writes(),
        &[(0x403, 0x80), (0x404, 0x14), (0x403, 0x98)]
    );
    w.attach(Cable::Charger);
    w.request(Mode::Standby);
    w.detach(Cable::Charger);
    w.expect(&[(Reg::SwitchEnable, 0x80), (Reg::SwitchSelect0, 0x14)]);
}

#[test]
fn aux_follows_the_orientation() {
    let mut w = World::up();
    w.request(Mode::Standby);
    w.attach(Cable::Usb);
    w.attach(Cable::Aux(Orientation::Cc1));
    w.expect(&[(Reg::SwitchEnable, 0xf8), (Reg::SwitchSelect0, 0x54)]);
    w.attach(Cable::Aux(Orientation::Cc2));
    w.expect(&[(Reg::SwitchEnable, 0xf8), (Reg::SwitchSelect0, 0x94)]);
    assert!(!w.c.attached(Cable::Aux(Orientation::Cc1)));
    w.detach(Cable::Aux(Orientation::Cc1));
    w.expect(&[(Reg::SwitchEnable, 0x98), (Reg::SwitchSelect0, 0x14)]);
}

#[test]
fn an_aux_route_that_does_not_close_is_opened() {
    let mut w = World::up();
    w.chip().inject(Some(F::Ignore(Reg::SwitchSelect0)));
    assert_eq!(
        go!(w.attach(Cable::Aux(Orientation::Cc1))),
        Err(Fault::Aux { got: 0x0c }.into())
    );
    assert_eq!(w.c.state(), State::Failed);
    assert_eq!(w.chip().get(Reg::SwitchEnable) & 0x60, 0);
    assert_eq!(go!(w.attach(Cable::Usb)), Err(Invalid::State.into()));
    w.chip().inject(None);
    w.start();
    w.attach(Cable::Aux(Orientation::Cc1));
}

#[test]
fn a_headset_takes_the_connector_and_gives_it_back() {
    let mut w = World::up();
    w.request(Mode::Usb);
    let began = w.h.now();
    w.attach(Cable::Headset);
    assert_eq!(w.h.now(), began + ms(10));
    assert_eq!(w.c.mode(), None);
    let straight = [
        (Reg::SwitchEnable, 0x9f),
        (Reg::SwitchSelect0, 0x02),
        (Reg::SwitchSelect1, 0x01),
        (Reg::SsCntl, 0x09),
        (Reg::PmpEn, 0x0f),
        (Reg::PmpOut1, 0x48),
        (Reg::ExtLinEn, 0xc4),
        (Reg::DcTrim2, 0x3c),
        (Reg::DcTrim3, 0x0f),
        (Reg::Mg1Bias, 0xcf),
        (Reg::Mg2Bias, 0xc7),
        (Reg::AudCoefLK5, 0x39),
        (Reg::GndCoefRK4, 0x73),
        (Reg::RatioL, 0),
    ];
    w.expect(&straight);
    go!(w.swap_ground(true)).unwrap();
    w.expect(&[
        (Reg::SwitchEnable, 0x9f),
        (Reg::SwitchSelect0, 0x01),
        (Reg::SwitchSelect1, 0),
        (Reg::Mg1Bias, 0xc7),
    ]);
    go!(w.swap_ground(false)).unwrap();
    w.expect(&straight);
    go!(w.audio_power(Power::Playback)).unwrap();
    w.expect(&[
        (Reg::SsCntl, 0x0c),
        (Reg::PmpEn, 0),
        (Reg::ExtLinEn, 0),
        (Reg::PmpClk, 0x10),
    ]);
    go!(w.audio_power(Power::Detect)).unwrap();
    w.expect(&[
        (Reg::SsCntl, 0x09),
        (Reg::PmpEn, 0x0f),
        (Reg::ExtLinEn, 0xc4),
    ]);
    w.detach(Cable::Headset);
    assert_eq!(w.c.mode(), Some(Mode::Standby));
    w.expect(&[
        (Reg::SwitchEnable, 0x80),
        (Reg::SwitchSelect0, 0x14),
        (Reg::SwitchSelect1, 0),
        (Reg::SsCntl, 0x1d),
        (Reg::PmpOut1, 0x08),
        (Reg::PmpEn, 0),
        (Reg::Mg2Bias, 0xcf),
    ]);
}

#[test]
fn a_jack_keeps_the_data_switches_where_they_are() {
    let mut w = World::new(
        Config {
            standby: false,
            ..Config::new(ADDRESS)
        },
        ModelConfig::default(),
    );
    w.start();
    w.attach(Cable::Jack);
    let straight = [
        (Reg::SwitchEnable, 0x9f),
        (Reg::SwitchSelect0, 0x15),
        (Reg::SwitchSelect1, 0),
        (Reg::Mg1Bias, 0xc7),
    ];
    w.expect(&straight);
    go!(w.swap_ground(true)).unwrap();
    w.expect(&[
        (Reg::SwitchEnable, 0x9f),
        (Reg::SwitchSelect0, 0x16),
        (Reg::SwitchSelect1, 1),
    ]);
    go!(w.swap_ground(false)).unwrap();
    w.expect(&straight);
    w.detach(Cable::Jack);
    assert_eq!(w.c.mode(), Some(Mode::Usb));
    w.expect(&[(Reg::SwitchEnable, 0x98), (Reg::SsCntl, 0x0d)]);
}

#[test]
fn a_headset_shares_with_nothing() {
    let mut w = World::up();
    assert_eq!(go!(w.swap_ground(true)), Err(Invalid::State.into()));
    assert_eq!(
        go!(w.audio_power(Power::Playback)),
        Err(Invalid::State.into())
    );
    let conflict = Err(Invalid::Conflict.into());
    for cable in [Cable::Usb, Cable::Charger, Cable::Aux(Orientation::Cc2)] {
        w.attach(cable);
        assert_eq!(go!(w.attach(Cable::Headset)), conflict);
        w.detach(cable);
        w.attach(Cable::Headset);
        let before = w.b.transfers;
        assert_eq!(go!(w.attach(cable)), conflict);
        assert_eq!(go!(w.attach(Cable::Jack)), conflict);
        assert_eq!(go!(w.request(Mode::Standby)), conflict);
        w.detach(cable);
        assert_eq!(w.b.transfers, before);
        w.detach(Cable::Headset);
    }
    assert_eq!(w.c.state(), State::Running);
}

#[test]
fn addresses_and_order_are_checked_without_io() {
    for addr in [Addr::new(0), Addr::ten(0x10e).unwrap()] {
        assert_eq!(
            Controller::new(Config::new(addr)).err(),
            Some(Invalid::Address.into())
        );
    }
    let mut w = World::new(Config::new(ADDRESS), ModelConfig::default());
    assert_eq!(go!(w.attach(Cable::Usb)), Err(Invalid::State.into()));
    assert_eq!(go!(w.request(Mode::Usb)), Err(Invalid::State.into()));
    go!(w.stop()).unwrap();
    assert_eq!(w.b.transfers, 0);
}

#[test]
fn one_retry_then_a_restart() {
    let mut w = World::up();
    w.b.inject(i2c_model::Fault::Fail {
        kind: ErrorKind::Timeout,
        times: 1,
    });
    w.attach(Cable::Usb);
    w.chip().inject(Some(F::Nak(Reg::SwitchSelect0)));
    assert_eq!(
        go!(w.attach(Cable::Charger)),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(w.c.state(), State::Failed);
    w.chip().inject(None);
    go!(w.stop()).unwrap();
    assert_eq!(w.c.state(), State::Stopped);
    w.expect(&[
        (Reg::SwitchEnable, 0x98),
        (Reg::SwitchSelect0, 0x14),
        (Reg::Equalizer1, 0x40),
    ]);
    w.start();
    w.b.vanish();
    assert_eq!(go!(w.attach(Cable::Usb)), Err(Error::Gone));
}
