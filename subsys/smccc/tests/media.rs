//! Exynos firmware and engine handshakes.
use hw::Kind;
use smccc::exynos::media::{Error, Protection, Resource, State};
use smccc_model::Model;

#[test]
fn engine_status_is_a_word() {
    let mut monitor = Model::default();
    monitor.status(1 << 32);
    monitor.status(u64::MAX);
    monitor.status(0);
    let engine = Resource::Engine(13);
    let mut owner = Protection::new(engine);
    assert_eq!(owner.resource(), engine);
    owner.set(&mut monitor, false).unwrap();
    owner.set(&mut monitor, true).unwrap();
    owner.set(&mut monitor, true).unwrap();
    assert_eq!(owner.state(), State::Held);
    assert_eq!(owner.set(&mut monitor, false), Err(Error::Status(u32::MAX)));
    assert_eq!(owner.state(), State::Held);
    owner.set(&mut monitor, false).unwrap();
    assert_eq!(owner.state(), State::Free);
    assert_eq!(
        monitor.calls,
        [
            [0x8200_2010, 0, 13, 1, 0, 0, 0, 0],
            [0x8200_2010, 0, 13, 0, 0, 0, 0, 0],
            [0x8200_2010, 0, 13, 0, 0, 0, 0, 0]
        ]
    );
}

#[test]
fn lost_acknowledgement_quarantines_the_mapping() {
    let mut monitor = Model::default();
    monitor.status(0x8003);
    monitor.replies.push_back(Err(Kind::Timeout));
    monitor.status(0x8001);
    monitor.status(0);
    let mut owner = Protection::new(Resource::MfcFirmware(0x8100_0000));
    assert_eq!(owner.set(&mut monitor, true), Err(Error::Status(0x8003)));
    assert_eq!(owner.state(), State::Free);
    assert_eq!(
        owner.set(&mut monitor, true),
        Err(Error::Transport(Kind::Timeout))
    );
    assert_eq!(owner.state(), State::Uncertain);
    assert_eq!(owner.set(&mut monitor, true), Err(Error::Uncertain));
    assert_eq!(owner.set(&mut monitor, false), Err(Error::Status(0x8001)));
    assert_eq!(owner.state(), State::Uncertain);
    owner.set(&mut monitor, false).unwrap();
    assert_eq!(owner.state(), State::Free);
    assert_eq!(
        monitor.calls,
        [
            [0x8200_2112, 0x8100_0000, 0, 0, 0, 0, 0, 0],
            [0x8200_2112, 0x8100_0000, 0, 0, 0, 0, 0, 0],
            [0x8200_2113, 0x8100_0000, 0, 0, 0, 0, 0, 0],
            [0x8200_2113, 0x8100_0000, 0, 0, 0, 0, 0, 0]
        ]
    );
}

#[test]
fn vanished_monitor_preserves_the_lease() {
    let mut monitor = Model::default();
    monitor.status(0);
    let mut owner = Protection::new(Resource::Engine(0));
    owner.set(&mut monitor, true).unwrap();
    monitor.vanish();
    assert_eq!(
        owner.set(&mut monitor, false),
        Err(Error::Transport(Kind::Gone))
    );
    assert_eq!(owner.state(), State::Uncertain);
}

#[test]
fn service_requires_a_valid_idle_handoff() {
    use smccc_model::media::{Change, Fault, Service};
    let mut service = Service::new(0, Some(0x8200_0000));
    let ip = Resource::Engine(0);
    let code = Resource::MfcFirmware(0x8200_0000);
    for mut denied in [
        ip.frame(true),
        Resource::MfcFirmware(1).frame(true),
        code.frame(true),
    ] {
        let selector = denied[0] as u32;
        if denied == code.frame(true) {
            denied[7] = 1;
        }
        service.input(denied);
        assert_eq!(service.enter(selector, true), None);
        assert!(service.complete());
        assert_ne!(service.output()[0], 0);
    }
    service.input(code.frame(true));
    assert_eq!(
        service.enter(0x8200_2112, true),
        Some(Change::Firmware(true))
    );
    service.inject(Fault::LostAck);
    service.input(ip.frame(true));
    assert_eq!(service.enter(0x8200_2010, true), Some(Change::Engine(true)));
    assert!(!service.complete() && service.engine() && service.firmware());
    service.input(code.frame(false));
    assert_eq!(service.enter(0x8200_2113, true), None);
    service.input(ip.frame(false));
    assert_eq!(service.enter(0x8200_2010, false), None);
    service.input(ip.frame(false));
    assert_eq!(
        service.enter(0x8200_2010, true),
        Some(Change::Engine(false))
    );
    service.inject(Fault::Deny(0x8001));
    service.input(code.frame(false));
    assert_eq!(service.enter(0x8200_2113, true), None);
    assert_eq!(service.output()[0], 0x8001);
    assert!(service.firmware());
    service.input(code.frame(false));
    assert_eq!(
        service.enter(0x8200_2113, true),
        Some(Change::Firmware(false))
    );
    assert!(!service.firmware() && !service.engine());
    assert_eq!(service.calls().len(), 10);
}
