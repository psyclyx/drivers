//! Chip identification, speed switches, patch policy and setup failure.
mod common;
use bt_hci::{BdAddr, Opcode, Quirks};
use common::*;
use hci_uart::{
    Controller, Error, Fault, Identity, Invalid, State, Wait,
    bcm::Options,
    qca::Firmware,
    wire::{
        bcm::{Pcm, SleepMode},
        qca::Baud,
    },
};
use hci_uart_model::{Fault as Inject, Profile};
use hw::time::{ms, us};
use uart::{Flow, Line};

#[test]
fn configuration_is_passive() {
    let mut cfg = fast();
    assert!(matches!(
        Controller::new(&mut [0; 256], &mut [0; 16], cfg),
        Err(Error::Invalid(Invalid::Buffers))
    ));
    assert!(matches!(
        Controller::new(&mut [0; 257], &mut [0; 4], cfg),
        Err(Error::Invalid(Invalid::Buffers))
    ));
    cfg.retries.wake = 0;
    assert!(matches!(
        Controller::new(&mut [0; 257], &mut [0; 5], cfg),
        Err(Error::Invalid(Invalid::Policy))
    ));
    let (s, mut u) = world(Profile::Plain, 4);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    assert_eq!(
        s.run(c.load_bcm(&mut u, &s, None, Options::linux(HIGH))),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        s.run(c.load_qca(&mut u, &s, Firmware::Rom(Baud::BOOT), None)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(u.calls(), 0);
    assert_eq!(c.state(), State::Attached);
}

#[test]
fn broadcom_patch_and_audio_setup() {
    let (s, mut u) = world(Profile::Broadcom, 3);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    let mut name = [0; 248];
    let old = s.run(c.probe_bcm(&mut u, &s, Some(&mut name))).unwrap();
    assert_eq!(old.chip, 7);
    assert_eq!(old.features, [0x49, 2, 3, 4, 5, 6, 7, 8]);
    assert!(name.starts_with(b"halos-bt-hci-model"));
    assert_eq!(c.state(), State::Identified);
    let pcm = Pcm::from_bytes([1, 2, 0, 1, 0]);
    let sleep = SleepMode::linux(false, true);
    let options = Options {
        pcm: Some(pcm),
        sleep: Some(sleep),
        address: Some(ADDRESS),
        ..Options::linux(4_000_000)
    };
    let info = s.run(c.load_bcm(&mut u, &s, Some(hcd()), options)).unwrap();
    assert_eq!(info.address, Some(ADDRESS));
    assert_eq!(info.line, Line::new(4_000_000, Flow::RtsCts));
    assert_eq!(info.quirks, Quirks::STRICT_DUPLICATE_FILTER);
    assert_eq!(c.detected(), Some(info));
    let Identity::Broadcom(updated) = info.identity else {
        panic!()
    };
    assert_eq!(updated.version.hci_rev, 0x42);
    assert_ne!(updated.version, old.version);
    let peer = &u.serial.peer;
    assert_eq!(peer.errors, 0);
    assert_eq!(peer.hci.resets, 2);
    assert_eq!(peer.pcm, pcm.bytes());
    assert_eq!(peer.sleep, Some(sleep.bytes()));
    let opcodes = peer
        .commands
        .iter()
        .map(|cmd| u16::from_le_bytes([cmd[0], cmd[1]]))
        .collect::<Vec<_>>();
    assert!(
        opcodes
            .windows(5)
            .any(|w| w == [0xfc2e, 0xfc4c, 0xfc4e, 0xfc45, 0xfc18])
    );
    assert!(s.now().since(hw::Instant::ZERO) >= ms(500));
    assert_eq!(c.state(), State::Ready);
    assert_eq!(
        s.run(c.probe_qca(&mut u, &s)),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn broadcom_unprovisioned_address_and_clock_quirk() {
    let (s, mut u) = world(Profile::Broadcom, 17);
    u.serial.peer.hci.config_mut().bdaddr = BdAddr([0xaa; 6]);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_bcm(&mut u, &s, None)).unwrap();
    let mut options = Options {
        no_uart_clock_set: true,
        ..Options::linux(4_000_000)
    };
    options.address = Some(BdAddr::NONE);
    assert_eq!(
        s.run(c.load_bcm(&mut u, &s, None, options)),
        Err(Error::Invalid(Invalid::Address))
    );
    options.address = None;
    let info = s.run(c.load_bcm(&mut u, &s, None, options)).unwrap();
    assert!(
        info.quirks
            .contains(Quirks::INVALID_BDADDR | Quirks::USE_BDADDR_PROPERTY)
    );
    assert_eq!(u.serial.peer.hci.resets, 1);
    assert!(
        u.serial
            .peer
            .commands
            .iter()
            .all(|c| c[..2] != [0x45, 0xfc])
    );
}

#[test]
fn qca_final_vendor_reply_even_at_exact_multiple() {
    for mode in 0..=3 {
        let (s, mut u) = world(Profile::Qualcomm, 5);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        let version = s.run(c.probe_qca(&mut u, &s)).unwrap();
        assert_eq!((version.product, version.suffix()), (0x1234, 0x21));
        let image = patch(486, mode);
        let mut nvram = nvm();
        let info = s
            .run(c.load_qca(&mut u, &s, files(&image, &mut nvram, true), Some(ADDRESS)))
            .unwrap();
        assert_eq!(info.address, Some(ADDRESS));
        assert_eq!(info.quirks, Quirks::NONE);
        assert_eq!(
            info.identity,
            Identity::Qca(hci_uart::wire::qca::Version {
                patch: 7,
                ..version
            })
        );
        assert!(c.ibs().unwrap().asleep());
        assert_eq!(u.serial.peer.errors, 0);
        assert_eq!(u.serial.peer.images, [image, nvram]);
        assert_eq!(
            &u.serial.changes[1..],
            &[
                Line::new(115_200, Flow::Hold),
                Line::new(HIGH, Flow::Hold),
                Line::new(HIGH, Flow::RtsCts)
            ]
        );
        let write = u
            .serial
            .peer
            .commands
            .iter()
            .find(|cmd| cmd[..2] == [0x14, 0xfc])
            .unwrap();
        assert_eq!(write[3..], ADDRESS.swapped().0);
        assert_eq!(u.serial.peer.hci.resets, 1);
    }
}
#[test]
fn qca_pair_check_and_host_address_policy() {
    let (s, mut u) = world(Profile::Qualcomm, 16);
    u.serial.peer.hci.config_mut().bdaddr = BdAddr([0x22; 6]);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_qca(&mut u, &s)).unwrap();
    let mut image = patch(64, 3);
    image[16] = 8;
    let calls = u.calls();
    assert_eq!(
        s.run(c.load_qca(&mut u, &s, files(&image, &mut nvm(), false), None)),
        Err(Error::Invalid(Invalid::Version))
    );
    assert_eq!(u.calls(), calls);
    image[16] = 0x34;
    let result = s
        .run(c.load_qca(&mut u, &s, files(&image, &mut nvm(), false), None))
        .unwrap();
    assert!(result.quirks.contains(Quirks::USE_BDADDR_PROPERTY));
    assert!(c.ibs().is_none());
}
#[test]
fn qca_boot_without_external_files() {
    let (s, mut u) = world(Profile::Qualcomm, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_qca(&mut u, &s)).unwrap();
    let result = s
        .run(c.load_qca(&mut u, &s, Firmware::Rom(Baud::BOOT), None))
        .unwrap();
    assert_eq!(result.line, BOOT);
    assert_eq!(u.serial.peer.images, [] as [Vec<u8>; 0]);
    assert!(c.ibs().is_none());
}
#[test]
fn timed_failure_and_cancellation_require_cold_reset() {
    let (s, mut u) = world(Profile::Broadcom, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    assert!(s.run_within(ms(2), c.probe_bcm(&mut u, &s, None)).is_none());
    assert_eq!(c.state(), State::Probing);
    assert_eq!(
        s.run(c.probe_bcm(&mut u, &s, None)),
        Err(Error::Invalid(Invalid::State))
    );
    c.after_reset(&s);
    u.inject(Inject::Drop(Opcode::RESET));
    assert!(matches!(
        s.run_within(ms(8), c.probe_bcm(&mut u, &s, None)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    c.after_reset(&s);
    s.run(c.probe_bcm(&mut u, &s, None)).unwrap();
    assert!(
        s.run_within(
            us(150),
            c.load_bcm(&mut u, &s, Some(hcd()), Options::linux(HIGH))
        )
        .is_none()
    );
    assert_eq!(c.state(), State::Loading);
    assert_eq!(
        s.run(c.load_bcm(&mut u, &s, None, Options::linux(HIGH))),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn setup_errors_propagate_with_phase() {
    for (fault, want) in [
        (Inject::BadVendor, Fault::Reply),
        (Inject::Reject(Opcode(0xfc00), 12), Fault::Status(12)),
    ] {
        let (s, mut u) = world(Profile::Qualcomm, 2);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        u.inject(fault);
        assert_eq!(s.run(c.probe_qca(&mut u, &s)), Err(Error::Device(want)));
        assert_eq!(c.failure(), Some(Error::Device(want)));
    }
    let (s, mut u) = world(Profile::Qualcomm, 5);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_qca(&mut u, &s)).unwrap();
    u.inject(Inject::Drop(Opcode(0xfc48)));
    assert!(matches!(
        s.run(c.load_qca(&mut u, &s, Firmware::Rom(Baud::new(HIGH).unwrap()), None)),
        Err(Error::Timeout {
            waiting_for: Wait::Speed,
            ..
        })
    ));
}
#[test]
fn verified_address_and_patch_error() {
    let (s, mut u) = world(Profile::Broadcom, 8);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_bcm(&mut u, &s, None)).unwrap();
    u.inject(Inject::Reject(Opcode(0xfc4c), 9));
    assert_eq!(
        s.run(c.load_bcm(&mut u, &s, Some(hcd()), Options::linux(HIGH))),
        Err(Error::Device(Fault::Status(9)))
    );
    assert!(
        u.serial
            .peer
            .commands
            .iter()
            .all(|cmd| cmd[..2] != [0x4e, 0xfc])
    );
    let (s, mut u) = world(Profile::Qualcomm, 8);
    c.after_reset(&s);
    s.run(c.probe_qca(&mut u, &s)).unwrap();
    u.inject(Inject::IgnoreAddress);
    assert_eq!(
        s.run(c.load_qca(&mut u, &s, Firmware::Rom(Baud::BOOT), Some(ADDRESS))),
        Err(Error::Device(Fault::Address))
    );
}
