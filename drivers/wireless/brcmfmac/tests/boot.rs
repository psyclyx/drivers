//! NCI reset, RAM windows and firmware fault boundaries.
mod common;
use brcmfmac::{
    Config, Controller, Error, Fault, Invalid, State, Unsupported, Wait,
    regs::config as reg,
    wire::firmware::{POINTER, RAM_BASE, RAM_BYTES},
};
use brcmfmac_model::{Fault as Inject, ModelConfig, SHARED};
use common::*;
use hw::{PciConfig, PciId, PciKey, time::ms};

#[test]
fn nci_and_signed_boot() {
    let (s, mut c, p) = world();
    let found = s.run(c.prepare(&s, &p)).unwrap();
    assert_eq!(found.id, 0x4390);
    assert_eq!(found.cores.pcie, 130);
    assert_eq!(found.cores.arm.revision, 4);
    assert_eq!(found.cores.memory.revision, 12);
    assert_eq!(found.reported_bytes, 2 << 20);
    assert_ne!(found.reported_bytes, RAM_BYTES);
    assert!(found.secure);
    assert_eq!(p.read32(4) & 6, 6);
    assert_eq!(p.read32(reg::SUBSYSTEM_CONTROL), 0x80380);
    s.with_device(|m, _| {
        assert_eq!(m.regulators(), &[(0x1801_8658, 11), (0x1801_865c, 0x12000)]);
        assert_eq!(
            m.resets(),
            &[0x1812_0000, 0x1812_0000, 0x1812_1000, 0x1812_1000]
        );
        assert!(!m.running());
    });
    let input = image();
    let layout = input.layout(true).unwrap();
    assert_eq!(s.run(c.boot(&s, &p, &input)), Ok(SHARED));
    assert_eq!(c.state(), State::Ready);
    s.with_device(|m, _| {
        assert_eq!(m.word(RAM_BASE), 0x0403_0201);
        assert_eq!(m.word(RAM_BASE + 8), 9);
        assert_eq!(m.word(layout.entropy), 0x5555_5555);
        assert_eq!(m.word(0), 0);
        assert_eq!(m.word(POINTER), SHARED);
        assert!(m.running());
    });
    let shared = c.shared().unwrap();
    assert_eq!(shared.version(), 9);
    assert_eq!(shared.flows(), 16);
    assert_eq!(shared.firmware(), 0x12ab_3456);
    s.run(c.stop(&s, &p)).unwrap();
    assert_eq!(p.read32(4) & 4, 0);
    assert_eq!(p.read32(reg::SUBSYSTEM_CONTROL), 0x80080);
    assert_eq!(p.read32(reg::BAR1_WIN), 0);
    assert!(!s.with_device(|m, _| m.running()));
}

#[test]
fn preflight_rejects_wrong_device_and_bad_mapping() {
    let (s, c, _) = world();
    assert!(Config::for_pci(PciKey::new(PciId::new(1, 0x4438)), 4096).is_none());
    let mut cfg = *c.config();
    cfg.tcm_bytes = 5000;
    assert!(Controller::new(s.mmio(), s.mmio(), cfg).is_err());
    assert_eq!(s.records().len(), 0);
}

#[test]
fn plain_image_and_short_rolling_window() {
    let (s, mut c, p) = world_with(ModelConfig {
        chip: 0x4394,
        revision: 6,
        secure: false,
        tcm_bytes: 4096,
        ..ModelConfig::default()
    });
    s.run(c.prepare(&s, &p)).unwrap();
    let mut input = image();
    let mut bytes = vec![0x22; 4101];
    bytes[4096] = 0x88;
    input.image = brcmfmac::Image {
        firmware: &bytes,
        signature: None,
    };
    s.run(c.boot(&s, &p, &input)).unwrap();
    assert_eq!(c.shared().unwrap().max_rx(), 128);
    s.with_device(|m, _| {
        assert_eq!(m.regulators(), []);
        assert_eq!(m.word(0), 0x2222_2222);
        assert_eq!(m.word(RAM_BASE + 4096), 0x2222_2288);
    });
}

#[test]
fn signature_required_before_any_download() {
    let (s, mut c, p) = world();
    s.run(c.prepare(&s, &p)).unwrap();
    let mut input = image();
    input.image.signature = None;
    let before = s.records().len();
    assert_eq!(s.run(c.boot(&s, &p, &input)), Err(Invalid::Firmware.into()));
    assert_eq!(before, s.records().len());
    assert_eq!(c.state(), State::Halted);
    s.run(c.boot(&s, &p, &image())).unwrap();
}

#[test]
fn reset_and_boot_failures_are_bounded() {
    for (fault, wait) in [
        (Inject::Domain, Wait::Domain),
        (Inject::Clock, Wait::Clock),
        (Inject::Reset, Wait::Reset),
        (Inject::Boot, Wait::Firmware),
    ] {
        let (s, mut c, p) = world();
        s.with_device(|m, _| m.inject(fault));
        let err = s
            .run_within(ms(1), async {
                c.prepare(&s, &p).await?;
                c.boot(&s, &p, &image()).await
            })
            .expect("bounded")
            .unwrap_err();
        assert!(
            matches!(err,Error::Timeout{waiting_for,..} if waiting_for==wait),
            "{fault:?} {err:?}"
        );
        s.with_device(|m, _| m.inject(Inject::None));
        s.run(c.stop(&s, &p)).unwrap();
        s.run(c.prepare(&s, &p)).unwrap();
        s.run(c.boot(&s, &p, &image())).unwrap();
    }
}

#[test]
fn detect_readback_and_corruption() {
    for fault in [
        Inject::Window,
        Inject::Download,
        Inject::Pointer,
        Inject::Trap,
        Inject::Rings,
    ] {
        let (s, mut c, p) = world();
        s.with_device(|m, _| m.inject(fault));
        let err = s
            .run_within(ms(1), async {
                c.prepare(&s, &p).await?;
                c.boot(&s, &p, &image()).await?;
                c.shared()
            })
            .expect("bounded")
            .unwrap_err();
        match fault {
            Inject::Trap => assert_eq!(err, Fault::Halt.into()),
            Inject::Window => assert!(matches!(err, Error::Device(Fault::Config { .. }))),
            Inject::Download => assert_eq!(err, Fault::Download { address: RAM_BASE }.into()),
            _ => assert!(matches!(err, Error::Device(Fault::Shared { .. }))),
        }
    }
}

#[test]
fn bad_directory_and_incompatible_cores() {
    let (s, mut c, p) = world();
    s.with_device(|m, _| m.erom(4, 0x1500_01c0));
    assert_eq!(s.run(c.prepare(&s, &p)), Err(Fault::Directory.into()));
    let (s, mut c, p) = world_with(ModelConfig {
        pcie: 62,
        ..ModelConfig::default()
    });
    assert_eq!(s.run(c.prepare(&s, &p)), Err(Unsupported::Core.into()));
}
#[test]
fn signed_failure_diagnostics_cross_apertures_then_reset() {
    let (s, mut c, p) = world_with(ModelConfig {
        tcm_bytes: 4096,
        ..ModelConfig::default()
    });
    s.run(c.prepare(&s, &p)).unwrap();
    let mut input = image();
    input.nvram = &[0; 3884];
    let addr = input.layout(true).unwrap().signed.unwrap().status();
    assert_eq!(addr & 4095, 4092);
    let (status, stage) = (-4101, 17);
    s.with_device(|m, _| m.inject(Inject::Verification { status, stage }));
    assert_eq!(
        s.run(c.boot(&s, &p, &input)),
        Err(Fault::Verification { status, stage }.into())
    );
    assert_eq!(c.state(), State::Failed);
    let report = c.verification().unwrap();
    assert_eq!((report.status, report.stage), (status, stage));
    assert_eq!(report.failures, 0);
    assert!(report.rejected());
    assert_eq!(p.read32(reg::BAR1_WIN), c.window());
    assert_eq!(c.shared(), Err(Invalid::State.into()));
    s.run(c.stop(&s, &p)).unwrap();
    assert_eq!(c.verification(), None);
}

#[test]
fn incomplete_rom_status_never_authorizes_start() {
    for status in [0, -4096, -4102, -5119] {
        let (s, mut c, p) = world();
        s.run(c.prepare(&s, &p)).unwrap();
        s.with_device(|m, _| m.inject(Inject::Verification { status, stage: 1 }));
        assert!(matches!(
            s.run(c.boot(&s, &p, &image())),
            Err(Error::Timeout {
                waiting_for: Wait::Firmware,
                ..
            })
        ));
        assert_eq!(c.verification().unwrap().status, status);
        assert_eq!(c.state(), State::Failed);
    }
}
