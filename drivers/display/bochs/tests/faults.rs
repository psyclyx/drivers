//! Fault scenarios: a vanished device, a wrong interface version, VRAM that
//! disagrees with the BAR, a wedged device, scanouts outside VRAM.

#![allow(
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::assert_is_empty
)]

mod common;

use bochs::{Error, Invalid, Unsupported};
use bochs_model::{Fault, ModelConfig};
use common::*;
use hw::Level;

#[test]
fn vanished_device_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.identify(&sim), Err(Error::Gone));
    assert!(ctrl.info().is_none());
}

#[test]
fn wrong_interface_id_is_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::Id(0x1234)));
    assert_eq!(
        ctrl.identify(&sim),
        Err(Error::Unsupported(Unsupported::IdMismatch(0x1234)))
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s == "ID mismatch (0x1234)")
    );
    // Any 0xB0Cx is accepted, as Linux masks with 0xfff0.
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::Id(0xb0c0)));
    assert_eq!(ctrl.identify(&sim).unwrap().id, 0xb0c0);
}

#[test]
fn vram_smaller_than_the_bar_wins() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    // 8 MiB reported behind a 16 MiB BAR.
    sim.with_device(|m, _| m.inject(Fault::Memory64k(128)));
    let info = ctrl.identify(&sim).unwrap();
    assert_eq!((info.vram, info.fb_size), (8 << 20, 8 << 20));
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s.starts_with("size mismatch"))
    );
    // And modes are judged against it.
    assert_eq!(ctrl.mode_valid(4096, 1024), Ok(bochs::ModeStatus::Mem));
}

#[test]
fn bar_smaller_than_vram_wins() {
    let cfg = ModelConfig::default();
    let c = config_for(&cfg).with_bars(4 << 20, MMIO_BAR);
    let (sim, mut ctrl) = world_with(cfg, c);
    assert_eq!(ctrl.identify(&sim).unwrap().fb_size, 4 << 20);
}

#[test]
fn wedged_device_is_visible_in_the_readback() {
    // Linux cannot tell; the readback can.
    let (sim, mut ctrl) = world(ModelConfig::default());
    ctrl.identify(&sim).unwrap();
    sim.with_device(|m, _| m.inject(Fault::IgnoreWrites));
    ctrl.set_mode(640, 480).unwrap();
    let st = ctrl.read_state();
    assert!(!st.enable.is_set(bochs::regs::Enable::ENABLED));
    assert_eq!(st.xres, 0);
}

#[test]
fn scanouts_must_fit_vram() {
    let (sim, mut ctrl) = world(ModelConfig {
        vram: 4 << 20,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 1024, 768);
    let l = *ctrl.layout().unwrap();
    assert_eq!(l.pages(), 1);
    assert!(matches!(
        ctrl.flip(1),
        Err(Error::Invalid(Invalid::OutOfVram { .. }))
    ));
    sim.clear_trace();
    assert_eq!(
        ctrl.set_base(0, 0, 4100, 0),
        Err(Error::Invalid(Invalid::Pan {
            stride: 4100,
            addr: 0
        }))
    );
    assert!(sim.trace().is_empty(), "nothing written for a refused pan");
}

/// Identify, set a mode, select the format, unblank and flip; the
/// register-access count when `set_mode` returned is stored in `after_mode`.
fn bring_up_steps<T: bochs::Transport>(
    sim: &S,
    mut ctrl: bochs::Controller<T>,
    accesses: impl Fn() -> u64,
    after_mode: &mut u64,
) -> Result<(), Error> {
    ctrl.identify(sim)?;
    ctrl.set_mode(640, 480)?;
    *after_mode = accesses();
    ctrl.set_format(fb::fourcc::DRM_FORMAT_XRGB8888)?;
    ctrl.blank(false);
    ctrl.flip(1)?;
    Ok(())
}

/// [`bring_up_steps`] over a register block (MMIO BAR or I/O ports) that
/// leaves the bus after `gone_after` accesses: the access count when
/// `set_mode` returned, the total, and the result.
fn bring_up_over_faulty(cfg: &ModelConfig, gone_after: u64) -> (u64, u64, Result<(), Error>) {
    use probe::fault::{Faulty, GoneAfter};
    let sim = S::new(bochs_model::BochsModel::new(cfg.clone()), sim::DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        GoneAfter {
            accesses: gone_after,
        },
    );
    let mut after_mode = 0;
    let n = || regs.accesses();
    let r = if cfg.interface == bochs_model::Interface::Mmio {
        bochs::Controller::new(bochs::MmioTransport::new(&regs), config_for(cfg))
            .and_then(|c| bring_up_steps(&sim, c, n, &mut after_mode))
    } else {
        bochs::Controller::new(bochs::PortTransport::new(&regs), config_for(cfg))
            .and_then(|c| bring_up_steps(&sim, c, n, &mut after_mode))
    };
    (after_mode, regs.accesses(), r)
}

/// Surprise removal at every register access up to and including
/// `set_mode`, over the MMIO BAR, `bochs-display` and the I/O ports:
/// `Gone`, never a mode reported as set on a device that is not there.
/// After `set_mode` the steps only write (byte order, attribute index, pan
/// offsets: Linux reads nothing back there either), so they may return
/// `Ok`; none panics.
#[test]
fn gone_after_every_access_is_reported_as_gone() {
    for cfg in [
        ModelConfig::default(),
        ModelConfig::bochs_display(),
        ModelConfig::vga_ports(),
    ] {
        let (mode, total, r) = bring_up_over_faulty(&cfg, u64::MAX);
        assert_eq!(r, Ok(()), "{cfg:?}");
        let wrong: Vec<_> = (0..total)
            .filter_map(|k| {
                let (_, _, r) = bring_up_over_faulty(&cfg, k);
                let ok = match r {
                    Err(e) => e.kind() == hw::error::Kind::Gone,
                    Ok(()) => k >= mode,
                };
                (!ok).then_some((k, r))
            })
            .collect();
        assert!(
            wrong.is_empty(),
            "{:?}: {total} accesses ({mode} through set_mode), not Gone: {wrong:?}",
            cfg.interface
        );
    }
}
