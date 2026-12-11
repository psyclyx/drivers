//! Bring-up scenarios against the model: attach, probe, mode set in
//! Linux's register order, format, blanking, EDID, drawing through
//! `fb` and reading the scanout back, page flips, both interfaces.

#![allow(
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::assert_is_empty
)]

mod common;

use bochs::regs::{
    PCI_VGA_QEXT_OFFSET, VBE_DISPI_INDEX_BANK, VBE_DISPI_INDEX_BPP, VBE_DISPI_INDEX_ENABLE,
    VBE_DISPI_INDEX_VIRT_HEIGHT, VBE_DISPI_INDEX_VIRT_WIDTH, VBE_DISPI_INDEX_X_OFFSET,
    VBE_DISPI_INDEX_XRES, VBE_DISPI_INDEX_Y_OFFSET, VBE_DISPI_INDEX_YRES, dispi_offset,
};
use bochs::{BochsType, ByteOrder, Config, Error, Invalid, ModeStatus, Unsupported};
use bochs_model::ModelConfig;
use common::*;
use fb::fourcc::{DRM_FORMAT_BGRX8888, DRM_FORMAT_RGB565, DRM_FORMAT_XRGB8888};
use fb::{Edid, Rect, Rgb, Rop};
use hw::PciKey;
use sim::Access;
use sim::pci::ConfigBytes;

#[test]
fn attach_touches_nothing() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert!(sim.trace().is_empty());
    assert!(ctrl.info().is_none());
    assert!(ctrl.layout().is_none());
}

#[test]
fn attach_rejects_a_missing_framebuffer_bar() {
    let cfg = ModelConfig::default();
    let c = config_for(&cfg).with_bars(0, MMIO_BAR);
    let sim = sim::Sim::new(bochs_model::BochsModel::new(cfg), sim::BusAddr(0));
    assert!(matches!(
        bochs::Controller::new(bochs::MmioTransport::new(sim.mmio()), c),
        Err(Error::Unsupported(Unsupported::NoFramebuffer))
    ));
}

#[test]
fn pci_table_binds_like_linux() {
    let pci = ConfigBytes::new()
        .with_id(QEMU_ID)
        .with_subsystem(QEMU_SUB)
        .with_revision(2)
        .with_class(0x03_00_00);
    let c = Config::for_pci(PciKey::read_from(&pci), 16 << 20, 0x1000).unwrap();
    assert_eq!(c.kind, BochsType::QemuStdvga);
    assert_eq!((c.revision, c.vram_bar, c.mmio_bar), (2, 16 << 20, 0x1000));
    assert_eq!(c.default_mode, (1024, 768));
    let other = ConfigBytes::new()
        .with_id(QEMU_ID)
        .with_subsystem(bochs::PciId::new(0x15ad, 1));
    assert_eq!(
        Config::for_pci(PciKey::read_from(&other), 1, 1)
            .unwrap()
            .kind,
        BochsType::Unknown
    );
    let virtio_gpu = ConfigBytes::new().with_id(bochs::PciId::new(0x1af4, 0x1050));
    assert!(Config::for_pci(PciKey::read_from(&virtio_gpu), 1, 1).is_none());
}

#[test]
fn probe_reads_id_memory_and_extensions() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let info = ctrl.identify(&sim).unwrap();
    assert_eq!(info.id, 0xb0c5);
    assert_eq!(info.vram, 16 << 20);
    assert_eq!(info.fb_size, 16 << 20);
    assert_eq!(info.qext_size, 8);
    // Native (little-endian) byte order selected through the extension.
    let t = sim.trace();
    assert_eq!(
        writes(&t, PCI_VGA_QEXT_OFFSET + 4),
        [(sim::Width::W32, 0x1e1e_1e1e)]
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.starts_with("found bochs VGA"))
    );
    // The only writes are the byte order.
    assert_eq!(
        t.iter()
            .filter(|a| matches!(a, Access::Write { .. }))
            .count(),
        1
    );
}

#[test]
fn old_revision_has_no_extensions() {
    let cfg = ModelConfig::default();
    let c = config_for(&cfg);
    let (sim, mut ctrl) = world_with(cfg, Config { revision: 1, ..c });
    let info = ctrl.identify(&sim).unwrap();
    assert_eq!(info.qext_size, 0);
    assert!(
        sim.trace()
            .iter()
            .all(|a| !matches!(a, Access::Read { offset, .. } | Access::Write { offset, .. } if *offset >= PCI_VGA_QEXT_OFFSET))
    );
    // XRGB8888 is the device default; BGRX8888 cannot be had.
    ctrl.set_mode(640, 480).unwrap();
    ctrl.set_format(DRM_FORMAT_XRGB8888).unwrap();
    assert_eq!(
        ctrl.set_format(DRM_FORMAT_BGRX8888),
        Err(Error::Unsupported(Unsupported::ByteOrder))
    );
}

#[test]
fn set_mode_writes_in_linux_order() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    ctrl.identify(&sim).unwrap();
    sim.clear_trace();
    let l = ctrl.set_mode(800, 600).unwrap();
    assert_eq!((l.xres, l.yres, l.bpp, l.stride), (800, 600, 32, 3200));
    assert_eq!(u32::from(l.yres_virtual), (16 << 20) / 3200);
    let order: Vec<(usize, u64)> = sim
        .trace()
        .iter()
        .filter_map(|a| match a {
            Access::Write { offset, value, .. } => Some((*offset, *value)),
            _ => None,
        })
        .collect();
    let d = dispi_offset;
    assert_eq!(
        order,
        [
            (d(VBE_DISPI_INDEX_ENABLE), 0),
            (d(VBE_DISPI_INDEX_BPP), 32),
            (d(VBE_DISPI_INDEX_XRES), 800),
            (d(VBE_DISPI_INDEX_YRES), 600),
            (d(VBE_DISPI_INDEX_BANK), 0),
            (d(VBE_DISPI_INDEX_VIRT_WIDTH), 800),
            (d(VBE_DISPI_INDEX_VIRT_HEIGHT), u64::from(l.yres_virtual)),
            (d(VBE_DISPI_INDEX_X_OFFSET), 0),
            (d(VBE_DISPI_INDEX_Y_OFFSET), 0),
            (d(VBE_DISPI_INDEX_ENABLE), 0x41),
        ]
    );
    let st = ctrl.read_state();
    assert_eq!(
        (st.xres, st.yres, st.bpp, st.virt_width),
        (800, 600, 32, 800)
    );
    assert_eq!(st.virt_height, l.yres_virtual);
    sim.with_device(|m, _| {
        assert!(m.enabled());
        assert_eq!(m.stats().clears, 1);
        let f = m.scanout().unwrap();
        assert_eq!((f.width, f.height), (800, 600));
    });
}

#[test]
fn invalid_modes_are_refused_without_writes() {
    let (sim, mut ctrl) = world(ModelConfig {
        vram: 4 << 20,
        ..ModelConfig::default()
    });
    assert_eq!(
        ctrl.set_mode(640, 480),
        Err(Error::Invalid(Invalid::NotIdentified))
    );
    ctrl.identify(&sim).unwrap();
    sim.clear_trace();
    for (w, h, s) in [
        (1366, 768, ModeStatus::BadWidth),
        (2048, 1024, ModeStatus::Mem),
        (8200, 8, ModeStatus::BadSize),
    ] {
        assert_eq!(ctrl.mode_valid(w.into(), h.into()), Ok(s));
        assert_eq!(
            ctrl.set_mode(w, h),
            Err(Error::Invalid(Invalid::Mode {
                width: w.into(),
                height: h.into(),
                status: s
            }))
        );
    }
    assert!(sim.trace().is_empty());
}

#[test]
fn edid_and_preferred_mode() {
    let (sim, mut ctrl) = world(ModelConfig {
        edid: Some((1280, 800)),
        ..ModelConfig::default()
    });
    ctrl.identify(&sim).unwrap();
    let mut buf = [0u8; 1024];
    let n = ctrl.read_edid(&mut buf).unwrap();
    assert_eq!(n, 256, "base block and one extension");
    assert_eq!(
        &buf[..n],
        sim.with_device(|m, _| m.edid().to_vec()).as_slice()
    );
    let e = Edid::new(&buf[..128]).unwrap();
    assert_eq!(e.monitor_name().unwrap().as_str(), Some("QEMU Monitor"));
    let m = e.preferred_mode().unwrap();
    assert_eq!((m.hdisplay, m.vdisplay, m.vrefresh()), (1280, 800, 60));
    assert_eq!(ctrl.preferred_mode(), (1280, 800));
    // A short buffer gets the base block only.
    let mut one = [0u8; 200];
    assert_eq!(ctrl.read_edid(&mut one), Some(128));
    assert_eq!(ctrl.read_edid(&mut [0u8; 64]), None);
}

#[test]
fn no_edid_falls_back_to_defx_defy() {
    let (sim, mut ctrl) = world(ModelConfig {
        edid: None,
        ..ModelConfig::default()
    });
    ctrl.identify(&sim).unwrap();
    assert_eq!(ctrl.read_edid(&mut [0u8; 128]), None);
    assert_eq!(ctrl.preferred_mode(), (1024, 768));
    // An EDID mode the device cannot show also falls back.
    let (sim, mut ctrl) = world(ModelConfig {
        edid: Some((1366, 768)),
        ..ModelConfig::default()
    });
    ctrl.identify(&sim).unwrap();
    assert_eq!(ctrl.preferred_mode(), (1024, 768));
}

#[test]
fn draw_a_test_pattern_and_read_the_scanout() {
    let (sim, mut ctrl) = world(ModelConfig::bochs_display());
    bring_up(&sim, &mut ctrl, 640, 480);
    let bars = [
        Rgb::new(255, 255, 255),
        Rgb::new(255, 255, 0),
        Rgb::new(0, 255, 255),
        Rgb::new(0, 255, 0),
        Rgb::new(255, 0, 255),
        Rgb::new(255, 0, 0),
        Rgb::new(0, 0, 255),
        Rgb::new(0, 0, 0),
    ];
    with_scanout(&sim, &ctrl, |s| {
        for (i, c) in bars.iter().enumerate() {
            let px = c.pack(s.geometry().format()).unwrap();
            s.fill(Rect::new(i as i32 * 80, 0, 80, 480), px, Rop::Copy);
        }
    });
    let f = sim.with_device(|m, _| m.scanout().unwrap());
    for (i, c) in bars.iter().enumerate() {
        assert_eq!(f.pixels[i * 80 + 40], c.to_xrgb8888(), "bar {i}");
        assert_eq!(f.pixels[479 * 640 + i * 80], c.to_xrgb8888(), "bar {i}");
    }
}

#[test]
fn bgrx_scanout_through_the_byte_order_register() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 640, 480);
    ctrl.set_format(DRM_FORMAT_BGRX8888).unwrap();
    assert_eq!(ctrl.byte_order(), ByteOrder::Big);
    assert!(sim.with_device(|m, _| m.big_endian()));
    assert_eq!(
        ctrl.scanout_geometry().unwrap().format(),
        fb::Format::Bgrx8888
    );
    with_scanout(&sim, &ctrl, |s| {
        let px = Rgb::new(0x12, 0x34, 0x56)
            .pack(s.geometry().format())
            .unwrap();
        s.clear(px);
    });
    let f = sim.with_device(|m, _| m.scanout().unwrap());
    assert!(f.pixels.iter().all(|&p| p == 0x0012_3456));
    assert_eq!(
        ctrl.set_format(DRM_FORMAT_RGB565),
        Err(Error::Unsupported(Unsupported::Format(DRM_FORMAT_RGB565)))
    );
}

#[test]
fn page_flip_moves_the_scanout() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 640, 480);
    let l = *ctrl.layout().unwrap();
    assert!(l.pages() >= 2);
    // Page 1 starts 480 lines down; paint each page its own colour.
    sim.with_device(|m, _| {
        let page = l.page_offset(1) as usize;
        let v = m.vram_mut();
        v[..page]
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .for_each(|p| *p = 0x00aa_0000u32.to_le_bytes());
        v[page..2 * page]
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .for_each(|p| *p = 0x0000_00bbu32.to_le_bytes());
    });
    let p = ctrl.flip(1).unwrap();
    assert_eq!((p.virt_width, p.x_offset, p.y_offset), (640, 0, 480));
    let f = sim.with_device(|m, _| m.scanout().unwrap());
    assert!(f.pixels.iter().all(|&px| px == 0xbb));
    ctrl.flip(0).unwrap();
    let f = sim.with_device(|m, _| m.scanout().unwrap());
    assert!(f.pixels.iter().all(|&px| px == 0x00aa_0000));
    // Panning a plane at (8, 3).
    let p = ctrl.set_base(8, 3, l.stride, 0).unwrap();
    assert_eq!((p.x_offset, p.y_offset), (8, 3));
    assert_eq!(
        sim.with_device(|m, _| m.scanout_base()),
        (3 * 2560 + 32, 2560)
    );
}

#[test]
fn blanking_drives_the_attribute_controller() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 640, 480);
    assert!(!sim.with_device(|m, _| m.blanked()));
    ctrl.blank(true);
    assert!(sim.with_device(|m, _| m.blanked()));
    ctrl.blank(false);
    assert!(!sim.with_device(|m, _| m.blanked()));
    // bochs-display has no VGA: the writes go nowhere and nothing blanks.
    let (sim, mut ctrl) = world(ModelConfig::bochs_display());
    bring_up(&sim, &mut ctrl, 640, 480);
    ctrl.blank(true);
    assert!(!sim.with_device(|m, _| m.blanked()));
}

#[test]
fn legacy_io_ports_drive_the_same_device() {
    let (sim, mut ctrl) = port_world(ModelConfig::vga_ports());
    let info = ctrl.identify(&sim).unwrap();
    assert_eq!((info.id, info.qext_size), (0xb0c5, 0));
    sim.clear_trace();
    ctrl.set_mode(1024, 768).unwrap();
    // Every DISPI write is an index write to 0x1ce then the value to 0x1cf;
    // the read-back of ENABLE selects the index once more.
    let t = sim.trace();
    assert_eq!(count_writes(&t, 0x1ce), 11);
    assert_eq!(count_writes(&t, 0x1cf), 10);
    assert_eq!(writes(&t, 0x1cf).last(), Some(&(sim::Width::W16, 0x41)));
    ctrl.set_format(DRM_FORMAT_XRGB8888).unwrap();
    assert!(ctrl.set_format(DRM_FORMAT_BGRX8888).is_err());
    assert_eq!(ctrl.read_edid(&mut [0u8; 256]), None);
    assert_eq!(ctrl.preferred_mode(), (1024, 768));
    ctrl.blank(true);
    assert!(sim.with_device(|m, _| m.blanked()));
    ctrl.blank(false);
    with_scanout(&sim, &ctrl, |s| s.clear(0x0001_0203));
    let f = sim.with_device(|m, _| m.scanout().unwrap());
    assert_eq!((f.width, f.height), (1024, 768));
    assert!(f.pixels.iter().all(|&p| p == 0x0001_0203));
}

#[test]
fn disable_returns_to_vga() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 640, 480);
    ctrl.disable();
    assert!(!sim.with_device(|m, _| m.enabled()));
    assert!(ctrl.layout().is_none());
    assert_eq!(ctrl.flip(0), Err(Error::Invalid(Invalid::NoMode)));
}
