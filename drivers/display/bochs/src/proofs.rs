//! Kani bounded proofs for the pure arithmetic of mode setting and
//! panning, the register layout and the PCI table.

#![allow(dead_code)]

use hw::{PciId, PciKey};

use crate::mode::{self, Layout, ModeStatus};
use crate::quirks::{BochsType, board_for};
use crate::regs::{PCI_VGA_QEXT_OFFSET, VBE_DISPI_INDEX_NB, dispi_offset, vga_offset};

/// A mode `mode_valid` accepts gets a layout whose visible lines fit in
/// the virtual height, and the virtual height in VRAM: for a fixed width
/// (so the divisor is a constant the solver can handle), any height and
/// any VRAM size up to 4 GiB. Every width is covered by the exhaustive
/// unit test `mode::tests::every_width_at_its_memory_boundary`.
fn layout_fits(w: u16) {
    let h: u16 = kani::any();
    let fb: u64 = kani::any();
    kani::assume(fb <= 1 << 32);
    if mode::mode_valid(w.into(), h.into(), fb) == ModeStatus::Ok {
        let l = Layout::new(w, h, fb);
        assert_eq!(l.stride, u32::from(w) * 4);
        assert!(l.yres <= l.yres_virtual);
        assert!(u64::from(l.yres_virtual) * u64::from(l.stride) <= fb);
        assert!(l.pages() >= 1);
    }
}

#[kani::proof]
fn layout_fits_1024() {
    layout_fits(1024);
}

#[kani::proof]
fn layout_fits_1920() {
    layout_fits(1920);
}

#[kani::proof]
fn layout_fits_8192() {
    layout_fits(8192);
}

/// `pan` inverts: the registers it returns address exactly the byte the
/// caller asked for, `X_OFFSET` stays inside one line, and the virtual
/// width is the stride in pixels. Per common stride (a constant divisor);
/// the model proptest `pans_land_where_computed` covers arbitrary strides.
fn pan_inverts(stride: u32) {
    let x: u32 = kani::any();
    let y: u32 = kani::any();
    let addr: u64 = kani::any();
    kani::assume(x < 1 << 14 && y < 1 << 16 && addr < 1 << 32);
    if let Some(p) = mode::pan(x, y, stride, addr, 32) {
        let s = u64::from(stride);
        assert_eq!(
            u64::from(p.y_offset) * s + u64::from(p.x_offset) * 4,
            addr + u64::from(y) * s + u64::from(x) * 4
        );
        assert!(u64::from(p.x_offset) * 4 < s);
        assert_eq!(u64::from(p.virt_width) * 4, s);
        assert_eq!(p.virt_width % 8, 0);
    }
}

#[kani::proof]
fn pan_inverts_4096() {
    pan_inverts(4096);
}

#[kani::proof]
fn pan_inverts_7680() {
    pan_inverts(7680);
}

#[kani::proof]
fn pan_inverts_32768() {
    pan_inverts(32768);
}

/// Every DISPI index lands in the DISPI window, below the extensions;
/// every VGA port in range lands in the VGA window and no other does.
#[kani::proof]
fn register_windows() {
    let i: u16 = kani::any();
    kani::assume(i < VBE_DISPI_INDEX_NB);
    let o = dispi_offset(i);
    assert!((0x500..PCI_VGA_QEXT_OFFSET).contains(&o) && o % 2 == 0);
    let port: u16 = kani::any();
    match vga_offset(port) {
        Some(o) => assert!((0x3c0..=0x3df).contains(&port) && (0x400..0x420).contains(&o)),
        None => assert!(!(0x3c0..=0x3df).contains(&port)),
    }
}

/// `bochs_pci_tbl`: `1234:1111` always binds (QEMU's subsystem as
/// `QemuStdvga`, any other as `Unknown`), `4321:1111` binds as Simics,
/// nothing else binds.
#[kani::proof]
fn pci_table() {
    let id = PciId::new(kani::any(), kani::any());
    let sub = PciId::new(kani::any(), kani::any());
    match board_for(PciKey::new(id).with_subsystem(sub)) {
        Some(BochsType::QemuStdvga) => {
            assert!(id == PciId::new(0x1234, 0x1111) && sub == PciId::new(0x1af4, 0x1100));
        }
        Some(BochsType::Unknown) => {
            assert!(id == PciId::new(0x1234, 0x1111) && sub != PciId::new(0x1af4, 0x1100));
        }
        Some(BochsType::Simics) => assert_eq!(id, PciId::new(0x4321, 0x1111)),
        None => assert!(id.device != 0x1111 || (id.vendor != 0x1234 && id.vendor != 0x4321)),
    }
}
