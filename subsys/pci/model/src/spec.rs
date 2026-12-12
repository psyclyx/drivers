//! What one function looks like: a builder for its configuration space
//! image and, beside every byte, which bits software may write
//! (`wmask`) and which are write-one-to-clear (`w1c`), the way QEMU's
//! `PCIDevice` describes a function. BAR sizing, bridge windows and bus
//! numbers then behave by construction: a sizing write keeps only the
//! writable bits.
//!
//! Register offsets come from the driver's `regs` (the spec's names);
//! the behaviour is written here independently.

use hw::PciId;
use pci::regs::{
    PCI_BRIDGE_CONTROL, PCI_CACHE_LINE_SIZE, PCI_CFG_SPACE_EXP_SIZE, PCI_COMMAND, PCI_EXP_DEVCTL,
    PCI_EXP_DEVCTL2, PCI_EXP_DEVSTA, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL2, PCI_EXP_LNKSTA,
    PCI_EXP_RTCTL, PCI_EXP_RTSTA, PCI_EXP_SLTCTL, PCI_EXP_SLTSTA, PCI_HEADER_TYPE,
    PCI_INTERRUPT_LINE, PCI_INTERRUPT_PIN, PCI_IO_BASE, PCI_IO_BASE_UPPER16, PCI_LATENCY_TIMER,
    PCI_MEMORY_BASE, PCI_PREF_BASE_UPPER32, PCI_PREF_MEMORY_BASE, PCI_PRIMARY_BUS, PCI_ROM_ADDRESS,
    PCI_ROM_ADDRESS1, PCI_SEC_STATUS, PCI_STATUS,
};
use pci::wire::bar::BarKind;
use pci::wire::pcie::PortType;

/// Bytes of configuration space a model function has.
pub const SPACE: usize = PCI_CFG_SPACE_EXP_SIZE as usize;

/// Which capabilities a function has and where (filled by the builder).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CapMap {
    /// PCI power management.
    pub pm: Option<u16>,
    /// MSI.
    pub msi: Option<u16>,
    /// MSI-X.
    pub msix: Option<u16>,
    /// PCI Express.
    pub exp: Option<u16>,
    /// Advanced Features.
    pub af: Option<u16>,
    /// AER.
    pub aer: Option<u16>,
    /// DPC.
    pub dpc: Option<u16>,
    /// L1 PM Substates.
    pub l1ss: Option<u16>,
    /// PTM.
    pub ptm: Option<u16>,
    /// ACS.
    pub acs: Option<u16>,
    /// ARI.
    pub ari: Option<u16>,
    /// SR-IOV.
    pub sriov: Option<u16>,
}

/// A function under construction (and, once added, its reset image).
#[derive(Debug, Clone)]
pub struct Spec {
    pub(crate) image: Vec<u8>,
    pub(crate) wmask: Vec<u8>,
    pub(crate) w1c: Vec<u8>,
    pub(crate) caps: CapMap,
    pub(crate) bridge: bool,
    pub(crate) port_type: Option<PortType>,
    next_std: u16,
    last_std: Option<u16>,
    next_ext: u16,
    last_ext: Option<u16>,
    /// SR-IOV: (first VF offset, VF stride).
    pub(crate) vf_routing: (u16, u16),
    /// A vendor register and bit that, while set, make the class code
    /// (bytes 0x09..=0x0b) writable.
    pub(crate) class_unlock: Option<(u16, u8)>,
}

impl Spec {
    fn blank(id: PciId, class: u32, header_type: u8) -> Self {
        let mut s = Self {
            image: vec![0; SPACE],
            wmask: vec![0; SPACE],
            w1c: vec![0; SPACE],
            caps: CapMap::default(),
            bridge: header_type == 1,
            port_type: None,
            next_std: 0x40,
            last_std: None,
            next_ext: 0x100,
            last_ext: None,
            vf_routing: (0, 0),
            class_unlock: None,
        };
        s.set16(0, id.vendor);
        s.set16(2, id.device);
        s.set32(8, class << 8);
        s.image[usize::from(PCI_HEADER_TYPE)] = header_type;
        s.mask16(PCI_COMMAND, 0x0547);
        s.w1c16(PCI_STATUS, 0xf900);
        s.wmask[usize::from(PCI_CACHE_LINE_SIZE)] = 0xff;
        s.wmask[usize::from(PCI_LATENCY_TIMER)] = 0xff;
        s.wmask[usize::from(PCI_INTERRUPT_LINE)] = 0xff;
        s
    }

    /// A type 0 function: an endpoint with id `id` and 24-bit class code.
    #[must_use]
    pub fn endpoint(id: PciId, class: u32) -> Self {
        Self::blank(id, class, 0)
    }

    /// A PCI-to-PCI bridge (type 1 header) with a 32-bit I/O window, a
    /// memory window and a 64-bit prefetchable window, all closed.
    #[must_use]
    pub fn bridge(id: PciId) -> Self {
        let mut s = Self::blank(id, 0x06_0400, 1);
        // Bus numbers and secondary latency.
        s.mask32(PCI_PRIMARY_BUS, 0xffff_ffff);
        // I/O: 32-bit decode (type nibble 1, read-only), base > limit.
        s.image[usize::from(PCI_IO_BASE)] = 0xf1;
        s.image[usize::from(PCI_IO_BASE) + 1] = 0x01;
        s.wmask[usize::from(PCI_IO_BASE)] = 0xf0;
        s.wmask[usize::from(PCI_IO_BASE) + 1] = 0xf0;
        s.w1c16(PCI_SEC_STATUS, 0xf900);
        s.mask32(PCI_IO_BASE_UPPER16, 0xffff_ffff);
        s.set32(PCI_MEMORY_BASE, 0x0000_fff0);
        s.mask32(PCI_MEMORY_BASE, 0xfff0_fff0);
        s.set32(PCI_PREF_MEMORY_BASE, 0x0001_fff1);
        s.mask32(PCI_PREF_MEMORY_BASE, 0xfff0_fff0);
        s.mask32(PCI_PREF_BASE_UPPER32, 0xffff_ffff);
        s.mask32(PCI_PREF_BASE_UPPER32 + 4, 0xffff_ffff);
        s.mask16(PCI_BRIDGE_CONTROL, 0x0fff);
        s
    }

    /// Without an I/O window (the base/limit registers read zero).
    #[must_use]
    pub fn without_io_window(mut self) -> Self {
        for o in [PCI_IO_BASE, PCI_IO_BASE + 1] {
            self.image[usize::from(o)] = 0;
            self.wmask[usize::from(o)] = 0;
        }
        self.mask32(PCI_IO_BASE_UPPER16, 0);
        self
    }

    /// Bus numbers firmware left in a bridge.
    #[must_use]
    pub fn with_buses(mut self, primary: u8, secondary: u8, subordinate: u8) -> Self {
        let p = usize::from(PCI_PRIMARY_BUS);
        self.image[p] = primary;
        self.image[p + 1] = secondary;
        self.image[p + 2] = subordinate;
        self
    }

    /// The multi-function bit.
    #[must_use]
    pub fn multifunction(mut self) -> Self {
        self.image[usize::from(PCI_HEADER_TYPE)] |= 0x80;
        self
    }

    /// `PCI_INTERRUPT_PIN`.
    #[must_use]
    pub fn interrupt_pin(mut self, pin: u8) -> Self {
        self.image[usize::from(PCI_INTERRUPT_PIN)] = pin;
        self
    }

    /// `PCI_REVISION_ID`.
    #[must_use]
    pub fn revision(mut self, rev: u8) -> Self {
        self.image[8] = rev;
        self
    }

    /// A device-specific dword at `off` (in the space below the
    /// capabilities, so build no capability over it) reading `value`,
    /// with `wmask` writable.
    #[must_use]
    pub fn vendor_reg(mut self, off: u16, value: u32, wmask: u32) -> Self {
        self.set32(off, value);
        self.mask32(off, wmask);
        self
    }

    /// The class code becomes writable while bit `bit` of the byte at
    /// `off` is set (AMD SB600/SB700 SATA: 0x40 bit 0). Makes that bit
    /// writable.
    #[must_use]
    pub fn class_unlock(mut self, off: u16, bit: u8) -> Self {
        self.wmask[usize::from(off)] |= 1 << bit;
        self.class_unlock = Some((off, bit));
        self
    }

    /// Subsystem ids (type 0).
    #[must_use]
    pub fn subsystem(mut self, id: PciId) -> Self {
        self.set16(0x2c, id.vendor);
        self.set16(0x2e, id.device);
        self
    }

    /// BAR `n` of `kind` decoding `size` bytes (a power of two). A 64-bit
    /// BAR also takes `n + 1`.
    #[must_use]
    pub fn bar(mut self, n: u16, kind: BarKind, size: u64) -> Self {
        assert!(size.is_power_of_two());
        let off = 0x10 + 4 * n;
        let low_bits: u32 = match kind {
            BarKind::Io => 1,
            BarKind::Mem32 { prefetch } => {
                if prefetch {
                    8
                } else {
                    0
                }
            }
            BarKind::Mem64 { prefetch } => 4 | if prefetch { 8 } else { 0 },
        };
        let addr_mask: u64 = if kind == BarKind::Io { !3 } else { !0xf };
        let m = !(size - 1) & addr_mask;
        self.set32(off, low_bits);
        self.mask32(off, m as u32);
        if kind.is_64() {
            self.mask32(off + 4, (m >> 32) as u32);
        }
        self
    }

    /// An expansion ROM of `size` bytes (`PCI_ROM_ADDRESS`, or
    /// `PCI_ROM_ADDRESS1` on a bridge).
    #[must_use]
    pub fn rom(mut self, size: u32) -> Self {
        assert!(size.is_power_of_two() && size >= 2048);
        let off = if self.bridge {
            PCI_ROM_ADDRESS1
        } else {
            PCI_ROM_ADDRESS
        };
        self.mask32(off, (!(size - 1) & 0xffff_f800) | 1);
        self
    }

    fn add_std(&mut self, id: u8, len: u16) -> u16 {
        let pos = self.next_std;
        assert!(usize::from(pos + len) <= 256, "capability list overflows");
        self.image[usize::from(pos)] = id;
        match self.last_std {
            None => self.image[0x34] = pos as u8,
            Some(prev) => self.image[usize::from(prev) + 1] = pos as u8,
        }
        self.image[usize::from(PCI_STATUS)] |= 0x10;
        self.last_std = Some(pos);
        self.next_std = (pos + len + 3) & !3;
        pos
    }

    fn add_ext(&mut self, id: u16, version: u8, len: u16) -> u16 {
        let pos = self.next_ext;
        assert!(
            usize::from(pos + len) <= SPACE,
            "extended capability list overflows"
        );
        self.set32(pos, u32::from(id) | (u32::from(version) << 16));
        if let Some(prev) = self.last_ext {
            let v = self.get32(prev) | (u32::from(pos) << 20);
            self.set32(prev, v);
        }
        self.last_ext = Some(pos);
        self.next_ext = (pos + len + 3) & !3;
        pos
    }

    /// PCI power management (`PCI_PM_PMC` = `pmc`): `PMCSR` state and
    /// `PME_En` writable, `PME_Status` RW1C.
    #[must_use]
    pub fn pm(mut self, pmc: u16) -> Self {
        let p = self.add_std(0x01, 8);
        self.set16(p + 2, pmc);
        self.mask16(p + 4, 0x0103);
        self.w1c16(p + 4, 0x8000);
        self.caps.pm = Some(p);
        self
    }

    /// MSI with `2^log2_vectors` vectors, 64-bit addresses, per-vector
    /// masking if `maskable`.
    #[must_use]
    pub fn msi(mut self, log2_vectors: u8, maskable: bool) -> Self {
        let p = self.add_std(0x05, if maskable { 24 } else { 14 });
        let flags = 0x0080 | (u16::from(log2_vectors & 7) << 1) | if maskable { 0x0100 } else { 0 };
        self.set16(p + 2, flags);
        self.mask16(p + 2, 0x0071);
        self.mask32(p + 4, 0xffff_fffc);
        self.mask32(p + 8, 0xffff_ffff);
        self.mask16(p + 12, 0xffff);
        if maskable {
            let n = 1u32 << log2_vectors.min(5);
            let m = if n >= 32 { u32::MAX } else { (1 << n) - 1 };
            self.mask32(p + 16, m);
        }
        self.caps.msi = Some(p);
        self
    }

    /// MSI-X with `table_size` entries, table and PBA in BAR `bir` at the
    /// given offsets.
    #[must_use]
    pub fn msix(mut self, table_size: u16, bir: u8, table: u32, pba: u32) -> Self {
        let p = self.add_std(0x11, 12);
        self.set16(p + 2, table_size - 1);
        self.mask16(p + 2, 0xc000);
        self.set32(p + 4, table | u32::from(bir));
        self.set32(p + 8, pba | u32::from(bir));
        self.caps.msix = Some(p);
        self
    }

    /// Advanced Features with FLR.
    #[must_use]
    pub fn af(mut self) -> Self {
        let p = self.add_std(0x13, 6);
        self.image[usize::from(p + 2)] = 6;
        self.image[usize::from(p + 3)] = 0x03; // TP | FLR
        self.wmask[usize::from(p + 4)] = 0x01;
        self.caps.af = Some(p);
        self
    }

    /// The PCI Express capability (version 2) of `port_type`, with
    /// `devcap`, `lnkcap` and, for a port with a slot, `sltcap`.
    #[must_use]
    pub fn pcie(
        mut self,
        port_type: PortType,
        devcap: u32,
        lnkcap: u32,
        sltcap: Option<u32>,
    ) -> Self {
        let p = self.add_std(0x10, 0x3c);
        let flags =
            0x0002 | (u16::from(port_type.code()) << 4) | if sltcap.is_some() { 0x0100 } else { 0 };
        self.set16(p + 2, flags);
        self.set32(p + 4, devcap);
        self.mask16(p + PCI_EXP_DEVCTL, 0xffff);
        self.set16(p + PCI_EXP_DEVCTL, 0x2810); // MRRS 512, ext tag, RO
        self.w1c16(p + PCI_EXP_DEVSTA, 0x000f);
        self.set32(p + 0x0c, lnkcap);
        self.mask16(p + PCI_EXP_LNKCTL, 0x0fdf); // RL (bit 5) reads 0
        self.w1c16(p + PCI_EXP_LNKSTA, 0xc000);
        if let Some(s) = sltcap {
            self.set32(p + 0x14, s);
            self.set16(p + PCI_EXP_SLTCTL, 0x03c0); // indicators off
            self.mask16(p + PCI_EXP_SLTCTL, 0x1fff);
            self.w1c16(p + PCI_EXP_SLTSTA, 0x011f);
        }
        if matches!(port_type, PortType::RootPort | PortType::RcEventCollector) {
            self.mask16(p + PCI_EXP_RTCTL, 0x001f);
            self.w1c32(p + PCI_EXP_RTSTA, 0x0001_0000);
        }
        // DEVCAP2: ARI forwarding on downstream ports, LTR.
        let devcap2 = 0x0000_0800
            | if port_type.is_downstream_port() {
                0x20
            } else {
                0
            };
        self.set32(p + 0x24, devcap2);
        self.mask16(p + PCI_EXP_DEVCTL2, 0xffff);
        self.set32(p + 0x2c, (lnkcap & 0xf) << 1 | 0x2); // LNKCAP2 SLS vector
        self.mask16(p + PCI_EXP_LNKCTL2, 0xffff);
        self.caps.exp = Some(p);
        self.port_type = Some(port_type);
        self
    }

    /// AER, with root registers for a root port.
    #[must_use]
    pub fn aer(mut self) -> Self {
        let p = self.add_ext(0x0001, 2, 0x48);
        self.w1c32(p + 0x04, 0xffff_ffff);
        self.mask32(p + 0x08, 0xffff_ffff);
        self.set32(p + 0x0c, 0x0006_2030);
        self.mask32(p + 0x0c, 0xffff_ffff);
        self.w1c32(p + 0x10, 0xffff_ffff);
        self.set32(p + 0x14, 0x0000_2000);
        self.mask32(p + 0x14, 0xffff_ffff);
        self.mask32(p + 0x18, 0x0000_0140);
        if matches!(
            self.port_type,
            Some(PortType::RootPort | PortType::RcEventCollector)
        ) {
            self.mask32(p + 0x2c, 0x7);
            self.w1c32(p + 0x30, 0x0000_007f);
        }
        self.caps.aer = Some(p);
        self
    }

    /// DPC (`cap` is `PCI_EXP_DPC_CAP`, e.g. `0x0020` for RP extensions).
    #[must_use]
    pub fn dpc(mut self, cap: u16) -> Self {
        let p = self.add_ext(0x001d, 1, 0x20);
        self.set16(p + 4, cap);
        self.mask16(p + 6, 0x00ff);
        self.w1c16(p + 8, 0x0009);
        self.caps.dpc = Some(p);
        self
    }

    /// L1 PM Substates with `PCI_L1SS_CAP` = `cap`.
    #[must_use]
    pub fn l1ss(mut self, cap: u32) -> Self {
        let p = self.add_ext(0x001e, 1, 0x10);
        self.set32(p + 4, cap);
        self.mask32(p + 8, 0xe3ff_ff0f);
        self.mask32(p + 12, 0x0000_00fb);
        self.caps.l1ss = Some(p);
        self
    }

    /// PTM with `PCI_PTM_CAP` = `cap`.
    #[must_use]
    pub fn ptm(mut self, cap: u32) -> Self {
        let p = self.add_ext(0x001f, 1, 0x0c);
        self.set32(p + 4, cap);
        self.mask32(p + 8, 0x0000_ff03);
        self.caps.ptm = Some(p);
        self
    }

    /// ACS with `PCI_ACS_CAP` = `cap`.
    #[must_use]
    pub fn acs(mut self, cap: u16) -> Self {
        let p = self.add_ext(0x000d, 1, 0x08);
        self.set16(p + 4, cap);
        self.mask16(p + 6, cap & 0x007f);
        self.caps.acs = Some(p);
        self
    }

    /// ARI with next function `next_fn`.
    #[must_use]
    pub fn ari(mut self, next_fn: u8) -> Self {
        let p = self.add_ext(0x000e, 1, 0x08);
        self.set16(p + 4, u16::from(next_fn) << 8);
        self.mask16(p + 6, 0x0073);
        self.caps.ari = Some(p);
        self
    }

    /// SR-IOV: `total` VFs, first VF at `offset` and `stride` apart, VF
    /// device id `vf_device`, 4 KiB pages supported.
    #[must_use]
    pub fn sriov(mut self, total: u16, offset: u16, stride: u16, vf_device: u16) -> Self {
        let p = self.add_ext(0x0010, 1, 0x40);
        self.set32(p + 4, 0);
        self.mask16(p + 8, 0x001f);
        self.set16(p + 0x0c, total);
        self.set16(p + 0x0e, total);
        self.mask16(p + 0x10, 0xffff);
        self.set16(p + 0x14, offset);
        self.set16(p + 0x16, stride);
        self.set16(p + 0x1a, vf_device);
        self.set32(p + 0x1c, 0x0000_0553);
        self.set32(p + 0x20, 1);
        self.mask32(p + 0x20, 0xffff_ffff);
        self.caps.sriov = Some(p);
        self.vf_routing = (offset, stride);
        self
    }

    /// Byte image (for inspection).
    #[must_use]
    pub fn image(&self) -> &[u8] {
        &self.image
    }
    /// Capability positions.
    #[must_use]
    pub fn caps(&self) -> CapMap {
        self.caps
    }

    pub(crate) fn get32(&self, off: u16) -> u32 {
        let o = usize::from(off);
        u32::from_le_bytes([
            self.image[o],
            self.image[o + 1],
            self.image[o + 2],
            self.image[o + 3],
        ])
    }
    fn set16(&mut self, off: u16, v: u16) {
        let o = usize::from(off);
        self.image[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn set32(&mut self, off: u16, v: u32) {
        let o = usize::from(off);
        self.image[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn mask16(&mut self, off: u16, v: u16) {
        let o = usize::from(off);
        self.wmask[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn mask32(&mut self, off: u16, v: u32) {
        let o = usize::from(off);
        self.wmask[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn w1c16(&mut self, off: u16, v: u16) {
        let o = usize::from(off);
        self.w1c[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn w1c32(&mut self, off: u16, v: u32) {
        let o = usize::from(off);
        self.w1c[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
}
