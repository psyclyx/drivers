//! Configuration space through the enhanced aperture.
//! linux: `pci-msm.c` msm_pcie_iatu_config_shift,
//! msm_pcie_iatu_setup_ecam_blocker and msm_pcie_oper_conf.
use crate::{
    Config, Controller, Error, Result, Windows,
    ctrl::{modify, read},
    regs::{atu as a, dbi as d, parf as p},
};
use hw::Mmio;
use pci::{Bdf, ConfigSpace, regs::LnkSta};

const BUS: u64 = 1 << 20;
const FUNCTION: u64 = 1 << 12;

/// Every function behind the port. Bus 0 is the root port alone, bus 1
/// its endpoint. Accesses have the width the caller asked for, so
/// write-one-to-clear neighbours are left alone.
#[derive(Debug)]
pub struct Bus<'a, M> {
    w: &'a Windows<M>,
    last: u8,
}
impl<'a, M: Mmio> Bus<'a, M> {
    /// The root port.
    pub const ROOT: Bdf = Bdf::new(0, 0, 0);
    /// The function directly behind it.
    pub const ENDPOINT: Bdf = Bdf::new(1, 0, 0);

    pub(crate) const fn new(w: &'a Windows<M>, cfg: &Config<'_>) -> Self {
        Self { w, last: cfg.last }
    }
    fn select(&self, bdf: Bdf, offset: u16, mask: u16) -> Option<usize> {
        let place = (usize::from(bdf.rid()) << 12) | usize::from(offset);
        if offset >= 4096 || offset & mask != 0 || bdf.bus > self.last {
            return None;
        }
        match bdf.bus {
            0 => (bdf == Self::ROOT).then_some(place),
            1 if bdf.dev != 0 => None,
            _ => up(self.w).ok()?.then_some(place),
        }
    }
}
impl<M: Mmio> ConfigSpace for Bus<'_, M> {
    #[inline]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        self.select(bdf, offset, 0)
            .map_or(u8::MAX, |o| self.w.ecam.read8(o))
    }
    #[inline]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        self.select(bdf, offset, 1)
            .map_or(u16::MAX, |o| self.w.ecam.read16(o))
    }
    #[inline]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        self.select(bdf, offset, 3)
            .map_or(u32::MAX, |o| self.w.ecam.read32(o))
    }
    #[inline]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        if let Some(o) = self.select(bdf, offset, 0) {
            self.w.ecam.write8(o, value);
        }
    }
    #[inline]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        if let Some(o) = self.select(bdf, offset, 1) {
            self.w.ecam.write16(o, value);
        }
    }
    #[inline]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        if let Some(o) = self.select(bdf, offset, 3) {
            self.w.ecam.write32(o, value);
        }
    }
}

/// Data link layer active.
pub(crate) fn up<M: Mmio>(w: &Windows<M>) -> Result<bool> {
    Ok(LnkSta(read(&w.ecam, d::LINK_STATUS)?).is_set(LnkSta::DLLLA))
}

impl<M: Mmio> Controller<'_, M> {
    fn translate(&self, index: usize, kind: u32, first: u64, last: u64) {
        let m = self.w.atu.window(index * a::STRIDE);
        m.write(a::CONTROL2, a::Control(0));
        m.write(a::CONTROL1, kind);
        m.write(a::BASE_LOW, first as u32);
        m.write(a::BASE_HIGH, (first >> 32) as u32);
        m.write(a::LIMIT, last as u32);
        m.write(
            a::CONTROL2,
            a::Control(0)
                .with(a::Control::ENABLE, 1)
                .with(a::Control::SHIFT, 1),
        );
    }
    /// Bus 1 as type 0 and the rest as type 1 requests, each function
    /// taken from the address. Then hide the 255 functions of bus 0 that
    /// do not exist.
    pub(crate) fn open_ecam(&self) -> Result<()> {
        let base = self.cfg.ecam;
        self.translate(0, a::CFG0, base + BUS, base + 2 * BUS - 1);
        if self.cfg.last > 1 {
            let end = base + (u64::from(self.cfg.last) + 1) * BUS - 1;
            self.translate(1, a::CFG1, base + 2 * BUS, end);
        }
        let m = &self.w.parf;
        let first = base + FUNCTION;
        let last = base + BUS - 1;
        m.write(p::ECAM, base as u32);
        m.write(p::ECAM_HIGH, (base >> 32) as u32);
        m.write(p::BLOCK_WRITE, first as u32);
        m.write(p::BLOCK_WRITE_HIGH, (first >> 32) as u32);
        m.write(p::BLOCK_READ, first as u32);
        m.write(p::BLOCK_READ_HIGH, (first >> 32) as u32);
        m.write(p::BLOCK_WRITE_LIMIT, last as u32);
        m.write(p::BLOCK_WRITE_LIMIT_HIGH, (last >> 32) as u32);
        m.write(p::BLOCK_READ_LIMIT, last as u32);
        m.write(p::BLOCK_READ_LIMIT_HIGH, (last >> 32) as u32);
        modify(m, p::SYS_CTRL, |x| x.with(p::Sys::BLOCK_ECAM, 1))
    }
    /// Configuration space of the running hierarchy. All ones once the
    /// link is lost.
    pub fn bus(&mut self) -> Result<Bus<'_, M>> {
        self.running()?;
        match self.w.ecam.read(d::ID) {
            u32::MAX => Err(Error::Gone),
            _ => Ok(Bus::new(&self.w, &self.cfg)),
        }
    }
}
