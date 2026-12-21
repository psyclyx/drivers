//! Register windows whose write path changes when display protection
//! is active. linux: display/samsung/cal_common/cal_config.h,
//! soc/google/exynos-pd_el3.c. Use only on peripheral register resources
//! that firmware explicitly manages. The PMU itself uses its typed
//! controller and bit aliases.
use crate::{Call, Error, Invalid, Monitor, Result};
use hw::{BusAddr, Mmio};

/// Current route for the complete register resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Host owns both reads and writes.
    Direct,
    /// Host reads, monitor writes.
    Protected,
    /// A previous write failed. Suppress further access.
    Failed,
}
/// Caller-owned state shared with the display transaction.
/// Hold the routing decision stable through all writes in a transaction.
/// A service error must latch [Mode::Failed] immediately. Check that
/// latch before releasing the display trigger. Clear it only after
/// reconciling firmware ownership and recovering the affected blocks.
pub trait Route {
    /// One handle to a synchronous monitor.
    type Service: Monitor;
    /// Current access mode.
    fn mode(&self) -> Mode;
    /// Supply the service handle for one protected write.
    fn service(&self) -> Self::Service;
    /// Record the error and block further accesses on all related windows.
    fn fail(&self, error: Error);
}
impl<T: Route + ?Sized> Route for &T {
    type Service = T::Service;
    fn mode(&self) -> Mode {
        (**self).mode()
    }
    fn service(&self) -> Self::Service {
        (**self).service()
    }
    fn fail(&self, error: Error) {
        (**self).fail(error);
    }
}
/// One bounded bank of little-endian device registers. Use one window
/// per mapping. A failure is recorded through [Route::fail] because
/// [Mmio] itself has no write result.
#[derive(Clone)]
pub struct Window<M, R> {
    regs: M,
    route: R,
    base: u32,
    bytes: usize,
}

pub(crate) const fn base(pa: u64, bytes: usize) -> Option<u32> {
    if pa.is_multiple_of(4)
        && pa <= u32::MAX as u64
        && bytes > 0
        && bytes.is_multiple_of(4)
        && bytes as u64 <= (1u64 << 32) - pa
    {
        Some(pa as u32)
    } else {
        None
    }
}
/// A complete aligned register uses a single store, including strobes
/// and W1C. Narrow fields in ordinary words use the monitor's RMW.
pub(crate) const fn command(addr: u32, width: usize, v: u32) -> Call {
    if width == 4 {
        return Call::store(addr, v);
    }
    let shift = (addr & 3) * 8;
    let mask = if width == 2 { 0xffff } else { 0xff };
    Call::update(addr & !3, mask << shift, (v & mask) << shift)
}
impl<M, R: Route> Window<M, R> {
    /// Map an aligned register bank. Provide its SMC32 physical address.
    pub fn new(regs: M, route: R, pa: BusAddr, bytes: usize) -> Result<Self> {
        if let Some(base) = base(pa.0, bytes) {
            Ok(Self {
                regs,
                route,
                base,
                bytes,
            })
        } else {
            Err(Error::Invalid(Invalid::Resource))
        }
    }
    /// Recover both caller resources.
    pub fn into_parts(self) -> (M, R) {
        (self.regs, self.route)
    }
    #[inline]
    fn access(&self, off: usize, width: usize) -> Mode {
        let mode = self.route.mode();
        if mode == Mode::Failed {
            return mode;
        }
        if !off.is_multiple_of(width) || off >= self.bytes || width > self.bytes - off {
            self.route.fail(Invalid::Resource.into());
            return Mode::Failed;
        }
        mode
    }
    #[inline]
    fn secure(&self, off: usize, width: usize, value: u32) {
        let op = command(self.base + off as u32, width, value);
        if let Err(e) = op.submit(&mut self.route.service()) {
            self.route.fail(e);
        }
    }
}
macro_rules! access {
    ($read:ident,$write:ident,$ty:ty) => {
        #[inline]
        fn $read(&self, off: usize) -> $ty {
            if self.access(off, size_of::<$ty>()) == Mode::Failed {
                <$ty>::MAX
            } else {
                self.regs.$read(off)
            }
        }
        #[inline]
        fn $write(&self, off: usize, value: $ty) {
            match self.access(off, size_of::<$ty>()) {
                Mode::Direct => self.regs.$write(off, value),
                Mode::Protected => self.secure(off, size_of::<$ty>(), u32::from(value)),
                Mode::Failed => {}
            }
        }
    };
}
impl<M: Mmio, R: Route> Mmio for Window<M, R> {
    access!(read8, write8, u8);
    access!(read16, write16, u16);
    access!(read32, write32, u32);
    fn read64(&self, off: usize) -> u64 {
        if self.access(off, 8) == Mode::Failed {
            u64::MAX
        } else {
            self.regs.read64(off)
        }
    }
    fn write64(&self, off: usize, value: u64) {
        match self.access(off, 8) {
            Mode::Direct => self.regs.write64(off, value),
            Mode::Protected => {
                self.secure(off, 4, value as u32);
                if self.route.mode() == Mode::Protected {
                    self.secure(off + 4, 4, (value >> 32) as u32);
                }
            }
            Mode::Failed => {}
        }
    }
}
