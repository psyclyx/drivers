//! Standard interrupt registers of a QPNP page.
use hw::error::Kind;
use qcom_spmi::regs::qpnp;
use spmi::Data;
use spmi_model::{Interrupts, Target};

/// Add latched IRQ registers to a peripheral.
pub struct Qpnp<T> {
    /// Underlying functional block.
    pub inner: T,
    interrupts: Interrupts,
    wired: bool,
}
impl<T> Qpnp<T> {
    /// Reset to inactive, masked.
    pub const fn new(inner: T) -> Self {
        Self {
            inner,
            interrupts: Interrupts::new(),
            wired: false,
        }
    }
    /// Apply external signals.
    pub fn input(&mut self, levels: u8) {
        self.interrupts.input(levels);
    }
    /// Enabled interrupt lines.
    pub const fn enabled(&self) -> u8 {
        self.interrupts.enabled()
    }
}
impl<T: Target> Qpnp<T> {
    /// Drive the inputs from the peripheral's raw signals. Use
    /// [`Self::new`] for manually driven external signals instead.
    pub fn wired(inner: T) -> Self {
        let mut q = Self::new(inner);
        q.wired = true;
        q.sample();
        q
    }

    fn sample(&mut self) {
        if self.wired {
            self.input(self.inner.pending());
        }
    }
}
impl<T: Target> Target for Qpnp<T> {
    fn transfer(&mut self, off: u8, data: Data<'_>) -> Result<(), Kind> {
        if !(qpnp::RT_STS..=qpnp::PENDING_STS).contains(&off) {
            self.inner.transfer(off, data)?;
            self.sample();
            return Ok(());
        }
        self.interrupts.transfer(off, data)
    }
    fn tick(&mut self, now: hw::Instant) -> Option<hw::Instant> {
        let next = self.inner.tick(now);
        self.sample();
        next
    }
    fn pending(&self) -> u8 {
        self.interrupts.pending()
    }
}
