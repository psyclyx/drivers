//! SPMI peripheral pages shared by an ideal adapter and MMIO models.
#![forbid(unsafe_code)]
mod irq;
use core::any::Any;
use hw::{Diag, Instant, Sleep, error::Kind};
pub use irq::Interrupts;
use spmi::{Data, Peripheral, Spmi, fits};
use std::collections::BTreeMap;
/// Page-level model. The bus has already validated the transfer.
pub trait Target: Any {
    /// Apply the operation or return a failed transaction.
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind>;
    /// Active interrupt lines on this page.
    fn pending(&self) -> u8 {
        0
    }
    /// Advance to the host time and return the next target deadline.
    fn tick(&mut self, _now: Instant) -> Option<Instant> {
        None
    }
}
/// Plain read/write register page.
pub struct Ram(pub [u8; 256]);
impl Default for Ram {
    fn default() -> Self {
        Self([0; 256])
    }
}
impl Target for Ram {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let bytes = self
            .0
            .get_mut(usize::from(offset)..usize::from(offset) + data.len())
            .ok_or(Kind::Invalid)?;
        match data {
            Data::Read(b) => b.copy_from_slice(bytes),
            Data::Write(b) => bytes.copy_from_slice(b),
        }
        Ok(())
    }
}
/// One bus. Missing peripherals fail the command.
#[derive(Default)]
pub struct TargetBus {
    targets: BTreeMap<Peripheral, Box<dyn Target>>,
    failure: Option<Kind>,
    /// Successful transactions, true for writes.
    pub log: Vec<(Peripheral, u8, bool, Vec<u8>)>,
}
impl TargetBus {
    /// Register a peripheral.
    pub fn with(mut self, page: Peripheral, target: impl Target) -> Self {
        self.attach(page, target);
        self
    }
    /// Install or replace a target.
    pub fn attach(&mut self, page: Peripheral, target: impl Target) {
        self.targets.insert(page, Box::new(target));
    }
    /// Inject a failure on the next transfer.
    pub fn inject(&mut self, failure: Kind) {
        self.failure = Some(failure);
    }
    /// Access a typed model.
    pub fn target<T: Target>(&mut self, page: Peripheral) -> Option<&mut T> {
        let any: &mut dyn Any = self.targets.get_mut(&page)?.as_mut();
        any.downcast_mut()
    }
    /// Advance every peripheral before bus traffic or IRQ sampling.
    pub fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.targets.values_mut().filter_map(|t| t.tick(now)).min()
    }
    /// Asserted interrupt lines.
    pub fn pending(&self, page: Peripheral) -> u8 {
        self.targets.get(&page).map_or(0, |t| t.pending())
    }
    /// Execute an immediate transfer from a simulated adapter.
    pub fn execute(&mut self, page: Peripheral, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if !fits(offset, data.len()) {
            return Err(Kind::Invalid);
        }
        if let Some(e) = self.failure.take() {
            return Err(e);
        }
        let dev = self.targets.get_mut(&page).ok_or(Kind::Device)?;
        match data {
            Data::Read(b) => {
                dev.transfer(offset, Data::Read(b))?;
                self.log.push((page, offset, false, b.to_vec()));
            }
            Data::Write(b) => {
                dev.transfer(offset, Data::Write(b))?;
                self.log.push((page, offset, true, b.to_vec()));
            }
        }
        Ok(())
    }
}
impl Spmi for TargetBus {
    type Error = Kind;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> impl core::future::Future<Output = Result<(), Kind>> {
        self.tick(h.now());
        core::future::ready(self.execute(page, offset, data))
    }
}

/// Fault for a single register page. The trigger matches the first
/// byte of a transfer. A skipped write still acknowledges on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Fail one read.
    Read(u8, Kind),
    /// Fail one write.
    Write(u8, Kind),
    /// Simulate a write-locked field.
    Ignore(u8),
}
/// Byte register file for devices that add their own side effects.
/// Internal hardware changes use indexing and bypass bus injection.
pub struct Page {
    ram: Ram,
    presence: sim::Presence,
    injection: Option<Injection>,
}
impl Default for Page {
    fn default() -> Self {
        Self {
            ram: Ram::default(),
            presence: sim::Presence::new(256),
            injection: None,
        }
    }
}
impl core::ops::Index<u8> for Page {
    type Output = u8;
    fn index(&self, offset: u8) -> &u8 {
        &self.ram.0[usize::from(offset)]
    }
}
impl core::ops::IndexMut<u8> for Page {
    fn index_mut(&mut self, offset: u8) -> &mut u8 {
        &mut self.ram.0[usize::from(offset)]
    }
}
impl Page {
    /// Arm a fault on the next matching operation.
    pub fn inject(&mut self, f: Injection) {
        self.injection = Some(f);
    }
    /// Remove the page permanently.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Whether the transport can reach this target.
    pub const fn present(&self) -> bool {
        self.presence.is_present()
    }
    /// Apply a transfer. Returns true for a successful write, false for
    /// a read or ignored write. Invoke device effects only on success.
    pub fn access(&mut self, offset: u8, data: Data<'_>) -> Result<bool, Kind> {
        if !self.present() {
            return Err(Kind::Gone);
        }
        let write = matches!(data, Data::Write(_));
        match (self.injection, write) {
            (Some(Injection::Read(r, k)), false) | (Some(Injection::Write(r, k)), true)
                if r == offset =>
            {
                self.injection = None;
                return Err(k);
            }
            (Some(Injection::Ignore(r)), true) if r == offset => {
                self.injection = None;
                return Ok(false);
            }
            _ => {}
        }
        self.ram.transfer(offset, data)?;
        Ok(write)
    }
}
impl Target for Page {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        self.access(offset, data).map(|_| ())
    }
}

/// Adapter that holds one successful completion after the target has
/// already seen the transfer. Poll the operation once with
/// [`hw::exec::step`] and drop it to test cancellation at that boundary.
pub struct PauseAfter<B> {
    bus: B,
    remaining: usize,
}
impl<B> PauseAfter<B> {
    /// Pause after `nth` successful transfer (one-based). Zero disables it.
    pub const fn new(bus: B, nth: usize) -> Self {
        Self {
            bus,
            remaining: nth,
        }
    }
    /// Recover the original adapter after dropping the suspended request.
    pub fn into_inner(self) -> B {
        self.bus
    }
}
impl<B: Spmi> Spmi for PauseAfter<B> {
    type Error = B::Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> Result<(), B::Error> {
        self.bus.transfer(h, page, offset, data).await?;
        if self.remaining != 0 {
            self.remaining -= 1;
            if self.remaining == 0 {
                core::future::pending::<()>().await;
            }
        }
        Ok(())
    }
}
