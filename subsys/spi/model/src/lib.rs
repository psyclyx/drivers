//! Wire-level SPI targets shared between ideal and MMIO hosts.
#![forbid(unsafe_code)]

use core::any::Any;
use hw::{Diag, Sleep, error::Kind};
use spi::{Client, Spi, Transfer, Word, WordCursor, Words};

/// The three events a target sees on a four-wire bus.
pub trait Target: Any {
    /// Falling edge of CS.
    fn select(&mut self) {}
    /// One byte on MOSI and MISO, MSB first.
    fn exchange(&mut self, byte: u8) -> u8;
    /// Rising edge of CS, including after a failed transfer.
    fn deselect(&mut self) {}
    /// A separate ready or interrupt line.
    fn irq_asserted(&self) -> bool {
        false
    }
}

/// A wire loopback.
pub struct Loopback;
impl Target for Loopback {
    fn exchange(&mut self, byte: u8) -> u8 {
        byte
    }
}

/// A bus with up to 256 chip selects. An unattached device reads high.
#[derive(Default)]
pub struct TargetBus {
    targets: std::collections::BTreeMap<u8, Box<dyn Target>>,
    active: Option<u8>,
    /// Each assertion of CS and the data sent under it.
    pub messages: Vec<(u8, Vec<u8>)>,
}
impl TargetBus {
    /// Attach a device at the given CS index.
    pub fn with(mut self, cs: u8, device: impl Target) -> Self {
        self.targets.insert(cs, Box::new(device));
        self
    }
    /// Access a target for injection or inspection.
    pub fn target<T: Target>(&mut self, cs: u8) -> Option<&mut T> {
        let any: &mut dyn Any = self.targets.get_mut(&cs)?.as_mut();
        any.downcast_mut()
    }
    /// Currently selected chip.
    pub const fn active(&self) -> Option<u8> {
        self.active
    }
    /// Drive CS low.
    pub fn select(&mut self, cs: u8) {
        if self.active == Some(cs) {
            return;
        }
        self.deselect();
        self.active = Some(cs);
        self.messages.push((cs, Vec::new()));
        if let Some(t) = self.targets.get_mut(&cs) {
            t.select();
        }
    }
    /// Exchange one byte.
    pub fn exchange(&mut self, b: u8) -> u8 {
        let Some(cs) = self.active else { return 0xff };
        self.messages.last_mut().unwrap().1.push(b);
        self.targets.get_mut(&cs).map_or(0xff, |t| t.exchange(b))
    }
    /// Release CS.
    pub fn deselect(&mut self) {
        if let Some(cs) = self.active.take()
            && let Some(t) = self.targets.get_mut(&cs)
        {
            t.deselect();
        }
    }
    /// Check a target interrupt.
    pub fn irq_asserted(&self, cs: u8) -> bool {
        self.targets.get(&cs).is_some_and(|t| t.irq_asserted())
    }
}

/// Fault injection for the ideal bus.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Fail a single byte after this many more successful byte transfers.
    FailAfter(usize),
}

/// Ideal adapter with byte-granularity fault and removal injection.
#[derive(Default)]
pub struct SimSpi {
    /// Device side.
    pub bus: TargetBus,
    gone: bool,
    fail: Option<usize>,
}
impl SimSpi {
    /// Wrap a bus.
    pub fn new(bus: TargetBus) -> Self {
        Self {
            bus,
            ..Self::default()
        }
    }
    /// Remove the controller.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Arm a single fault.
    pub fn inject(&mut self, Fault::FailAfter(bytes): Fault) {
        self.fail = Some(bytes);
    }
}

impl spi::external::Preflight for SimSpi {
    fn preflight(&mut self, client: Client, _: Word, _: usize) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if client.max_hz == 0 || self.bus.active().is_some() {
            return Err(Kind::Invalid);
        }
        Ok(())
    }
}
impl Spi for SimSpi {
    type Error = Kind;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Kind>> {
        self.transfer_words(h, client, Word::Byte, ops)
    }
}
impl Words for SimSpi {
    // The ideal adapter executes on first poll, like a hardware controller.
    #[allow(clippy::unused_async_trait_impl)]
    async fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        spi::external::Preflight::preflight(self, client, word, 0)?;
        let mut cursor = WordCursor::new(ops, word).ok_or(Kind::Invalid)?;
        self.bus.select(client.cs);
        while let Some(tx) = cursor.output() {
            let mut rx = 0;
            for i in (0..word.bytes()).rev() {
                if self.fail == Some(0) {
                    self.fail = None;
                    self.bus.deselect();
                    return Err(Kind::Device);
                }
                if let Some(left) = &mut self.fail {
                    *left -= 1;
                }
                rx = rx << 8 | u32::from(self.bus.exchange((tx >> (8 * i)) as u8));
            }
            assert!(cursor.input(rx));
        }
        self.bus.deselect();
        Ok(())
    }
}

impl spi::Select for SimSpi {
    fn set_cs(
        &mut self,
        _: &(impl Diag + ?Sized),
        client: Client,
        asserted: bool,
    ) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self
            .bus
            .active()
            .is_some_and(|cs| cs != client.cs || asserted)
        {
            return Err(Kind::Invalid);
        }
        if asserted {
            self.bus.select(client.cs);
        } else {
            self.bus.deselect();
        }
        Ok(())
    }
}
