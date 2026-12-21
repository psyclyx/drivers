//! SLC PMON hardware event names and shared 64-bit accumulators.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    wire::{command, issue},
};
use core::time::Duration;
use hw::Instant;
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Name of the shared counter buffer in the firmware directory.
pub const NAME: &[u8] = b"SLC_PMON";
const EVENT_MASK: u32 = 0x00ff_ffff;
const INTERVAL: Duration = Duration::from_millis(1);
/// Advertised PMON capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Number of event IDs, starting at one.
    pub events: u32,
    /// Number of physical accumulator slots.
    pub counters: u32,
}

impl Info {
    /// Required shared-memory buffer size.
    pub const fn bytes(self) -> u64 {
        self.counters as u64 * 8
    }
}
/// Event description returned by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// One-based event number.
    pub id: u32,
    /// Event flags.
    pub flags: u8,
    /// Big-endian string words in byte order.
    pub label: [u8; 24],
}

impl Event {
    /// Bytes before the first terminator, without assuming UTF-8.
    pub fn name(&self) -> &[u8] {
        &self.label[..self.label.iter().position(|b| *b == 0).unwrap_or(24)]
    }
}
/// Lease on one counter. Obtain each baseline by reading the accumulator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Counter {
    slot: u32,
    serial: u64,
}
impl Counter {
    /// Physical counter number.
    pub const fn slot(self) -> u32 {
        self.slot
    }
    /// Offset in bytes from the exported buffer base.
    pub const fn offset(self) -> u32 {
        self.slot * 8
    }
}
#[derive(Clone, Copy)]
struct Lease {
    counter: Counter,
    previous: Option<u64>,
}
/// Performance monitor with caller-sized lease storage.
pub struct Monitor<const N: usize> {
    slots: [Option<Lease>; N],
    info: Info,
    serial: u64,
    refresh: Option<Instant>,
    uncertain: bool,
}
impl<const N: usize> Monitor<N> {
    /// Check the firmware event and counter counts against storage
    /// capacity and the size of the SLC_PMON SRAM export.
    pub async fn discover<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        bytes: u32,
    ) -> Result<Self> {
        let counters = issue(b, h, command(0x27, 0, 0)).await?[1];
        let events = issue(b, h, command(0x20, 0, 0)).await?[1];
        let info = Info { events, counters };
        if counters == 0 || events == 0 || events > EVENT_MASK || info.bytes() != u64::from(bytes) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        if counters as usize > N {
            return Err(Error::Unsupported(Unsupported::Capacity(counters)));
        }
        Ok(Self {
            slots: [None; N],
            info,
            serial: 0,
            refresh: None,
            uncertain: false,
        })
    }
    /// Capabilities verified at discovery.
    pub const fn info(&self) -> Info {
        self.info
    }
    /// Whether all counters have been returned to the service.
    pub fn idle(&self) -> bool {
        !self.uncertain && self.slots.iter().all(Option::is_none)
    }
    fn check(&self) -> Result<()> {
        if self.uncertain {
            Err(Error::Invalid(Invalid::State))
        } else {
            Ok(())
        }
    }
    fn validate(&self, id: u32) -> Result<()> {
        self.check()?;
        if id == 0 || id > self.info.events {
            Err(Error::Invalid(Invalid::Counter))
        } else {
            Ok(())
        }
    }
    /// Query a one-based event number.
    pub async fn event<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        id: u32,
    ) -> Result<Event> {
        self.validate(id)?;
        let reply = issue(b, h, command(0x21, id, 0)).await?;
        if reply[1] & EVENT_MASK != id {
            return Err(Error::Device(Fault::Reply(reply[1])));
        }
        let mut label = [0; 24];
        for (chunk, word) in label.as_chunks_mut::<4>().0.iter_mut().zip(&reply[2..]) {
            *chunk = word.to_be_bytes();
        }
        Ok(Event {
            id,
            flags: (reply[1] >> 24) as u8,
            label,
        })
    }
    async fn change<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: u32,
        arg: u32,
    ) -> Result<u32> {
        self.uncertain = true;
        let result = issue(b, h, command(op, arg, 0)).await;
        if let Err(Error::Device(Fault::Status(_))) = result {
            self.uncertain = false;
        }
        let id = result?[1];
        if id >= self.info.counters {
            return Err(Error::Device(Fault::Reply(id)));
        }
        Ok(id)
    }
    /// Allocate a hardware counter. An interrupted allocation requires
    /// reconciliation before the monitor can be reused.
    pub async fn allocate<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        event: u32,
    ) -> Result<Counter> {
        self.validate(event)?;
        let id = self.change(b, h, 0x23, event).await?;
        if self.slots[id as usize].is_some() {
            return Err(Error::Device(Fault::Duplicate(id)));
        }
        self.serial = self.serial.wrapping_add(1);
        let counter = Counter {
            slot: id,
            serial: self.serial,
        };
        self.slots[id as usize] = Some(Lease {
            counter,
            previous: None,
        });
        self.refresh = None;
        self.uncertain = false;
        Ok(counter)
    }
    fn lease(&mut self, counter: Counter) -> Result<&mut Lease> {
        self.check()?;
        self.slots
            .get_mut(counter.slot as usize)
            .and_then(Option::as_mut)
            .filter(|l| l.counter == counter)
            .ok_or(Error::Invalid(Invalid::Handle))
    }
    /// Return an owned physical counter to the service.
    pub async fn release<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        counter: Counter,
    ) -> Result<()> {
        self.lease(counter)?;
        self.change(b, h, 0x24, counter.slot).await?;
        self.slots[counter.slot as usize] = None;
        self.uncertain = false;
        Ok(())
    }
    /// Refresh the entire shared array, coalescing polls within 1 ms.
    /// Returns true if a request was sent. Read the buffer after this
    /// completes and before the next refresh.
    pub async fn refresh<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        force: bool,
    ) -> Result<bool> {
        self.check()?;
        if !force && self.refresh.is_some_and(|t| h.now().since(t) < INTERVAL) {
            return Ok(false);
        }
        issue(b, h, command(0x22, 0, 0)).await?;
        self.refresh = Some(h.now());
        Ok(true)
    }
    /// Consume a low/high word pair from [`Counter::offset`].
    /// First sample sets a baseline. Subsequent samples handle wrap.
    pub fn delta(&mut self, counter: Counter, words: [u32; 2]) -> Result<Option<u64>> {
        let lease = self.lease(counter)?;
        let value = u64::from(words[0]) | (u64::from(words[1]) << 32);
        Ok(lease
            .previous
            .replace(value)
            .map(|old| value.wrapping_sub(old)))
    }
}
