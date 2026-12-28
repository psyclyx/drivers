//! The last rails that ran into their current limit or raised an alarm.
//! linux: drivers/regulator/qti-ocp-notifier.c, and `oplus_ocp_dev.c` and
//! `oplus_ocp_state_nvmem.c` in the modules of the OnePlus 15.
use crate::{Result, error::bus, read};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};

/// Events in a record. linux: `ocp_record`, "max num is 3".
pub const EVENTS: usize = 3;
const FIRST: u8 = 0x76;
const CLEAR: u8 = 0xe5;

/// One event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// The regulator, whose name the device tree has.
    pub rail: Peripheral,
    /// Three bits with its mode at that time. No source says what they
    /// mean.
    pub mode: u8,
}
impl Event {
    /// Decode an entry: bus address and mode, then the page. `None` for an
    /// empty one. linux: `ocp_notifier_read_entry`.
    #[must_use]
    pub const fn decode([head, page]: [u8; 2]) -> Option<Self> {
        match Peripheral::new(head >> 4, page) {
            Some(rail) if rail.id() != 0 => Some(Self {
                rail,
                mode: head & 7,
            }),
            _ => None,
        }
    }
}
/// One record. The firmware writes it, also before the kernel starts, and
/// raises an interrupt for each event at run time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rails {
    page: Peripheral,
}
impl Rails {
    /// The page with an `ocp-log` or an `alarm-log`. No transfer.
    #[must_use]
    pub const fn new(page: Peripheral) -> Self {
        Self { page }
    }
    /// All events, the latest first. Read them once at the start, and
    /// after an interrupt take the first.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<[Option<Event>; EVENTS]> {
        // One transfer, so no event is half of two.
        let mut raw = [0; 2 * EVENTS];
        read(b, h, self.page, FIRST, &mut raw).await?;
        let mut events = [None; EVENTS];
        for (event, entry) in events.iter_mut().zip(raw.as_chunks().0) {
            *event = Event::decode(*entry);
        }
        Ok(events)
    }
}
/// Have the firmware forget the overcurrent events. `page` is the one of
/// the `oplus-ocp-dev` node, not that of the record. Read the record before
/// and give it to everyone who wants it. linux: `ocp_reg_clear`.
pub async fn clear<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
) -> Result<()> {
    page.write(b, h, CLEAR, &[1]).await.map_err(bus)
}
