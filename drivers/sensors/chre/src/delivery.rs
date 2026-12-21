//! Bounded duplicate records and host delivery acknowledgements.
use crate::wire::{Code, Delivery, Envelope, Message, SessionDelivery};
use core::time::Duration;
use hw::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Route {
    App(u64, u16),
    Session(u16),
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Incoming {
    client: u16,
    route: Route,
    sequence: u32,
}
impl Incoming {
    pub(crate) fn read(envelope: Envelope<'_>) -> Option<Self> {
        let (route, sequence) = match envelope.message {
            Message::Nanoapp(m) if m.reliable => (Route::App(m.app, m.endpoint), m.sequence),
            Message::SessionMessage(m) if m.reliable() => (Route::Session(m.id), m.sequence),
            _ => return None,
        };
        Some(Self {
            client: envelope.client,
            route,
            sequence,
        })
    }
    pub(crate) fn reply(self, code: Code) -> Message<'static> {
        let delivery = Delivery {
            sequence: self.sequence,
            code,
        };
        match self.route {
            Route::App(..) => Message::Delivery(delivery),
            Route::Session(id) => Message::SessionDelivery(SessionDelivery { id, delivery }),
        }
    }
}
/// One time-bounded duplicate record. Provide enough entries for the
/// maximum number of reliable deliveries in the retention window.
#[derive(Clone, Copy, Debug, Default)]
pub struct Receipt(Option<(Incoming, Instant, Code)>);
impl Receipt {
    /// Unoccupied cache entry.
    pub const EMPTY: Self = Self(None);
}
pub(crate) enum Lookup<'a> {
    Seen(Code),
    Full,
    New(&'a mut Receipt),
}
pub(crate) fn lookup(
    entries: &mut [Receipt],
    id: Incoming,
    now: Instant,
    hold: Duration,
) -> Lookup<'_> {
    let mut free = None;
    for item in entries {
        if let Some((key, stamp, code)) = item.0
            && now.since(stamp) < hold
        {
            if key == id {
                return Lookup::Seen(code);
            }
        } else if free.is_none() {
            free = Some(item);
        }
    }
    free.map_or(Lookup::Full, Lookup::New)
}
impl Receipt {
    pub(crate) fn save(&mut self, id: Incoming, now: Instant, code: Code) {
        // A transient delivery failure should be offered again on retry.
        if code != Code::TRANSIENT {
            self.0 = Some((id, now, code));
        }
    }
}
