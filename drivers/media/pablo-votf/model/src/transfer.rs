//! Credit-limited token transfers derived solely from live registers.
use crate::{Model, Service};
use hw::Instant;
use pablo_votf::{Endpoint, Route};
use sim::Ctx;

/// Detected transport inconsistency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A local IP or enabled service is missing.
    Offline,
    /// Another frame or a pending flush owns either endpoint.
    Busy,
    /// A size, limit, crop or requested notification count is invalid.
    Geometry,
    /// The programmed loss policy requires explicit recovery.
    Lost,
}
/// One delivered frame. Sizes use the respective service units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delivery {
    /// Connection decoded from the live destination register.
    pub route: Route,
    /// Producer size in lines or bytes.
    pub sent: u32,
    /// Consumer size in lines or bytes.
    pub received: u32,
    /// Tokens launched by the producer.
    pub tokens: u32,
    /// Configured crop prefix in tokens.
    pub skipped: u32,
    /// Maximum number of outstanding notifications.
    pub peak: u32,
}
#[derive(Clone, Copy)]
pub(super) struct Flight {
    tx: Service,
    rx: Service,
    delivery: Delivery,
    started: Instant,
}
impl<const N: usize> Model<N> {
    /// Offer one producer frame. The receiver can count different units.
    /// The live configurations must handshake on the same token count
    /// after accounting for any prefix discarded by the receiver.
    pub fn transmit(&mut self, cx: &mut Ctx, source: Endpoint, amount: u32) -> Result<(), Error> {
        if !self.presence.is_present() {
            return Err(Error::Offline);
        }
        let tx = self.service(source, true).ok_or(Error::Offline)?;
        let src = &self.blocks[tx.node];
        let target = src.get(tx.base + 8);
        let dest = Endpoint::new((target >> 4) as u16, (target & 15) as u8);
        let rx = self.service(dest, false).ok_or(Error::Offline)?;
        let dst = &self.blocks[rx.node];
        if src.get(tx.base) != 1 || dst.get(rx.base) != 1 {
            return Err(Error::Offline);
        }
        if src.get(tx.busy()) != 0 || dst.get(rx.busy()) != 0 {
            return Err(Error::Busy);
        }
        if !rx.bytes && dst.get(rx.base + 0x28) != 0 && dst.get(rx.base + 4) & 1 == 0 {
            return Err(Error::Lost);
        }
        let sender = src.get(tx.base + if tx.bytes { 0x18 } else { 12 });
        let get = |server, agent| dst.get(rx.base + if rx.bytes { agent } else { server });
        let credits = src.get(tx.base + 4).min(get(8, 4));
        let token = get(0x18, 0x10);
        let first = get(0x14, 0x28);
        let received = get(0x1c, 0x1c);
        let skipped = if get(0x10, 0x2c) == 0 {
            0
        } else {
            get(0xc, 0x24)
        };
        if !valid(sender, tx.bytes)
            || !valid(token, rx.bytes)
            || !valid(first, rx.bytes)
            || amount == 0
            || received == 0
            || received >= if rx.bytes { 1 << 30 } else { 1 << 14 }
            || skipped > 4095
            || !(1..=255).contains(&credits)
        {
            return Err(Error::Geometry);
        }
        let tokens = amount.div_ceil(sender);
        let required = 1 + received.saturating_sub(first).div_ceil(token);
        if tokens != required + skipped {
            return Err(Error::Geometry);
        }
        let delivery = Delivery {
            route: Route::new(source, dest),
            sent: amount,
            received,
            tokens,
            skipped,
            peak: tokens.min(credits),
        };
        if !rx.bytes {
            self.blocks[rx.node].put(rx.base + 0x28, 0);
        }
        self.frames.push(Flight {
            tx,
            rx,
            delivery,
            started: cx.now(),
        });
        if let Some(at) = self.transfer(cx.now()) {
            cx.wake_at(at);
        }
        Ok(())
    }

    pub(super) fn abort(&mut self, mut matches: impl FnMut(Service) -> bool) {
        let mut i = 0;
        while i < self.frames.len() {
            let f = self.frames[i];
            if matches(f.tx) || matches(f.rx) {
                self.frames.remove(i);
                self.blocks[f.tx.node].show(f.tx, false, 0, 0);
                self.blocks[f.rx.node].show(f.rx, false, 0, 0);
            } else {
                i += 1;
            }
        }
    }

    pub(super) fn lost(&mut self, endpoint: Endpoint) {
        let Some(rx) = self.service(endpoint, false) else {
            return;
        };
        if !rx.bytes {
            let policy = self.blocks[rx.node].get(rx.base + 4);
            if policy & 2 != 0 {
                self.abort(|p| p == rx);
            }
            self.blocks[rx.node].put(rx.base + 0x28, 1);
        }
    }

    pub(super) fn transfer(&mut self, now: Instant) -> Option<Instant> {
        let delay = self.cfg.token.as_nanos().max(1);
        let mut next = None;
        let mut index = 0;
        while index < self.frames.len() {
            let Flight {
                tx,
                rx,
                delivery,
                started,
            } = self.frames[index];
            if !self.blocks[tx.node].enabled() || !self.blocks[rx.node].enabled() {
                self.abort(|p| p == rx);
                self.lost(delivery.route.destination);
                continue;
            }
            let stalled = self.faults.stall;
            let elapsed = if stalled {
                0
            } else {
                (now - started).as_nanos() / delay
            };
            if elapsed >= u128::from(delivery.tokens) || self.cfg.token.is_zero() {
                self.blocks[tx.node].show(tx, false, 0, 0);
                self.blocks[rx.node].show(rx, false, 0, 0);
                self.done.push(delivery);
                self.frames.remove(index);
                continue;
            }
            let count = elapsed as u32;
            let outstanding = delivery.peak.min(delivery.tokens - count);
            let src = &mut self.blocks[tx.node];
            let full = if tx.bytes {
                let size = src.get(tx.base + 0x18);
                delivery
                    .sent
                    .saturating_sub(count.saturating_mul(size))
                    .min(outstanding.saturating_mul(size))
            } else {
                outstanding
            };
            src.show(tx, true, full, if stalled { 5 } else { 3 });
            let dst = &mut self.blocks[rx.node];
            let first = dst.get(rx.base + 0x28);
            let token = dst.get(rx.base + 0x10);
            let bytes = |n: u32| {
                let accepted = n.saturating_sub(delivery.skipped);
                if accepted == 0 {
                    0
                } else {
                    first
                        .saturating_add(token.saturating_mul(accepted - 1))
                        .min(delivery.received)
                }
            };
            let full = if rx.bytes {
                bytes(count + outstanding) - bytes(count)
            } else {
                0
            };
            dst.show(rx, true, full, 3);
            if !stalled {
                let at = started + self.cfg.token.saturating_mul(count + 1);
                next = Some(next.map_or(at, |a: Instant| a.min(at)));
            }
            index += 1;
        }
        next
    }
}

fn valid(raw: u32, bytes: bool) -> bool {
    raw > 0 && raw < if bytes { 1 << 20 } else { 1 << 8 }
}
