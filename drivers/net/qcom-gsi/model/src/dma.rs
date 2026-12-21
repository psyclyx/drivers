//! Simulated GPI/GCI producer and event engine.
use super::{Model, Timer};
use hw::{BusAddr, time::tick_duration};
use qcom_gsi::regs::{
    CH_C_CNTXT_0, CH_C_CNTXT_1, CH_C_CNTXT_2, CH_C_CNTXT_4, CNTXT_SRC_IEOB_IRQ, EV_CH_E_CNTXT_1,
    EV_CH_E_CNTXT_2, EV_CH_E_CNTXT_4, EV_CH_E_CNTXT_6, EV_CH_E_CNTXT_8, EV_CH_E_CNTXT_12,
};
use sim::Ctx;
/// A decoded outbound ring element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    /// DMA payload address.
    pub address: BusAddr,
    /// Ring element type.
    pub kind: u8,
    /// Transfer byte count or IPA immediate opcode.
    pub parameter: u16,
    /// Chain and interrupt controls.
    pub flags: u16,
}

/// One completed transmit chain.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Transmission {
    /// Transfer channel.
    pub channel: u8,
    /// Descriptors in wire order.
    pub parts: Vec<Descriptor>,
    /// Concatenated packet fragments.
    pub packet: Vec<u8>,
}

/// Posted receive buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Receive {
    /// Transfer channel.
    pub channel: u8,
    /// DMA destination.
    pub address: BusAddr,
    /// Writable byte count.
    pub capacity: u16,
    /// Transfer address or cookie.
    pub reference: u64,
    /// Coalescing descriptor.
    pub gci: bool,
    /// Generate interrupt.
    pub interrupt: bool,
}

/// One event before DMA publication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Physical channel.
    pub channel: u8,
    /// Transfer address or cookie.
    pub reference: u64,
    /// Reported transfer length.
    pub length: u16,
    /// Virtual coalescing event identifier.
    pub vector: Option<u8>,
    /// Firmware completion class.
    pub code: u8,
    /// Enable event interrupt.
    pub interrupt: bool,
}

impl Model {
    pub(super) fn fetch(&mut self, cx: &mut Ctx, channel: u8, wp: u64) {
        let id = channel as usize;
        let ctx = self.get(CH_C_CNTXT_0.at(id, 128));
        if !matches!(ctx & 7, 2 | 5) {
            return;
        }
        let base = self.pair(CH_C_CNTXT_2.at(id, 128));
        let len = u64::from(self.get(CH_C_CNTXT_1.at(id, 128)));
        assert_eq!(ctx >> 24, 16);
        assert_eq!((ctx >> 20) & 15, 2);
        let cursor = CH_C_CNTXT_4.at(id, 128);
        let mut rp = self.pair(cursor);
        assert!((base..base + len).contains(&wp) && wp.is_multiple_of(16));
        let mut parts = Vec::new();
        let mut packet = Vec::new();
        while rp != wp {
            let a = cx.read_u64_le(BusAddr(rp));
            let b = cx.read_u64_le(BusAddr(rp + 8));
            let kind = (b >> 48) as u8;
            let flags = (b >> 32) as u16;
            let parameter = b as u16;
            if ctx & 8 != 0 {
                parts.push(Descriptor {
                    address: BusAddr(a),
                    kind,
                    parameter,
                    flags,
                });
                match kind {
                    2 => {
                        let n = packet.len();
                        packet.resize(n + usize::from(parameter), 0);
                        cx.read(BusAddr(a), &mut packet[n..]);
                    }
                    3 | 4 => {}
                    _ => panic!("unsupported transfer {kind}"),
                }
                if flags & 1 == 0 {
                    assert_ne!(flags & 0x200, 0);
                    self.tx.push_back(Transmission {
                        channel,
                        parts: core::mem::take(&mut parts),
                        packet: core::mem::take(&mut packet),
                    });
                    self.enqueue(
                        cx,
                        Event {
                            channel,
                            reference: rp,
                            length: 0,
                            code: 2,
                            vector: None,
                            interrupt: flags & 0x400 == 0,
                        },
                    );
                }
            } else {
                let gci = ctx & 7 == 5;
                let (address, capacity, reference) = if gci {
                    assert_eq!(kind, 8);
                    (
                        BusAddr(a & ((1 << 41) - 1)),
                        (a >> 48) as u16,
                        b & ((1 << 40) - 1),
                    )
                } else {
                    assert_eq!(kind, 2);
                    (BusAddr(a), parameter, rp)
                };
                self.rx.push_back(Receive {
                    channel,
                    address,
                    capacity,
                    reference,
                    gci,
                    interrupt: gci || flags & 0x400 == 0,
                });
            }
            rp += 16;
            if rp == base + len {
                rp = base;
            }
            self.set_pair(cursor, rp);
        }
        assert_eq!(parts.len(), 0);
    }
    /// Deposit data into a posted buffer on one channel. Select a nonzero
    /// ordinal to simulate out-of-order GCI completion.
    pub fn deliver(
        &mut self,
        cx: &mut Ctx,
        channel: u8,
        ordinal: usize,
        data: &[u8],
        vector: u8,
    ) -> bool {
        self.page(cx, channel, ordinal, data, vector, true)
    }
    /// Deliver one page. The final page generates EOT and intermediate
    /// pages generate EOB. Oversize data generates an overflow instead.
    pub fn page(
        &mut self,
        cx: &mut Ctx,
        channel: u8,
        ordinal: usize,
        data: &[u8],
        vector: u8,
        end: bool,
    ) -> bool {
        if channel >= 32
            || !matches!(
                (self.get(CH_C_CNTXT_0.at(usize::from(channel), 128)) >> 20) & 15,
                2 | 5
            )
        {
            return false;
        }
        let Some((index, _)) = self
            .rx
            .iter()
            .enumerate()
            .filter(|(_, r)| r.channel == channel)
            .nth(ordinal)
        else {
            return false;
        };
        let Some(buffer) = self.rx.remove(index) else {
            return false;
        };
        let n = data.len().min(usize::from(buffer.capacity));
        cx.write(buffer.address, &data[..n]);
        self.enqueue(
            cx,
            Event {
                channel,
                reference: buffer.reference,
                length: n as u16,
                vector: buffer.gci.then_some(vector),
                code: if n != data.len() {
                    3
                } else if end {
                    2
                } else {
                    4
                },
                interrupt: buffer.interrupt,
            },
        );
        true
    }
    fn enqueue(&mut self, cx: &mut Ctx, e: Event) {
        if self.defer {
            self.deferred.push_back(e);
        } else {
            self.post(cx, e);
        }
    }
    /// Resolve the transfer channel's assigned event queue and post an entry.
    pub fn post(&mut self, cx: &mut Ctx, e: Event) {
        let ring = (self.get(CH_C_CNTXT_0.at(e.channel as usize, 128)) >> 14) & 31;
        self.post_to(cx, ring as u8, e);
    }
    /// Publish an event to a specific ring, including a deliberately
    /// mismatched channel or completion pointer.
    pub fn post_to(&mut self, cx: &mut Ctx, ring: u8, e: Event) {
        let id = ring as usize;
        let base = self.pair(EV_CH_E_CNTXT_2.at(id, 128));
        let len = u64::from(self.get(EV_CH_E_CNTXT_1.at(id, 128)));
        let cursor = EV_CH_E_CNTXT_4.at(id, 128);
        let addr = self.pair(cursor);
        let wp = self.pair(EV_CH_E_CNTXT_6.at(id, 128));
        assert_ne!(addr, wp, "event ring overrun");
        let mut bytes = [0; 16];
        bytes[..8].copy_from_slice(&e.reference.to_le_bytes());
        bytes[8..10].copy_from_slice(&e.length.to_le_bytes());
        bytes[10] = e.vector.unwrap_or(0);
        bytes[11] = e.code;
        bytes[14] = if e.vector.is_some() { 0x28 } else { 0x22 };
        bytes[15] = e.channel;
        cx.write(BusAddr(addr), &bytes);
        let next = if addr + 16 == base + len {
            base
        } else {
            addr + 16
        };
        self.set_pair(cursor, next);
        let update = self.pair(EV_CH_E_CNTXT_12.at(id, 128));
        if update != 0 {
            cx.write_u64_le(BusAddr(update), next);
        }
        if !e.interrupt {
            return;
        }
        let word = self.get(EV_CH_E_CNTXT_8.at(id, 128));
        let threshold = (word >> 16) as u8;
        let ticks = word & 0xffff;
        let timer = &mut self.timer[id];
        timer.count = timer.count.saturating_add(1);
        if ticks == 0 || timer.count >= threshold {
            *timer = Timer::default();
            self.raise(CNTXT_SRC_IEOB_IRQ, 1 << id);
        } else if timer.expires.is_none() {
            let at = cx
                .now()
                .saturating_add(tick_duration(ticks, 32768).unwrap());
            timer.expires = Some(at);
            cx.wake_at(at);
        }
    }
}
