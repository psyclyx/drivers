//! GPI transfer ring elements and event records. linux:
//! msm_gpi.h, gpi.c gpi_create_i2c_tre and gpi_create_spi_tre.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use dma::gpi::{Notification, Operation, Protocol, Request, Transfer, Tx};
use hw::{BusAddr, ByteSource, Segment};
/// Bytes per transfer or event record.
pub const BYTES: usize = 16;
/// Maximum one-buffer transfer.
pub const MAX_LEN: u32 = 0xff_ffff;
const CHAIN: u32 = 1;
const IEOB: u32 = 1 << 8;
const IEOT: u32 = 1 << 9;
const LINK: u32 = 1 << 11;

/// Check an interval before arithmetic on it.
#[inline]
pub const fn valid(s: Segment) -> bool {
    s.len != 0 && s.len <= MAX_LEN && s.addr.0.checked_add(s.len as u64).is_some()
}
/// Overlap of two validated intervals.
#[inline]
pub(crate) const fn overlap(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
/// Compute SPI word count. QUP packs multiples of a nibble into a
/// continuous bit stream, using a whole number of bytes for other widths.
#[inline]
pub const fn spi_words(bytes: u32, bits: u8) -> Option<u32> {
    if bits < 4 || bits > 32 || bytes > MAX_LEN {
        return None;
    }
    let (n, d) = if bits.is_multiple_of(4) {
        (bytes * 8, bits as u32)
    } else {
        (bytes, (bits as u32).div_ceil(8))
    };
    if !n.is_multiple_of(d) || n / d > MAX_LEN {
        None
    } else {
        Some(n / d)
    }
}
/// Location of a DMA ring cursor. A ring cannot cross a 4 GiB boundary.
#[inline]
pub const fn index(low: u32, base: u32, size: u32) -> Option<u32> {
    if low < base {
        return None;
    }
    let bytes = low - base;
    if bytes & 15 != 0 || bytes >> 4 >= size {
        return None;
    }
    Some(bytes >> 4)
}
/// One 128-bit transfer descriptor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Tre(pub [u32; 4]);
impl Tre {
    /// Descriptor in little-endian DMA byte order.
    #[inline]
    #[must_use]
    pub fn bytes(self) -> [u8; 16] {
        let mut result = [0; 16];
        for (chunk, value) in result.as_chunks_mut::<4>().0.iter_mut().zip(self.0) {
            chunk.copy_from_slice(&value.to_le_bytes());
        }
        result
    }
    /// Direct DMA buffer, interrupt on end of transfer.
    #[inline]
    #[must_use]
    pub const fn buffer(s: Segment) -> Option<Self> {
        if !valid(s) {
            return None;
        }
        Some(Self([
            s.addr.0 as u32,
            (s.addr.0 >> 32) as u32,
            s.len,
            0x0010_0000 | IEOT,
        ]))
    }
    fn tx(src: Tx) -> Result<Self> {
        match src {
            Tx::Split(_) => Err(Invalid::Length.into()),
            Tx::Buffer(s) => Self::buffer(s).ok_or(Invalid::Length.into()),
            Tx::Immediate(i) => {
                let (data, len) = i.parts();
                Ok(Self([
                    data as u32,
                    (data >> 32) as u32,
                    u32::from(len),
                    0x0011_0000 | IEOT,
                ]))
            }
        }
    }
}
/// Interrupt target and expected lengths of this command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Expected {
    pub tx: u32,
    pub rx: u32,
    pub immediate: bool,
    /// Several TX descriptors, whose event count is not documented.
    pub chained: bool,
}
/// One indivisible serial submission. Both channel images are validated
/// before the first descriptor is made visible.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    tx: [Tre; 5],
    count: u8,
    rx: Option<Tre>,
    pub(crate) expected: Expected,
}
impl Plan {
    /// Command and transmit descriptors.
    #[inline]
    pub fn tx(&self) -> &[Tre] {
        &self.tx[..self.count as usize]
    }
    /// Optional linked receive descriptor.
    #[inline]
    pub const fn rx(&self) -> Option<Tre> {
        self.rx
    }
    /// Encode a protocol operation. linux: setup_lock_tre, setup_go_tre,
    /// setup_config0_tre, setup_dma_tre and setup_unlock_tre.
    #[inline]
    pub fn new(protocol: Protocol, req: Request) -> Result<Self> {
        let mut plan = Self {
            tx: [Tre::default(); 5],
            count: 1,
            rx: None,
            expected: Expected {
                tx: 0,
                rx: 0,
                immediate: false,
                chained: false,
            },
        };
        match req {
            Request::Lock => plan.tx[0].0[3] = 0x0030_0000 | IEOB,
            Request::Unlock => plan.tx[0].0[3] = 0x0031_0000 | IEOB,
            Request::Transfer(x) => {
                if x.operation.protocol() != protocol {
                    return Err(Invalid::Protocol.into());
                }
                plan.fill(x)?;
            }
        }
        Ok(plan)
    }
    fn fill(&mut self, x: Transfer) -> Result<()> {
        let div = u32::from(x.clock.divider);
        if div == 0 || div > 0xfff || x.clock.index > 15 {
            return Err(Invalid::Clock.into());
        }
        let clk = (u32::from(x.clock.index) << 16) | div;
        let tx = x.tx.map_or(0, Tx::bytes);
        let rx = x.rx.map_or(0, |s| s.len);
        if x.tx.is_none() && x.rx.is_none() {
            return Err(Invalid::Length.into());
        }
        self.count = 2;
        let mut immediate = false;
        for src in x.tx.iter().flat_map(|t| t.parts()).flatten() {
            // Only the last descriptor of a chain ends the transfer.
            // linux: setup_tx_tre with dma_chain.
            let at = self.count as usize;
            if at > 2 {
                self.tx[at - 1].0[3] = (self.tx[at - 1].0[3] & !IEOT) | CHAIN;
            }
            self.tx[at] = Tre::tx(src)?;
            self.count += 1;
            immediate = matches!(src, Tx::Immediate(_));
        }
        if let Some(dst) = x.rx {
            self.rx = Some(Tre::buffer(dst).ok_or(Error::Invalid(Invalid::Length))?);
            if let Some(s) = x.tx.and_then(Tx::memory)
                && overlap(s, dst)
            {
                return Err(Invalid::Alias.into());
            }
        }
        self.expected = Expected {
            tx,
            rx,
            immediate,
            chained: self.count > 3,
        };
        let op = u32::from(tx != 0) | (u32::from(rx != 0) << 1);
        let (a, b, go, words) = match x.operation {
            Operation::I2c(p) => {
                if p.address > 127 || op == 3 || p.cycle == 0 {
                    return Err(Invalid::Command.into());
                }
                let a = 0x0300_0000
                    | u32::from(p.cycle) << 16
                    | u32::from(p.high) << 8
                    | u32::from(p.low);
                let b = u32::from(p.delay) << 16 | u32::from(p.noise);
                let go = u32::from(p.stretch) << 26 | u32::from(p.address) << 8 | op;
                (a, b, go, rx)
            }
            Operation::Spi(p) => {
                if p.select > 7 {
                    return Err(Invalid::Command.into());
                }
                if !(4..=32).contains(&p.bits) {
                    return Err(Unsupported::Width.into());
                }
                if (op == 3 && tx != rx) || spi_words(tx, p.bits).is_none() {
                    return Err(Invalid::Length.into());
                }
                let words = spi_words(rx, p.bits).ok_or(Error::Invalid(Invalid::Length))?;
                let a = 0x0300_0000
                    | u32::from(p.cpol) << 13
                    | u32::from(p.cpha) << 12
                    | u32::from(p.active_high) << 11
                    | u32::from(p.loopback) << 8
                    | u32::from(p.bits - 4);
                let b = u32::from(p.delay) << 16 | u32::from(p.setup) << 8 | u32::from(p.gap);
                let go = u32::from(p.fragment) << 26 | u32::from(p.select) << 8 | op;
                (a, b, go, words)
            }
            Operation::Uart(p) => {
                if p.command == 0 || p.size > 7 || p.stops > 3 || p.parity > 7 || p.stale > MAX_LEN
                {
                    return Err(Invalid::Command.into());
                }
                let a = 0x0300_0000
                    | u32::from(p.hunt.unwrap_or(0)) << 16
                    | u32::from(p.flags) << 8
                    | u32::from(p.parity) << 5
                    | u32::from(p.stops) << 3
                    | u32::from(p.size);
                let b = u32::from(p.rfr) << 24 | p.stale;
                let go = u32::from(p.hunt.is_some()) << 8 | u32::from(p.command);
                (a, b, go, 0)
            }
        };
        self.tx[0] = Tre([a, b, clk, 0x0022_0000 | CHAIN]);
        let flags = if rx > 0 { LINK } else { 0 } | if tx > 0 { CHAIN } else { IEOB };
        self.tx[1] = Tre([go, 0, words, 0x0020_0000 | flags]);
        Ok(())
    }
}
/// Event descriptor identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reference {
    /// Transfer ring pointer.
    Address(BusAddr),
    /// Ring index of an immediate descriptor.
    Immediate(u16),
}

/// Transfer completion record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransferEvent {
    /// TX zero or RX one.
    pub channel: u8,
    /// Identifying pointer or slot.
    pub reference: Reference,
    /// Byte count.
    pub length: u32,
    /// TCE completion code.
    pub code: u8,
    /// Serial engine status.
    pub status: u16,
    /// Immediate bytes, zero for addressed transfers.
    pub data: u64,
}

/// Device-written event ring element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// DMA transfer.
    Transfer(TransferEvent),
    /// QUP notification.
    Notification(Notification),
    /// Skipped during termination.
    Stale,
}

impl Event {
    /// Decode a record following the ownership read and DMA fence.
    #[inline]
    pub fn decode(s: &(impl ByteSource + ?Sized), off: usize) -> Result<Self> {
        if s.len().saturating_sub(off) < 16 {
            return Err(Invalid::Length.into());
        }
        let last = s.u32_at(off + 12);
        let ty = (last >> 16) as u8;
        if ty == 0xff {
            return Ok(Self::Stale);
        }
        let channel = (last >> 24) as u8;
        if channel > 1 {
            return Err(Fault::Event(last).into());
        }
        let meta = s.u32_at(off + 8);
        if ty == 0x31 {
            return Ok(Self::Notification(Notification {
                channel,
                status: s.u32_at(off),
                timestamp: s.u32_at(off + 4),
                count: meta & MAX_LEN,
            }));
        }
        let payload = s.u64_at(off);
        let (reference, length, data) = match ty {
            0x22 => (Reference::Address(BusAddr(payload)), meta & MAX_LEN, 0),
            0x30 if meta & 15 <= 8 => {
                (Reference::Immediate((meta >> 8) as u16), meta & 15, payload)
            }
            _ => return Err(Fault::Event(last).into()),
        };
        let code = (meta >> 24) as u8;
        if !matches!(code, 1 | 2 | 4 | 16) {
            return Err(Fault::Event(meta).into());
        }
        Ok(Self::Transfer(TransferEvent {
            channel,
            reference,
            length,
            code,
            status: last as u16,
            data,
        }))
    }
}
