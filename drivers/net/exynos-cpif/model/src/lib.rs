//! Samsung modem-side shared memory peer.
//!
//! Reads real AP mailbox, image, queue and capability publications
//! through [`sim::Ctx`]. IRQ sampling and acknowledgement are separate.
//! Shared RAM persists if the link is lost.
#![forbid(unsafe_code)]

pub mod fixture;
use core::time::Duration;
use cpif::{Command, Flags, Header, Interrupt, Layout, Mode, Plan, Sequence};
use exynos_cpif::{
    Config, Lane, Pair, Signal, Source,
    boot::{self, Image},
};
use hw::{BusAddr, Instant};
use sim::{Ctx, Device, Presence, Width};

/// Bus and negotiation settings for one peer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Expected shared-memory layout.
    pub link: Config,
    /// IPC DMA base.
    pub base: BusAddr,
    /// Length of the IPC mapping.
    pub bytes: u32,
    /// Optional ROM control area.
    pub msi: Option<BusAddr>,
    /// Features returned to the host.
    pub caps: [u32; 2],
    /// Time between an accepted image and its stage bits.
    pub delay: Duration,
}
/// One-shot peer failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Drop an image acknowledgement.
    Stall,
    /// Replace the next ROM stage indication.
    Stage(u32),
    /// Reject a link signal before reading shared memory.
    Asleep,
    /// Replace the next published CP capability words.
    Capabilities([u32; 2]),
    /// Corrupt the next RX frame prefix.
    Sync,
}
/// Model-side failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Peer removed.
    Gone,
    /// Link needs to wake.
    Asleep,
    /// Missing or inconsistent layout.
    Layout,
    /// Invalid AP publication.
    Protocol,
    /// No space for this CP frame.
    Full,
}
/// Captured complete TX frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet {
    /// Actual queue.
    pub lane: Lane,
    /// Parsed wire header.
    pub header: Header,
    /// Payload excluding padding.
    pub body: Vec<u8>,
}
/// CP state.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    operation: Option<(Instant, u32)>,
    fault: Option<Fault>,
    interrupts: u8,
    sequence: [Sequence; 256],
    /// Actual bytes read at ROM doorbell time.
    pub images: Vec<Vec<u8>>,
    /// Delivered signals and any mailbox word.
    pub signals: Vec<(Signal, Option<Interrupt>)>,
    /// Actual CQ captures in consumption order.
    pub packets: Vec<Packet>,
}
impl Model {
    /// Validate expected offsets and mapping sizes.
    pub fn new(cfg: ModelConfig) -> Result<Self, Error> {
        cfg.link.validate(cfg.bytes).map_err(|_| Error::Layout)?;
        if cfg.base.0.checked_add(u64::from(cfg.bytes)).is_none()
            || cfg
                .msi
                .is_some_and(|m| m.0.checked_add(boot::CONTROL as u64).is_none())
        {
            return Err(Error::Layout);
        }
        Ok(Self {
            cfg,
            presence: Presence::new(0),
            operation: None,
            fault: None,
            interrupts: 0,
            sequence: [Sequence::default(); 256],
            images: Vec::new(),
            signals: Vec::new(),
            packets: Vec::new(),
        })
    }
    /// Fixed mapping.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a peer failure.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Halt CP DMA and all interrupts. Shared data persists.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.operation = None;
        self.interrupts = 0;
    }
    fn alive(&self) -> Result<(), Error> {
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Error::Gone)
        }
    }
    fn awake(&mut self) -> Result<(), Error> {
        self.alive()?;
        if self.fault == Some(Fault::Asleep) {
            self.fault = None;
            return Err(Error::Asleep);
        }
        Ok(())
    }
    fn at(&self, offset: u32) -> BusAddr {
        self.cfg.base.offset(u64::from(offset))
    }
    fn word(&self, offset: u32) -> BusAddr {
        self.at(self.cfg.link.map.words.table.base + offset)
    }
    fn pair(&self, lane: Lane) -> Result<Pair, Error> {
        let map = self.cfg.link.map;
        match lane {
            Lane::Formatted => Ok(map.fmt),
            Lane::Raw => Ok(map.raw),
            Lane::Priority => map.priority.ok_or(Error::Layout),
        }
    }
    /// Accept a ROM doorbell by reading the staged DMA image.
    pub fn boot(&mut self, cx: &mut Ctx, image: Image) -> Result<(), Error> {
        self.awake()?;
        if self.operation.is_some() {
            return Err(Error::Protocol);
        }
        let m = self.cfg.msi.ok_or(Error::Layout)?;
        let address = cx.read_u64_le(m.offset(0x14));
        let len = cx.read_u32_le(m.offset(0x1c));
        let offset = u64::from(self.cfg.link.map.raw.buffers).next_multiple_of(65536);
        if len == 0
            || offset + u64::from(len) > u64::from(self.cfg.bytes)
            || address != self.cfg.base.0 + offset
        {
            return Err(Error::Protocol);
        }
        let mut bytes = vec![0; len as usize];
        cx.read(BusAddr(address), &mut bytes);
        self.images.push(bytes);
        cx.write_u32_le(m.offset(0x40), len);
        cx.write_u32_le(m.offset(0x3c), 1);
        let stage = match self.fault {
            Some(Fault::Stall) => {
                self.fault = None;
                return Ok(());
            }
            Some(Fault::Stage(value)) => {
                self.fault = None;
                value
            }
            _ => self
                .cfg
                .link
                .rom
                .and_then(|r| r.done(image))
                .ok_or(Error::Protocol)?,
        };
        let when = cx.now().saturating_add(self.cfg.delay);
        if when == cx.now() {
            cx.write_u32_le(m.offset(0x10), stage);
        } else {
            self.operation = Some((when, stage));
            cx.wake_at(when);
        }
        Ok(())
    }
    /// Write the CP mailbox and assert the message MSI.
    pub fn send(&mut self, cx: &mut Ctx, irq: Interrupt) -> Result<(), Error> {
        self.alive()?;
        cx.write_u32_le(
            self.word(self.cfg.link.map.words.cp_message),
            u32::from(irq.encode()),
        );
        self.interrupts |= 1;
        Ok(())
    }
    /// Assert a CP status interrupt.
    pub fn status(&mut self, cx: &mut Ctx, raw: u32) -> Result<(), Error> {
        self.alive()?;
        cx.write_u32_le(self.word(self.cfg.link.map.words.cp_status), raw);
        self.interrupts |= 2;
        Ok(())
    }
    /// Acknowledge a routed source.
    pub fn ack(&mut self, source: Source) {
        self.interrupts &= if source == Source::Message { !1 } else { !2 };
    }
    /// Check that the CP can follow the host's indirect pointers.
    pub fn check(&self, cx: &Ctx, mode: Mode) -> Result<(), Error> {
        self.alive()?;
        let cfg = &self.cfg.link;
        let map = cfg.map;
        let magic = cfg
            .rx
            .protocol
            .magic(if cfg.magic { mode } else { Mode::Ipc });
        if cx.read_u32_le(self.at(0)) != magic || cx.read_u32_le(self.at(4)) != 1 {
            return Err(Error::Protocol);
        }
        for p in [
            Some(map.words.table),
            map.capabilities,
            map.srinfo.map(|x| x.0),
        ]
        .into_iter()
        .flatten()
        {
            if p.word
                .is_some_and(|off| cx.read_u32_le(self.at(off)) != p.base)
            {
                return Err(Error::Protocol);
            }
        }
        Ok(())
    }
    fn phone(&mut self, cx: &mut Ctx) -> Result<(), Error> {
        self.check(cx, Mode::Boot)?;
        if let Some(p) = self.cfg.link.map.capabilities {
            let caps = if let Some(Fault::Capabilities(value)) = self.fault {
                self.fault = None;
                value
            } else {
                self.cfg.caps
            };
            for (i, v) in caps.into_iter().enumerate() {
                let addr = self.at(p.base + (i as u32) * 8);
                if cx.read_u32_le(addr) != self.cfg.link.caps[i] {
                    return Err(Error::Protocol);
                }
                cx.write_u32_le(addr.offset(4), v);
            }
        }
        self.send(cx, Interrupt::Command(Command::PhoneStart))
    }
    /// Receive a doorbell. INIT_DONE causes capability negotiation
    /// and a PHONE_START response.
    pub fn bell(&mut self, cx: &mut Ctx, signal: Signal) -> Result<Option<Interrupt>, Error> {
        self.awake()?;
        let mut result = None;
        if signal == Signal::Message {
            let word = cx.read_u32_le(self.word(self.cfg.link.map.words.ap_message));
            let irq = Interrupt::decode(word as u16).map_err(|_| Error::Protocol)?;
            match irq {
                Interrupt::Command(Command::InitDone) => self.phone(cx)?,
                Interrupt::Command(Command::InitEnd) => self.check(cx, Mode::Ipc)?,
                _ => {}
            }
            result = Some(irq);
        }
        self.signals.push((signal, result));
        Ok(result)
    }
    /// Inject bytes directly into the RX ring. Used for malformed and
    /// independently generated wire frames.
    pub fn inject_bytes(&mut self, cx: &mut Ctx, lane: Lane, bytes: &[u8]) -> Result<(), Error> {
        self.alive()?;
        let p = self.pair(lane)?;
        let head = cx.read_u32_le(self.at(p.cursors + 8));
        let tail = cx.read_u32_le(self.at(p.cursors + 12));
        if head >= p.rx || tail >= p.rx {
            return Err(Error::Protocol);
        }
        let len = bytes.len() as u64;
        let cap = u64::from(p.rx);
        let free = (u64::from(tail) + cap - u64::from(head) - 1) % cap;
        if len > free {
            return Err(Error::Full);
        }
        let addr = self.at(p.buffers + p.tx);
        let n = bytes.len().min((p.rx - head) as usize);
        cx.write(addr.offset(u64::from(head)), &bytes[..n]);
        if n < bytes.len() {
            cx.write(addr, &bytes[n..]);
        }
        cx.write_u32_le(
            self.at(p.cursors + 8),
            ((u64::from(head) + len) % cap) as u32,
        );
        let flag = if lane == Lane::Formatted {
            Flags::SEND_FMT
        } else {
            Flags::SEND_RAW
        };
        self.send(cx, Interrupt::Data(flag))
    }
    /// Deliver one message with a configurable fragmentation boundary.
    pub fn deliver(
        &mut self,
        cx: &mut Ctx,
        lane: Lane,
        ch: u8,
        body: &[u8],
        limit: u16,
    ) -> Result<(), Error> {
        let plan = Plan::new(
            self.cfg.link.rx,
            ch,
            self.sequence[ch as usize],
            body.len(),
            limit,
        )
        .map_err(|_| Error::Protocol)?;
        if plan.wire_len() >= self.pair(lane)?.rx as usize {
            return Err(Error::Full);
        }
        let mut data = vec![0; plan.wire_len()];
        plan.write(body, &mut data).map_err(|_| Error::Protocol)?;
        if self.fault == Some(Fault::Sync) {
            data[0] = 0;
            self.fault = None;
        }
        self.inject_bytes(cx, lane, &data)?;
        self.sequence[ch as usize] = plan.after();
        Ok(())
    }
    /// Consume all complete TX frames currently published. Verify zero
    /// padding and preserve capture order.
    pub fn collect(&mut self, cx: &mut Ctx, lane: Lane, mode: Mode) -> Result<usize, Error> {
        self.check(cx, mode)?;
        let cfg = &self.cfg.link;
        let alignment = match mode {
            Mode::Boot => cfg.boot,
            Mode::Dump => cfg.dump,
            _ => cfg.tx,
        };
        let layout = Layout {
            alignment,
            ..cfg.rx
        };
        let p = self.pair(lane)?;
        let head = cx.read_u32_le(self.at(p.cursors));
        let tail = cx.read_u32_le(self.at(p.cursors + 4));
        if head >= p.tx || tail >= p.tx {
            return Err(Error::Protocol);
        }
        let len =
            ((u64::from(head) + u64::from(p.tx) - u64::from(tail)) % u64::from(p.tx)) as usize;
        let mut data = vec![0; len];
        let n = len.min((p.tx - tail) as usize);
        if n != 0 {
            cx.read(self.at(p.buffers + tail), &mut data[..n]);
        }
        if n < len {
            cx.read(self.at(p.buffers), &mut data[n..]);
        }
        let mut src = data.as_slice();
        let mut packets = Vec::new();
        while !src.is_empty() {
            let (frame, rest) = cpif::Frame::prefix(layout, src).map_err(|_| Error::Protocol)?;
            let h = frame.header();
            if src[h.frame_len()..h.wire_len()].iter().any(|&v| v != 0) {
                return Err(Error::Protocol);
            }
            packets.push(Packet {
                lane,
                header: h,
                body: frame.body().to_vec(),
            });
            src = rest;
        }
        let count = packets.len();
        self.packets.extend(packets);
        cx.write_u32_le(self.at(p.cursors + 4), head);
        Ok(count)
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.interrupts != 0
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        (0..2).filter(|i| self.interrupts & (1 << i) != 0).collect()
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let (when, stage) = self.operation?;
        if cx.now() < when {
            return Some(when);
        }
        if let Some(msi) = self.cfg.msi {
            cx.write_u32_le(msi.offset(0x10), stage);
        }
        self.operation = None;
        None
    }
}
