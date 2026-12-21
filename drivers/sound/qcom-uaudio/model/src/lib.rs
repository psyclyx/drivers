//! Synthetic QMI peer, USB audio resource owner and DSP address space.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{BusAddr, Hal, Kind, Segment};
pub use iommu_model::{Channel, Flush, Space};
use ipc::Datagram;
use qcom_uaudio::{
    Backing, Config, Descriptors, Direction, Format, Platform, Reject, Request, Resources,
    Timeouts, Token, Window, wire,
};
use qmi::Message;
use qrtr::Address;
use sim::Presence;
use std::collections::VecDeque;
use usb::wire::ch9::Speed;

/// Address reported by the simulated router.
pub const PEER: Address = Address::new(3, 0x501);
/// Page size of the synthetic DSP domain.
pub const PAGE: u32 = 4096;
/// USB audio resources in the model use one synthetic controller.
pub const CONFIG: Config = Config {
    peer: PEER,
    controller: Some(2),
    interrupter: 1,
    coherent: true,
    window: Window {
        sid: 7,
        base: 0x1_0000,
        page: PAGE,
    },
    timeouts: Timeouts::LINUX,
};
/// PCM request fixture.
pub const PLAY: Request = Request {
    enable: true,
    token: Token {
        card: 2,
        device: 0,
        direction: Direction::Playback,
    },
    format: Format::S16Le,
    channels: 2,
    rate_hz: 48_000,
    buffer_bytes: 6000,
    interval_us: Some(125),
};

/// Fault and backpressure controls for one queue.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Delay outgoing replies by this many attempts.
    pub busy: usize,
}
/// Standalone coprocessor and socket.
pub struct Model {
    cfg: ModelConfig,
    present: Presence,
    incoming: VecDeque<(Address, Vec<u8>)>,
    /// Unconsumed send backpressure.
    pub busy: usize,
    /// QMI frames received by the selected peer.
    pub received: Vec<Vec<u8>>,
}
impl Model {
    /// Empty peer queue.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            present: Presence::new(0),
            incoming: VecDeque::new(),
            busy: cfg.busy,
            received: Vec::new(),
        }
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Queue a typed USB stream request.
    pub fn post(&mut self, req: Request, transaction: u16) {
        let mut b = [0; wire::REQUEST];
        let n = req.encode(&mut b, transaction).unwrap();
        self.raw(PEER, &b[..n]);
    }
    /// Queue raw data from a chosen sender.
    pub fn raw(&mut self, peer: Address, b: &[u8]) {
        self.incoming.push_back((peer, b.to_vec()));
    }
    /// Decode a received QMI message.
    pub fn reply(&self, index: usize) -> Message<'_> {
        Message::parse(&self.received[index]).unwrap()
    }
    /// Remove the socket.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
}
impl Datagram for Model {
    type Address = Address;
    type Error = Kind;
    fn try_send_to(&mut self, dest: Address, bytes: &[u8]) -> Result<bool, Kind> {
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if dest != PEER {
            return Err(Kind::Invalid);
        }
        if self.busy != 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.received.push(bytes.to_vec());
        Ok(true)
    }
    fn try_recv_from(&mut self, dst: &mut [u8]) -> Result<Option<(Address, usize)>, Kind> {
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        let Some((sender, b)) = self.incoming.front() else {
            return Ok(None);
        };
        dst.get_mut(..b.len())
            .ok_or(Kind::Invalid)?
            .copy_from_slice(b);
        let result = (*sender, b.len());
        self.incoming.pop_front();
        Ok(Some(result))
    }
}
/// Backing with different bus and physical addresses.
pub const fn extent(index: u64, len: u32) -> Backing {
    let offset = index * 4096;
    Backing {
        bus: Segment::new(BusAddr(0x2000_0000 + offset), len),
        physical: 0x1_0000_0000 + offset,
    }
}
/// Audio class descriptor fixture.
pub fn descriptors(capture: bool, feedback: bool) -> Descriptors {
    let control = [9, 36, 1, 0, 1, 9, 0, 1, 1];
    let address = if capture { 0x81 } else { 2 };
    let sync = if capture { 4 } else { 0x83 };
    let mut alt = vec![
        9,
        4,
        if capture { 2 } else { 1 },
        1,
        1 + u8::from(feedback),
        1,
        2,
        0,
        0,
        7,
        36,
        1,
        1,
        3,
        1,
        0,
        11,
        36,
        2,
        1,
        2,
        2,
        16,
        1,
        0x80,
        0xbb,
        0,
        9,
        5,
        address,
        5,
        0xc0,
        0,
        1,
        0,
        if feedback { sync } else { 0 },
    ];
    if feedback {
        alt.extend([7, 5, sync, 17, 4, 0, 1]);
    }
    Descriptors::parse(&control, &alt, address, feedback.then_some(sync), None).unwrap()
}
/// Generate separate ring and buffer extents for a stream.
pub fn resources(token: Token, bytes: u32, feedback: bool) -> Resources {
    let capture = token.direction == Direction::Capture;
    let index = 1 + u64::from(token.card) * 128 + u64::from(capture) * 32;
    Resources {
        slot: (token.card as u8).saturating_add(1),
        speed: Speed::High,
        descriptors: descriptors(capture, feedback),
        event: extent(0, PAGE),
        data: extent(index, PAGE),
        feedback: feedback.then(|| extent(index + 1, PAGE)),
        transfer: extent(index + 2, bytes),
    }
}
/// Host-side test faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Fail to open the interface.
    Prepare,
    /// Return a misaligned DMA backing.
    BadPage,
    /// Change event ring identity for one request.
    BadEvent,
    /// Fail one endpoint stop.
    Stop,
    /// Fail one physical release.
    Release,
}
/// Record USB host transitions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// New stream requested, with first-stream flag.
    Prepare(Token, bool),
    /// Endpoints stopped, with last-stream flag.
    Stop(Token, bool),
    /// Resources freed, with last-stream flag.
    Release(Token, bool),
}
/// Test USB platform owner.
#[derive(Default)]
pub struct Host {
    /// Record of resource events.
    pub log: Vec<Action>,
    /// Enable explicit synchronization.
    pub feedback: bool,
    /// One-shot failure.
    pub fault: Option<Fault>,
    /// Delay before completing USB ownership transitions.
    pub delay: Duration,
}
impl Platform for Host {
    async fn prepare<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        req: Request,
        bytes: u32,
        first: bool,
    ) -> Result<Resources, Reject> {
        self.log.push(Action::Prepare(req.token, first));
        if !self.delay.is_zero() {
            hw::wait::delay(h, self.delay).await;
        }
        if req.rate_hz != 48_000 || req.format != Format::S16Le {
            return Err(Reject::Invalid);
        }
        if req.token.card > 127 || req.token.device != 0 {
            return Err(Reject::NotFound);
        }
        let mut r = resources(req.token, bytes, self.feedback);
        match self.fault {
            Some(Fault::Prepare) => {
                self.fault = None;
                return Err(Reject::Io);
            }
            Some(Fault::BadPage) => {
                self.fault = None;
                r.data.physical += 1;
            }
            Some(Fault::BadEvent) => {
                self.fault = None;
                r.event = extent(0x4000, PAGE);
            }
            _ => {}
        }
        Ok(r)
    }
    async fn quiesce<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        last: bool,
    ) -> Result<(), Kind> {
        self.log.push(Action::Stop(token, last));
        if !self.delay.is_zero() {
            hw::wait::delay(h, self.delay).await;
        }
        if self.fault == Some(Fault::Stop) {
            self.fault = None;
            return Err(Kind::Device);
        }
        Ok(())
    }
    async fn release<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        last: bool,
    ) -> Result<(), Kind> {
        self.log.push(Action::Release(token, last));
        if !self.delay.is_zero() {
            hw::wait::delay(h, self.delay).await;
        }
        if self.fault == Some(Fault::Release) {
            self.fault = None;
            return Err(Kind::Device);
        }
        Ok(())
    }
}
