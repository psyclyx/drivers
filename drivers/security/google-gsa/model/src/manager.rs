//! A simulated Trusty endpoint sharing firmware ownership with the GSA
//! mailbox model. Commands are decoded independently of the host codec.
//! Only the manager state and memory addresses are tracked.
use crate::Gsa;
use core::num::NonZeroU8;
use google_gsa::Image;
use hw::Kind;
use ipc::Packet;
use sim::{Device, Sim};

/// One-shot manager error.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Report this remote status without executing the operation.
    Reject(u32),
    /// Suppress the next send with a transport error.
    Transport(Kind),
    /// Defer delivery for a fixed number of polls after execution.
    Delay(usize),
    /// Encode a response for a different request.
    Tag,
    /// Truncate the response after execution.
    Short,
    /// Corrupt the state in a successful response.
    State(u32),
}
#[derive(Default)]
struct Processor {
    count: u8,
    state: u32,
    bodies: Vec<u64>,
    busy: usize,
    fault: Option<Fault>,
}

impl Processor {
    fn new(n: NonZeroU8) -> Self {
        Self {
            count: n.get(),
            ..Self::default()
        }
    }
    fn load(&mut self, image: Image, body: u64) -> u32 {
        if self.bodies.len() >= usize::from(self.count) || self.bodies.contains(&body) {
            return 7;
        }
        self.bodies.push(body);
        self.state = if image == Image::Dsp && self.bodies.len() == usize::from(self.count) {
            2
        } else {
            1
        };
        0
    }
    fn execute(&mut self, image: Image, cmd: Option<u32>) -> u32 {
        let loaded = if image == Image::Dsp { 2 } else { 1 };
        let running = loaded + 1;
        let sleeping = loaded + 2;
        match cmd {
            None if self.state < running => {
                self.state = 0;
                self.bodies.clear();
            }
            Some(0) => (),
            Some(1) if self.state == loaded => self.state = running,
            Some(2) if image != Image::Aoc && self.state == running => self.state = sleeping,
            Some(3) if image != Image::Aoc && self.state == sleeping => self.state = running,
            Some(4) if self.state >= loaded => self.state = loaded,
            Some(5) if image == Image::Aoc && self.state == loaded => self.state = running,
            Some(6) if image == Image::Aoc && self.state >= loaded => self.state = loaded,
            _ => return 7,
        }
        0
    }
}

/// Manager state for the three independent services.
pub struct Services {
    dsp: Processor,
    tpu: Processor,
    aoc: Processor,
    /// Accepted packets with their recipient.
    pub log: Vec<(Image, Vec<u8>)>,
}
impl Default for Services {
    fn default() -> Self {
        Self::new(NonZeroU8::MIN)
    }
}
impl Services {
    /// Set the number of DSP images required before start.
    pub fn new(dsp_images: NonZeroU8) -> Self {
        Self {
            dsp: Processor::new(dsp_images),
            tpu: Processor::new(NonZeroU8::MIN),
            aoc: Processor::new(NonZeroU8::MIN),
            log: Vec::new(),
        }
    }
    fn slot(&self, image: Image) -> &Processor {
        match image {
            Image::Dsp => &self.dsp,
            Image::Tpu => &self.tpu,
            Image::Aoc => &self.aoc,
        }
    }
    fn slot_mut(&mut self, image: Image) -> &mut Processor {
        match image {
            Image::Dsp => &mut self.dsp,
            Image::Tpu => &mut self.tpu,
            Image::Aoc => &mut self.aoc,
        }
    }
    /// Native state number as returned on the wire.
    pub fn state(&self, image: Image) -> u32 {
        self.slot(image).state
    }
    /// Physical addresses currently owned by the manager.
    pub fn bodies(&self, image: Image) -> &[u64] {
        &self.slot(image).bodies
    }
    /// Change timing or the response to one request.
    pub fn inject(&mut self, image: Image, fault: Fault) {
        self.slot_mut(image).fault = Some(fault);
    }
    /// Reject the next `count` send attempts with backpressure.
    pub fn busy(&mut self, image: Image, count: usize) {
        self.slot_mut(image).busy = count;
    }
    pub(crate) fn load(&mut self, code: u32, body: u64) -> u32 {
        let image = match code {
            50 => Image::Tpu,
            90 => Image::Aoc,
            240 => Image::Dsp,
            _ => return 1,
        };
        self.slot_mut(image).load(image, body)
    }
    fn exchange(&mut self, image: Image, data: &[u8]) -> Result<Option<Response>, Kind> {
        let command = match data {
            [2, 0, 0, 0] => None,
            [1, 0, 0, 0, lo, m1, m2, hi] => Some(u32::from_le_bytes([*lo, *m1, *m2, *hi])),
            _ => return Err(Kind::Invalid),
        };
        let slot = self.slot_mut(image);
        if slot.busy != 0 {
            slot.busy -= 1;
            return Ok(None);
        }
        let fault = slot.fault.take();
        let mut delay = 0;
        let status = match fault {
            Some(Fault::Transport(e)) => return Err(e),
            Some(Fault::Reject(code)) if code != 0 => code,
            _ => slot.execute(image, command),
        };
        let mut bytes = Vec::with_capacity(12);
        bytes.extend([data[0], 0, 0, 128]);
        bytes.extend(status.to_le_bytes());
        if command.is_some() {
            bytes.extend(slot.state.to_le_bytes());
        }
        match fault {
            Some(Fault::Delay(n)) => delay = n,
            Some(Fault::Tag) => bytes[0] ^= 3,
            Some(Fault::Short) => bytes.truncate(bytes.len() - 1),
            Some(Fault::State(n)) if bytes.len() == 12 => {
                bytes[8..].copy_from_slice(&n.to_le_bytes());
            }
            _ => (),
        }
        self.log.push((image, data.to_vec()));
        Ok(Some(Response { delay, bytes }))
    }
}
struct Response {
    delay: usize,
    bytes: Vec<u8>,
}
/// One simulated TIPC connection. Rebinding drops an old reply while
/// preserving device-side ownership and processor state.
pub struct Endpoint<'a, D = Gsa> {
    sim: &'a Sim<D>,
    owner: fn(&mut D) -> &mut Gsa,
    image: Image,
    reply: Option<Response>,
}
impl<'a> Endpoint<'a> {
    /// Bind to a standalone security processor.
    pub fn new(sim: &'a Sim<Gsa>, image: Image) -> Self {
        Self::bind(sim, |g| g, image)
    }
}
impl<'a, D: Device> Endpoint<'a, D> {
    /// Bind to a security processor within a larger simulation.
    pub fn bind(sim: &'a Sim<D>, owner: fn(&mut D) -> &mut Gsa, image: Image) -> Self {
        Self {
            sim,
            owner,
            image,
            reply: None,
        }
    }
}
impl<D: Device> Packet for Endpoint<'_, D> {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        if self.reply.is_some() {
            return Ok(false);
        }
        self.reply = self.sim.with_device(|d, _| {
            let g = (self.owner)(d);
            if !g.presence.is_present() {
                return Err(Kind::Gone);
            }
            g.services.exchange(self.image, bytes)
        })?;
        Ok(self.reply.is_some())
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        if !self
            .sim
            .with_device(|d, _| (self.owner)(d).presence.is_present())
        {
            return Err(Kind::Gone);
        }
        let Some(response) = self.reply.as_mut() else {
            return Ok(None);
        };
        if response.delay != 0 {
            response.delay -= 1;
            return Ok(None);
        }
        let n = response.bytes.len();
        bytes
            .get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(&response.bytes);
        self.reply = None;
        Ok(Some(n))
    }
}
