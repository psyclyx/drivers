//! Simulated AFE real-time DMA, watermark notifications and tones.
use super::{
    Answer, BUSY, Ctx, Header, INVALID, Message, Model, NOT_READY, Response, addr, afe, encode,
    half, service, word, words,
};
use hw::{BusAddr, Instant, time::ms};
use q6::{
    Tone,
    afe::{ProxyEvent, Pulse},
};
/// A single tone in progress on an AFE playback device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Playing {
    /// DTMF frequencies, duration and volume.
    pub pulse: Pulse,
    /// Simulated expiry. Continuous tones expire only when stopped.
    pub end: Option<Instant>,
}
impl Model {
    pub(super) fn expire(&mut self, now: Instant) -> Option<Instant> {
        self.tones.retain(|_, t| t.end.is_none_or(|at| at > now));
        self.tones.values().filter_map(|t| t.end).min()
    }
    pub(super) fn tone(&mut self, cx: &mut Ctx, h: Header, b: &[u8]) -> Response<Answer> {
        let port = half(b, 16)?;
        if b.len() != 20
            || h.source.port != 0
            || h.destination.port != 0
            || half(b, 14)? != 1
            || half(b, 18)? != 0
            || port & 1 != 0
        {
            return Err(INVALID);
        }
        if !self.running.contains(&port) {
            return Err(NOT_READY);
        }
        let (duration, end) = match addr(b, 0)? {
            0 => {
                self.tones.remove(&port);
                return Ok(Answer::Basic);
            }
            u64::MAX => (u16::MAX, None),
            n @ 1..=65_534 => (n as u16, Some(cx.now() + ms(n))),
            _ => return Err(INVALID),
        };
        let tone = Tone {
            low: half(b, 10)?,
            high: half(b, 8)?,
        };
        if tone.symbol().is_none() {
            return Err(INVALID);
        }
        let pulse = Pulse {
            tone,
            duration,
            gain: half(b, 12)?,
        };
        self.tones.insert(port, Playing { pulse, end });
        if let Some(at) = end {
            cx.wake_at(at);
        }
        Ok(Answer::Basic)
    }
    /// Emit a status notification if the AP subscribed to this port.
    /// Watermarks are injected by tests as the FIFO is independent of
    /// the modeled shared DMA ring.
    pub fn proxy_status(&mut self, port: u16, event: ProxyEvent) -> bool {
        if !self.proxies.contains(&port) {
            return false;
        }
        let code = match event {
            ProxyEvent::Start => 0,
            ProxyEvent::Stop => 1,
            ProxyEvent::Low => 2,
            ProxyEvent::High => 3,
        };
        let request = Header::adsp(service::AFE, 1, 1, 0, 0);
        let h = Header {
            kind: Message::Event,
            ..request.response(afe::AFE_EVENT_RT_PROXY_PORT_STATUS)
        };
        self.replies
            .push_back(encode(h, &words(&[u32::from(port) | (code << 16)])));
        true
    }
    pub(super) fn subscribe(&mut self, h: Header, b: &[u8]) -> Response<Answer> {
        let port = half(b, 0)?;
        let enable = h.opcode == afe::AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER;
        let addr = u16::from(enable);
        if h.source.port != addr
            || h.destination.port != addr
            || b.len() != 4
            || half(b, 2)? != 0
            || !(0x2000..=0x2002).contains(&port)
        {
            return Err(INVALID);
        }
        if enable {
            if !self.proxies.insert(port) {
                return Err(BUSY);
            }
            if self.running.contains(&port) {
                self.proxy_status(port, ProxyEvent::Start);
            }
        } else if !self.proxies.remove(&port) {
            return Err(NOT_READY);
        }
        Ok(Answer::Basic)
    }
    pub(super) fn proxy_dma(&mut self, cx: &mut Ctx, h: Header, b: &[u8]) -> Response<Answer> {
        let port = half(b, 0)?;
        let read = h.opcode == afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2;
        if b.len() != 20
            || h.source.port != 0
            || half(b, 2)? != 0
            || read != (port & 1 == 0)
            || h.destination.port != if read { port } else { 0 }
        {
            return Err(INVALID);
        }
        if !self.running.contains(&port) || !self.proxies.contains(&port) {
            return Err(NOT_READY);
        }
        let cfg = self.configured.get(&port).ok_or(NOT_READY)?;
        let address = addr(b, 4)?;
        let size = word(b, 16)?;
        if !address.is_multiple_of(32) || size != u32::from(half(cfg, 8)?) {
            return Err(INVALID);
        }
        self.range(service::AFE, word(b, 12)?, address, size)?;
        if read {
            cx.write(BusAddr(address), &self.capture_bytes(size as usize));
        } else {
            let mut data = vec![0; size as usize];
            cx.read(BusAddr(address), &mut data);
            self.output.extend_from_slice(&data);
        }
        Ok(Answer::Basic)
    }
}
pub(super) fn timing(port: u16, b: &[u8]) -> Response<()> {
    let channels = half(b, 20)?;
    let frame = half(b, 8)?;
    if !(0x2000..=0x2003).contains(&port)
        || word(b, 0)? != 1
        || half(b, 4)? != 16
        || half(b, 6)? > 1
        || frame == 0
        || !(1..=8).contains(&channels)
        || !frame.is_multiple_of(2 * channels)
        || half(b, 10)? == 0
        || !matches!(word(b, 16)?, 8000 | 16_000 | 48_000)
        || half(b, 22)? != 0
        || b[24..].iter().any(|&v| v != 0)
    {
        return Err(INVALID);
    }
    Ok(())
}
