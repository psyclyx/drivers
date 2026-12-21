//! Optional timed PCM sink for an external DMA engine. One burst
//! carries one interleaved audio frame. The caller wires the modeled
//! request line and passes complete bursts to `LinkModel::audio_write`.
//! The synthetic FIFO depth is in words, independent of sample size.
use crate::{LinkModel, r};
use hw::{BusAddr, Instant};
use sim::Ctx;
use std::collections::VecDeque;

const NS: u128 = 1_000_000_000;
pub(super) struct Fifo {
    port: BusAddr,
    capacity: u8,
    start: Option<Instant>,
    acknowledge: Option<Instant>,
    request: bool,
    hz: u32,
    burst: usize,
    frames: u128,
    queue: VecDeque<u8>,
    played: Vec<u8>,
}
impl Fifo {
    pub(super) fn clear(&mut self) {
        self.start = None;
        self.acknowledge = None;
        self.request = false;
        self.queue.clear();
    }
    fn queued(&self) -> usize {
        self.queue.len() / self.burst
    }
    fn requests(&self) -> usize {
        if !self.request {
            return 0;
        }
        (usize::from(self.capacity) * 4 - self.queue.len()) / self.burst
    }
    fn advance(&mut self, now: Instant) -> bool {
        let Some(start) = self.start else {
            return false;
        };
        let elapsed = now.since(start).as_nanos() * u128::from(self.hz) / NS;
        let new = elapsed.saturating_sub(self.frames);
        self.frames = elapsed;
        let ready = usize::try_from(new).unwrap_or(usize::MAX);
        let n = ready.min(self.queued());
        self.played.extend(self.queue.drain(..n * self.burst));
        self.request && n < ready
    }
    // Wake only on possible underflow. Reads, writes and explicit
    // device ticks advance intermediate samples at the same phase.
    fn underrun(&self) -> Option<Instant> {
        let start = self.start?;
        if !self.request {
            return None;
        }
        let at = (self.frames + self.queued() as u128 + 1) * NS;
        let when = u128::from(start.as_nanos()) + at.div_ceil(u128::from(self.hz));
        u64::try_from(when).ok().map(Instant::from_nanos)
    }
}
impl LinkModel {
    /// Connect a FIFO before starting DMA playback. Choose a depth of
    /// 1 to 127 words, at least one complete burst. A new connection
    /// clears captured samples. Omit this for a standalone register test.
    pub fn connect_audio(&mut self, port: BusAddr, words: u8) -> bool {
        if !port.0.is_multiple_of(4)
            || !(1..=127).contains(&words)
            || self.get(r::AUDIO_ENABLE) & 1 != 0
        {
            return false;
        }
        self.pcm = Some(Fifo {
            port,
            capacity: words,
            start: None,
            acknowledge: None,
            request: false,
            hz: 0,
            burst: 4,
            frames: 0,
            queue: VecDeque::new(),
            played: Vec::new(),
        });
        true
    }
    /// Complete bursts requested at this instant. Transfer each burst
    /// once before checking again.
    pub fn audio_requests(&mut self, cx: &Ctx) -> u32 {
        if !self.powered || !self.presence.is_present() {
            return 0;
        }
        self.pcm_update(cx.now());
        self.pcm
            .as_ref()
            .map_or(0, |fifo| fifo.requests().try_into().unwrap())
    }
    /// Offer whole bursts to the fixed FIFO address. Return bytes
    /// accepted, or `None` for an inactive, misrouted or partial transfer.
    /// Excess complete bursts raise AFIFO_OVER and are discarded.
    pub fn audio_write(&mut self, cx: &mut Ctx, port: BusAddr, data: &[u8]) -> Option<usize> {
        if !self.powered || !self.presence.is_present() {
            return None;
        }
        self.pcm_update(cx.now());
        let fifo = self.pcm.as_mut()?;
        if !fifo.request
            || port != fifo.port
            || data.is_empty()
            || !data.len().is_multiple_of(fifo.burst)
        {
            return None;
        }
        let accepted = data.len().min(fifo.requests() * fifo.burst);
        fifo.queue.extend(&data[..accepted]);
        fifo.acknowledge = Some(cx.now());
        if accepted < data.len() {
            self.set(
                r::AUDIO_IRQ,
                self.get(r::AUDIO_IRQ) | r::AudioIrq::OVER.mask(),
            );
        }
        self.pcm_update(cx.now());
        self.arm_audio(cx);
        Some(accepted)
    }
    /// Consumed PCM frames, in FIFO byte order. Call `Sim::tick` or
    /// sample the audio registers to account for elapsed virtual time.
    #[must_use]
    pub fn audio_output(&self) -> &[u8] {
        self.pcm.as_ref().map_or(&[], |f| f.played.as_slice())
    }
    pub(super) fn pcm_update(&mut self, now: Instant) {
        let Some(fifo) = self.pcm.as_mut() else {
            return;
        };
        let under = fifo.advance(now);
        let level = u32::try_from(fifo.queue.len() / 4).unwrap();
        let request = u32::from(fifo.requests() != 0);
        let ack = u32::from(fifo.acknowledge == Some(now));
        self.set(
            r::AUDIO_BUFFER,
            r::Buffer(self.get(r::AUDIO_BUFFER))
                .with(r::Buffer::LEVEL, level)
                .0,
        );
        self.set(
            r::AUDIO_LATENCY,
            r::Latency(self.get(r::AUDIO_LATENCY))
                .with(r::Latency::REQUEST, request)
                .with(r::Latency::ACKNOWLEDGE, ack)
                .0,
        );
        if under {
            self.set(
                r::AUDIO_IRQ,
                self.get(r::AUDIO_IRQ) | r::AudioIrq::UNDER.mask(),
            );
        }
    }
    pub(super) fn pcm_deadline(&self) -> Option<Instant> {
        if self.get(r::AUDIO_IRQ) & r::AudioIrq::UNDER.mask() != 0 {
            return None;
        }
        self.pcm.as_ref()?.underrun()
    }
    fn arm_audio(&self, cx: &mut Ctx) {
        if let Some(next) = self.pcm_deadline() {
            cx.wake_at(next);
        }
    }
    fn pcm_start(&mut self, now: Instant) {
        let hz = self.get(r::MAUD_MASTER);
        let control = r::Audio(self.get(r::AUDIO_CONTROL));
        let burst = control.get(r::Audio::BURST) + 1;
        let channels = r::Buffer(self.get(r::AUDIO_BUFFER)).get(r::Buffer::COUNT) + 1;
        let expected = match control.get(r::Audio::MAPPING) {
            2 if control.get(r::Audio::SIZE) == 0 && channels.is_multiple_of(2) => channels / 2,
            0 => channels,
            _ => 0,
        };
        let Some(fifo) = self.pcm.as_mut() else {
            return;
        };
        if burst != expected || hz == 0 || u32::from(fifo.capacity) < burst || fifo.start.is_some()
        {
            self.errors.push("bad PCM DMA geometry or phase");
            return;
        }
        fifo.hz = hz;
        fifo.burst = usize::try_from(burst * 4).unwrap();
        fifo.frames = 0;
        fifo.start = Some(now);
        fifo.request = true;
    }
    pub(super) fn pcm_control(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        if offset == r::AUDIO_CONTROL.offset {
            if r::Audio(v).is_set(r::Audio::REQUEST) {
                if self.pcm.as_ref().is_some_and(|fifo| !fifo.request) {
                    self.pcm_start(cx.now());
                }
            } else if let Some(fifo) = &mut self.pcm {
                fifo.request = false;
            }
        } else if (offset == r::AUDIO_TIMING.offset && v & 1 == 0)
            || (offset == r::FIFO.offset && r::Fifo(v).is_set(r::Fifo::AUDIO_CLEAR))
        {
            if let Some(fifo) = &mut self.pcm {
                fifo.clear();
            }
        } else if ![
            r::AUDIO_IRQ.offset,
            r::AUDIO_LATENCY.offset,
            r::AUDIO_BUFFER.offset,
        ]
        .contains(&offset)
        {
            return;
        }
        self.pcm_update(cx.now());
        self.arm_audio(cx);
    }
}
