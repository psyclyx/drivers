//! Synthetic audio endpoint geometry.
#![allow(dead_code)]
use aoc_audio::{
    Buffer, CaptureConfig, Format, Link, PlaybackConfig, Sample, Service, Timeouts,
    wire::{CaptureParams, Entrypoint, Input, Mode, Pdm, Process},
};
use aoc_audio_model::{Model, ModelConfig};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const BUFFER: Buffer = Buffer {
    bytes: 32,
    period: 8,
};
pub(crate) const FORMAT: Format = Format {
    channels: 2,
    sample: Sample::I16,
    rate_hz: 48_000,
};
pub(crate) const PCM: PlaybackConfig = PlaybackConfig::pcm(Entrypoint {
    channel: 2,
    mode: Mode::Playback,
    format: FORMAT,
    watermark: 0x1234,
    buffer: BUFFER,
});
pub(crate) const PDM: Pdm = Pdm {
    interleave: [Some(3), Some(0), None, None],
};
pub(crate) const MIC: CaptureConfig = CaptureConfig {
    params: CaptureParams {
        format: FORMAT,
        pdm: PDM,
        period_ms: 10,
        periods: 4,
        process: Process::Raw,
    },
    source: Input::Mic,
    ultrasonic: false,
    channel: 6,
    buffer: BUFFER,
};
pub(crate) const fn link(service: Service) -> Link {
    let bound = Bound::new(ms(1), us(100));
    Link::new(
        service,
        Timeouts {
            send: bound,
            reply: bound,
            mode: Bound::new(ms(3), us(100)),
            ..Timeouts::LINUX
        },
    )
}
pub(crate) fn world(service: Service) -> (Sim<FlatRegs>, Link, Model, [u8; 64]) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        link(service),
        Model::new(ModelConfig::new(service)),
        [0; 64],
    )
}
