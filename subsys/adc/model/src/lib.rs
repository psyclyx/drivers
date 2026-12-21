//! Deterministic calibrated ADC with conversion delay and scripted inputs.
#![forbid(unsafe_code)]
use adc::Voltage;
use core::time::Duration;
use hw::{Diag, Kind, Sleep, wait::delay};
use sim::Presence;
use std::collections::VecDeque;
/// Initial electrical levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig<const N: usize> {
    /// Microvolts for each input once the script is drained.
    pub inputs: [u32; N],
    /// Time per conversion.
    pub conversion: Duration,
}
/// A single conversion engine.
pub struct Model<const N: usize> {
    cfg: ModelConfig<N>,
    present: Presence,
    script: VecDeque<(usize, Result<u32, Kind>)>,
    /// Ordered channel requests, including interrupted measurements.
    pub requests: Vec<usize>,
}
impl<const N: usize> Model<N> {
    /// Create a present ADC.
    pub fn new(cfg: ModelConfig<N>) -> Self {
        Self {
            cfg,
            present: Presence::new(0),
            script: VecDeque::new(),
            requests: Vec::new(),
        }
    }
    /// Current electrical levels and conversion timing.
    pub const fn config(&self) -> &ModelConfig<N> {
        &self.cfg
    }
    /// Change one steady input.
    pub fn level(&mut self, channel: usize, uv: u32) -> Result<(), Kind> {
        *self.cfg.inputs.get_mut(channel).ok_or(Kind::Invalid)? = uv;
        Ok(())
    }
    /// Next conversion must select this channel. A mismatched request
    /// returns a protocol error and leaves the expectation pending.
    pub fn push(&mut self, channel: usize, value: Result<u32, Kind>) {
        self.script.push_back((channel, value));
    }
    /// Number of conversions still expected.
    pub fn pending(&self) -> usize {
        self.script.len()
    }
    /// Subsequent requests report surprise removal.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
}
impl<B: ?Sized, const N: usize> Voltage<B> for Model<N> {
    type Channel = usize;
    type Error = Kind;
    async fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        h: &H,
        channel: usize,
    ) -> Result<u32, Kind> {
        self.requests.push(channel);
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        let level = *self.cfg.inputs.get(channel).ok_or(Kind::Invalid)?;
        if self
            .script
            .front()
            .is_some_and(|(expected, _)| *expected != channel)
        {
            return Err(Kind::Invalid);
        }
        delay(h, self.cfg.conversion).await;
        self.script.pop_front().map_or(Ok(level), |(_, v)| v)
    }
}
