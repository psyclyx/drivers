//! Debug clock mux and timed edge counter.
use crate::{Model, Stall};
use hw::{
    Instant,
    time::{tick_duration, us},
};
use qcom_cc::{
    Block,
    meter::{SAMPLE_TICKS_1_MS, SAMPLE_TICKS_27_MS, TCXO_DIV_4_HZ},
    regs::debug::{
        CBCR_ENA, CLR_CNT, CNT_EN, GCC_DEBUG_CBCR, GCC_DEBUG_CLK_CTL, GCC_DEBUG_DIV_CTL,
        MEASURE_CNT, MEASURE_STATUS, XO_DIV4_CBCR, XO_DIV4_TERM_CNT_MASK,
    },
};

/// Mapped bank and optional data source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelConfig {
    /// Existing GCC or DISPCC clock tree.
    Clock(Block),
    /// CPU debug multiplexer.
    Cpu,
    /// MCCC period word.
    Memory {
        /// Clock period in picoseconds.
        period_ps: u32,
    },
}

/// Per-bank fault control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Prevent a hardware indication.
    Stall(Stall),
    /// Ignore writes to this offset.
    Ignore(usize),
    /// Override the next short and long edge counts.
    Counts([u32; 2]),
    /// Remove the register mapping.
    Gone,
    /// Clear transient faults.
    Clear,
}

/// Observed edge counter window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// Global clock mux selector.
    pub selector: u16,
    /// XO ticks.
    pub ticks: u32,
    /// Captured result, including injected counts.
    pub count: u32,
}

/// One GCC debug counter. Set the measured signal after upstream division.
#[derive(Default)]
pub struct Counter {
    /// Post-mux input in hertz. Zero represents a stopped clock.
    pub signal_hz: u64,
    /// Accepted measurements.
    pub samples: Vec<Sample>,
    /// Invalid sequencing attempts.
    pub violations: u32,
    clear: Option<Instant>,
    armed: bool,
    pending: Option<(Instant, u32)>,
    pub(super) counts: Option<[u32; 2]>,
}
impl Model {
    pub(super) fn control(&mut self, now: Instant, word: u32) {
        let ctr = &mut self.counter;
        if word & CLR_CNT != 0 {
            ctr.clear = Some(now);
            ctr.armed = false;
            ctr.pending = None;
            self.poke(MEASURE_STATUS.offset, 0);
            return;
        }
        if let Some(start) = ctr.clear.take() {
            ctr.armed = now.since(start) >= us(1);
            if !ctr.armed {
                ctr.violations += 1;
            }
        }
        if word & CNT_EN == 0 {
            ctr.pending = None;
            return;
        }
        let ticks = word & XO_DIV4_TERM_CNT_MASK;
        if !ctr.armed || !matches!(ticks, SAMPLE_TICKS_1_MS | SAMPLE_TICKS_27_MS) {
            ctr.violations += 1;
            return;
        }
        ctr.armed = false;
        if self.word(GCC_DEBUG_CBCR.offset) & CBCR_ENA == 0
            || self.word(XO_DIV4_CBCR.offset) & CBCR_ENA == 0
            || self.word(GCC_DEBUG_DIV_CTL.offset) & 15 != 0
        {
            self.counter.violations += 1;
            return;
        }
        let selector = (self.word(GCC_DEBUG_CLK_CTL.offset) & 0x3ff) as u16;
        let ctr = &mut self.counter;
        let count = if let Some(pair) = ctr.counts {
            let long = ticks == SAMPLE_TICKS_27_MS;
            if long {
                ctr.counts = None;
            }
            pair[usize::from(long)]
        } else {
            (u128::from(ticks) * u128::from(ctr.signal_hz) / u128::from(TCXO_DIV_4_HZ)) as u32
        } & MEASURE_CNT;
        ctr.samples.push(Sample {
            selector,
            ticks,
            count,
        });
        if self.stall != Some(Stall::Measure) {
            let delay = tick_duration(ticks, TCXO_DIV_4_HZ).unwrap();
            ctr.pending = Some((now.saturating_add(delay), count));
        }
    }
    pub(super) fn counted(&mut self, now: Instant) -> Option<Instant> {
        let (end, value) = self.counter.pending?;
        if now < end {
            return Some(end);
        }
        self.counter.pending = None;
        self.poke(MEASURE_STATUS.offset, (1 << 25) | value);
        None
    }
}
