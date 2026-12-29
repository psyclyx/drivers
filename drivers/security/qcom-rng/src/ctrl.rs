//! Firmware handoff, optional register programming and FIFO reads.
//! linux: msm_rng_enable_hw, msm_rng_direct_read, qrng_get_random.
use crate::{
    Error, Fault, Invalid, Result, Wait,
    regs::{
        MAX_HW_FIFO_DEPTH, PRNG_CONFIG_OFFSET, PRNG_DATA_OUT_OFFSET, PRNG_HW_ENABLE,
        PRNG_LFSR_CFG_OFFSET, PRNG_STATUS_DATA_AVAIL, PRNG_STATUS_OFFSET,
    },
    wire,
};
use hw::{
    Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
/// Configuration ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Firmware-owned, only status and FIFO are accessible.
    Firmware,
    /// Full register aperture.
    Host,
}

/// What feeds the FIFO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Pseudorandom generator. Zero is a value like any other, and one
    /// deadline covers the whole read. linux: msm_rng_direct_read.
    Prng,
    /// True random source. A zero word is a fault, and each word has its
    /// own deadline. linux: qcom_rng_read.
    Trng,
}

/// Per-call deadline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for available data across the whole read, or for each word of
    /// a [`Source::Trng`].
    pub data: Bound,
}

impl Timeouts {
    /// linux: RETRY_MAX_CNT * RETRY_DELAY_INTERVAL.
    pub const LINUX: Self = Self {
        data: Bound::new(us(500 * 6), us(6)),
    };
    /// linux: drivers/crypto/qcom-rng.c, qcom_rng_read.
    pub const TRNG: Self = Self {
        data: Bound::new(ms(10), us(200)),
    };
}
/// Aperture and timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Access policy.
    pub access: Access,
    /// Meaning of the data.
    pub source: Source,
    /// Read timing.
    pub timeouts: Timeouts,
}

impl Config {
    /// qcom,no-qrng-config.
    pub const HOLI: Self = Self {
        access: Access::Firmware,
        source: Source::Prng,
        timeouts: Timeouts::LINUX,
    };
    /// `qcom,trng`, as `rng@10c3000` of SM8850. Firmware owns the setup.
    pub const TRNG: Self = Self {
        access: Access::Firmware,
        source: Source::Trng,
        timeouts: Timeouts::TRNG,
    };
    /// Full register mapping, Linux configuration sequence.
    pub const MSM: Self = Self {
        access: Access::Host,
        source: Source::Prng,
        timeouts: Timeouts::LINUX,
    };
}
/// Handoff state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Detected {
    /// Restricted interface.
    Firmware,
    /// Already running under host control.
    Enabled,
    /// Original register values for restoration.
    Disabled {
        /// Prior PRNG_CONFIG.
        control: u32,
        /// Prior PRNG_LFSR_CFG.
        lfsr: u32,
    },
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No I/O.
    New,
    /// Programming or restoring clocks.
    Changing,
    /// FIFO attached.
    Running,
    /// Configuration released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Running => Running,
        Stopped => Stopped,
    }
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn set(m: &impl Mmio, h: &(impl Barrier + ?Sized), r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    h.fence(Fence::Full);
    if read(m, r)? != v {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
/// Exclusive FIFO consumer. No generated output is retained here.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    detected: Option<Detected>,
}
impl<M: Mmio> Controller<M> {
    /// Attach without reading the device.
    pub const fn new(m: M, cfg: Config) -> Self {
        Self {
            m,
            cfg,
            state: State::New,
            detected: None,
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Handoff record, including settings to restore after a partial start.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Confirm the status register is accessible. Only initialize a
    /// disabled, host-owned source. linux: msm_rng_enable_hw.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        read(&self.m, PRNG_STATUS_OFFSET)?;
        let boot = match self.cfg.access {
            Access::Firmware => Detected::Firmware,
            Access::Host => {
                let control = read(&self.m, PRNG_CONFIG_OFFSET)?;
                if control & PRNG_HW_ENABLE != 0 {
                    Detected::Enabled
                } else {
                    Detected::Disabled {
                        control,
                        lfsr: read(&self.m, PRNG_LFSR_CFG_OFFSET)?,
                    }
                }
            }
        };
        self.detected = Some(boot);
        if let Detected::Disabled { control, lfsr } = boot {
            enter(h, &mut self.state, State::Changing);
            set(&self.m, h, PRNG_LFSR_CFG_OFFSET, wire::clocks(lfsr))?;
            set(&self.m, h, PRNG_CONFIG_OFFSET, wire::enable(control))?;
        }
        enter(h, &mut self.state, State::Running);
        Ok(boot)
    }
    #[inline]
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Consume one word only when available. All ones is a valid payload.
    /// Check the status register again if data resembles a removed bus.
    /// A [`Source::Trng`] that delivers zero is at fault.
    #[inline]
    pub fn try_word(&mut self) -> Result<Option<u32>> {
        self.running()?;
        if read(&self.m, PRNG_STATUS_OFFSET)? & PRNG_STATUS_DATA_AVAIL == 0 {
            return Ok(None);
        }
        let word = self.m.read(PRNG_DATA_OUT_OFFSET);
        if word == u32::MAX {
            read(&self.m, PRNG_STATUS_OFFSET)?;
        }
        if word == 0 && self.cfg.source == Source::Trng {
            return Err(Fault::Zero.into());
        }
        Ok(Some(word))
    }
    /// Drain available whole words, stopping after at most one FIFO depth.
    /// Return the byte count initialized. A short tail is left untouched.
    #[inline]
    pub fn try_read(&mut self, out: &mut [u8]) -> Result<usize> {
        self.running()?;
        let mut bytes = 0;
        for chunk in out
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .take(MAX_HW_FIFO_DEPTH)
        {
            let Some(word) = self.try_word()? else {
                break;
            };
            *chunk = word.to_le_bytes();
            bytes += 4;
        }
        Ok(bytes)
    }
    async fn collect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        out: &mut [u8],
        partial: bool,
    ) -> Result<usize> {
        self.running()?;
        if out.is_empty() {
            return Ok(0);
        }
        let mut wait = Paced::start(h, Wait::Data, self.cfg.timeouts.data);
        let mut done = 0;
        for chunk in out.chunks_mut(4) {
            if done != 0 && self.cfg.source == Source::Trng {
                wait = Paced::start(h, Wait::Data, self.cfg.timeouts.data);
            }
            let word = loop {
                if let Some(value) = self.try_word()? {
                    break value;
                }
                if let Err(e) = wait.not_yet(0u32).await {
                    if partial && done != 0 {
                        return Ok(done);
                    }
                    return Err(e.into());
                }
            };
            chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
            done += chunk.len();
        }
        Ok(wait.ready(done))
    }
    /// Wait for whole words. A timeout after progress yields a short read.
    /// A request smaller than one word consumes nothing.
    pub async fn read(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        out: &mut [u8],
    ) -> Result<usize> {
        let n = wire::whole(out.len());
        self.collect(h, &mut out[..n], true).await
    }
    /// Fill the entire destination or return an error. A final partial
    /// word is supported. Discard the output on error or cancellation.
    pub async fn fill(&mut self, h: &(impl Sleep + Diag + ?Sized), out: &mut [u8]) -> Result<()> {
        self.collect(h, out, false).await?;
        Ok(())
    }
    /// Return only a source we enabled to its inherited state. Retryable.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::Stopped | State::New) {
            return Ok(());
        }
        if let Some(Detected::Disabled { control, lfsr }) = self.detected {
            enter(h, &mut self.state, State::Changing);
            set(&self.m, h, PRNG_CONFIG_OFFSET, control)?;
            set(&self.m, h, PRNG_LFSR_CFG_OFFSET, lfsr)?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
