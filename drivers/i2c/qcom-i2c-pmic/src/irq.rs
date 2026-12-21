//! Interrupt routing, service and sleep configuration.
//! linux: drivers/mfd/qcom-i2c-pmic.c.
use crate::{
    Error, Fault, Invalid, Result, Retries, Timeouts, Trigger,
    regs::{
        EN_CLR, EN_SET, I2C_INTR_STATUS_PAGE, INT_TEST, INT_TEST_MODE_EN_BIT, INT_TEST_VAL,
        LATCHED_CLR, LATCHED_STS, SET_TYPE,
    },
    wire,
};
use hw::{Diag, Sleep, lifecycle::enter, wait::delay};
use spmi::{Peripheral, Spmi, irq::sense};
// Validate only readable state. Latches can reassert as soon as the
// device accepts a clear, so they cannot confirm a completed write.
async fn verify<const N: usize>(
    b: &mut impl Spmi<Error = Error>,
    h: &(impl Sleep + Diag + ?Sized),
    p: Peripheral,
    reg: u8,
    expected: [u8; N],
) -> Result<()> {
    let mut data = [0; N];
    p.read(b, h, reg, &mut data).await?;
    if data != expected {
        return Err(Fault::IrqConfig.into());
    }
    Ok(())
}
/// One local interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// Upper address byte.
    pub page: u8,
    /// Bit index within the peripheral.
    pub bit: u8,
}

/// Per-output hardware configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IrqConfig<const P: usize> {
    /// Logical slave ID.
    pub sid: u8,
    /// Peripheral pages in summary order.
    pub pages: [u8; P],
    /// Train the STAT pin on handoff using test input zero.
    pub toggle_stat: bool,
    /// Training delay.
    pub timeouts: Timeouts,
    /// Probe and pulse counts.
    pub retries: Retries,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No device state retained.
    New,
    /// Interrupt distribution enabled.
    Active,
    /// Wake mask installed.
    Suspended,
    /// Partially applied update, restore after cancellation.
    Updating,
    /// Firmware settings restored.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Active => Running,
        Suspended => Stopped,
        Updating => Configured,
        Stopped => Stopped,
    }
}
#[derive(Clone, Copy, Default)]
struct Settings {
    sense: [u8; 3],
    enabled: u8,
    wake: u8,
}
/// Nested interrupt domain. The caller masks its parent during changes.
pub struct Interrupts<const P: usize> {
    cfg: IrqConfig<P>,
    summary: Peripheral,
    state: State,
    boot: [Settings; P],
    live: [Settings; P],
    training: bool,
}
impl<const P: usize> Interrupts<P> {
    /// Validate the hardware summary mapping.
    pub fn new(cfg: IrqConfig<P>) -> Result<Self> {
        let summary = Peripheral::new(cfg.sid, I2C_INTR_STATUS_PAGE).ok_or(Invalid::Address)?;
        if !(1..=256).contains(&P)
            || cfg
                .pages
                .iter()
                .enumerate()
                .any(|(i, p)| cfg.pages[..i].contains(p))
            || cfg.toggle_stat && (cfg.retries.pulses == 0 || cfg.timeouts.pulse.is_zero())
        {
            return Err(Invalid::Domain.into());
        }
        Ok(Self {
            cfg,
            summary,
            state: State::New,
            boot: [Settings::default(); P],
            live: [Settings::default(); P],
            training: false,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    fn page(&self, i: usize) -> Peripheral {
        Peripheral::new(self.cfg.sid, self.cfg.pages[i]).expect("validated slave")
    }
    fn index(&self, page: u8) -> Result<usize> {
        self.cfg
            .pages
            .iter()
            .position(|&p| p == page)
            .ok_or_else(|| Invalid::Source.into())
    }
    fn check(&self, s: Source) -> Result<(usize, u8)> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        Ok((
            self.index(s.page)?,
            wire::mask(s.bit).ok_or(Invalid::Source)?,
        ))
    }
    /// Save handoff state. Only retry address NAKs on this read-only pass.
    /// linux: i2c_pmic_determine_initial_status.
    pub async fn start(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        for i in 0..P {
            let p = self.page(i);
            let mut data = [0; 5];
            let mut remaining = self.cfg.retries.probe;
            loop {
                match p.read(b, h, SET_TYPE, &mut data).await {
                    Err(Error::Device(Fault::Bus(i2c::ErrorKind::NoAck))) if remaining != 0 => {
                        remaining -= 1;
                    }
                    r => {
                        r?;
                        break;
                    }
                }
            }
            self.boot[i] = Settings {
                sense: [data[0], data[1], data[2]],
                enabled: data[4],
                wake: 0,
            };
        }
        self.live = self.boot;
        if self.cfg.toggle_stat {
            enter(h, &mut self.state, State::Updating);
            let p = self.page(0);
            p.write(b, h, EN_SET, &[1]).await?;
            verify(b, h, p, EN_SET, [self.live[0].enabled | 1]).await?;
            self.training = true;
            p.write(b, h, INT_TEST, &[INT_TEST_MODE_EN_BIT]).await?;
            for _ in 0..self.cfg.retries.pulses {
                p.write(b, h, INT_TEST_VAL, &[1]).await?;
                delay(h, self.cfg.timeouts.pulse).await;
                p.write(b, h, INT_TEST_VAL, &[0]).await?;
                p.write(b, h, LATCHED_CLR, &[1]).await?;
                delay(h, self.cfg.timeouts.pulse).await;
            }
            self.end_training(b, h).await?;
            verify(b, h, p, EN_SET, [self.live[0].enabled]).await?;
        }
        enter(h, &mut self.state, State::Active);
        Ok(())
    }
    async fn end_training(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        let p = self.page(0);
        p.write(b, h, INT_TEST_VAL, &[0]).await?;
        p.write(b, h, INT_TEST, &[0]).await?;
        p.write(b, h, LATCHED_CLR, &[1]).await?;
        if self.live[0].enabled & 1 == 0 {
            p.write(b, h, EN_CLR, &[1]).await?;
        }
        self.training = false;
        Ok(())
    }
    /// Mask this line during polarity changes, discard stale latches, then
    /// enable it. The wake setting is independent of the runtime mask.
    /// linux: i2c_pmic_sync_type_polarity, i2c_pmic_irq_set_wake.
    pub async fn configure(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
        src: Source,
        trigger: Trigger,
        wake: bool,
    ) -> Result<()> {
        let (i, mask) = self.check(src)?;
        let mut next = self.live[i];
        next.sense = sense(next.sense, src.bit, trigger);
        next.wake = if wake {
            next.wake | mask
        } else {
            next.wake & !mask
        };
        next.enabled |= mask;
        let p = self.page(i);
        enter(h, &mut self.state, State::Updating);
        p.write(b, h, EN_CLR, &[mask]).await?;
        verify(b, h, p, EN_SET, [self.live[i].enabled & !mask]).await?;
        p.write(b, h, SET_TYPE, &next.sense).await?;
        verify(b, h, p, SET_TYPE, next.sense).await?;
        p.write(b, h, LATCHED_CLR, &[mask, mask]).await?;
        verify(b, h, p, EN_SET, [next.enabled]).await?;
        self.live[i] = next;
        enter(h, &mut self.state, State::Active);
        Ok(())
    }
    /// Mask or unmask the runtime IRQ without changing the wake policy.
    pub async fn mask(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
        src: Source,
        masked: bool,
    ) -> Result<()> {
        let (i, bit) = self.check(src)?;
        let old = self.live[i].enabled;
        let next = if masked { old & !bit } else { old | bit };
        if next != old {
            enter(h, &mut self.state, State::Updating);
            self.page(i)
                .write(b, h, if masked { EN_CLR } else { EN_SET }, &[bit])
                .await?;
            verify(b, h, self.page(i), EN_SET, [next]).await?;
            self.live[i].enabled = next;
            enter(h, &mut self.state, State::Active);
        }
        Ok(())
    }
    /// Return enabled latched bits in summary order. The caller can retry
    /// on error because this pass never clears an interrupt.
    /// linux: i2c_pmic_summary_status_handler.
    pub async fn pending(
        &self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<[u8; P]> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        let mut out = [0; P];
        let mut summary = 0;
        for (i, slot) in out.iter_mut().enumerate() {
            let (reg, mask) = wire::summary(i as u8);
            if mask == 1 {
                summary = self.summary.byte(b, h, reg).await?;
            }
            if summary & mask != 0 {
                *slot = self.page(i).byte(b, h, LATCHED_STS).await? & self.live[i].enabled;
            }
        }
        Ok(out)
    }
    /// Write-one-to-clear only the selected latch after child service.
    pub async fn ack(
        &self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
        src: Source,
    ) -> Result<()> {
        let (i, mask) = self.check(src)?;
        self.page(i).write(b, h, LATCHED_CLR, &[mask]).await
    }
    /// Install only wake lines. Defer parent service until resume.
    /// linux: i2c_pmic_suspend.
    pub async fn suspend(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        self.apply(b, h, State::Suspended).await
    }
    /// Replace wake masks with runtime masks. Check pending latches next.
    /// linux: i2c_pmic_resume.
    pub async fn resume(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.apply(b, h, State::Active).await
    }
    /// Recover the last complete runtime configuration after a failed or
    /// interrupted update. Any partially completed STAT test is disabled.
    pub async fn restore(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Updating | State::Active) {
            return Err(Invalid::State.into());
        }
        self.apply(b, h, State::Active).await
    }
    /// Hand control back with original trigger settings and masks.
    pub async fn stop(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        self.apply(b, h, State::Stopped).await
    }
    async fn apply(
        &mut self,
        b: &mut impl Spmi<Error = Error>,
        h: &(impl Sleep + Diag + ?Sized),
        state: State,
    ) -> Result<()> {
        let masks_only = matches!(
            (self.state, state),
            (State::Suspended, State::Active) | (State::Active, State::Suspended)
        );
        enter(h, &mut self.state, State::Updating);
        if self.training {
            self.end_training(b, h).await?;
        }
        for i in 0..P {
            let cfg = if state == State::Stopped {
                self.boot[i]
            } else {
                self.live[i]
            };
            let enable = if state == State::Suspended {
                cfg.wake
            } else {
                cfg.enabled
            };
            let p = self.page(i);
            p.write(b, h, EN_CLR, &[0xff]).await?;
            if !masks_only {
                verify(b, h, p, EN_SET, [0]).await?;
                p.write(b, h, SET_TYPE, &cfg.sense).await?;
                verify(b, h, p, SET_TYPE, cfg.sense).await?;
            }
            if enable != 0 {
                p.write(b, h, EN_SET, &[enable]).await?;
            }
            verify(b, h, p, EN_SET, [enable]).await?;
        }
        enter(h, &mut self.state, state);
        Ok(())
    }
}
