//! Pin control and the way back from deep sleep.
//! linux: drivers/irqchip/qcom-pdc.c.
use crate::{
    Error, Invalid, Parent, Pin, Range, Result, Trigger, Wait,
    regs::{IRQ_CFG, IRQ_ENABLE_BANK, PDC_VERSION, Pin as Cfg, SPI_CFG, VERSION_3_2},
    wire::{SM8850, find},
};
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Platform description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Pins that lead to the GIC.
    pub ranges: &'static [Range],
    /// Bytes of the SPI configuration window.
    pub spi_size: usize,
    /// Bound for a restored pin to read back. Linux has none.
    pub restore: Bound,
}
impl Config {
    /// `interrupt-controller@b220000` of SM8850.
    pub const SM8850: Self = Self {
        ranges: SM8850,
        spi_size: 0xf4,
        restore: Bound::new(ms(1), us(5)),
    };
    /// The pin with this number, if it leads to the GIC. A GPIO without
    /// one cannot wake the system. linux: get_pin_region.
    #[must_use]
    pub fn pin(&self, index: u8) -> Option<Pin> {
        find(self.ranges, index)
    }
}
/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    New,
    /// Pins can be used.
    Ready,
    /// Pins are being restored, or a restore was dropped.
    Restoring,
    /// All pins off.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Ready => Running,
        Restoring => Configured,
        Stopped => Stopped,
    }
}
/// What the owner of the GIC has to do after [`Controller::configure`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use = "the interrupt at the GIC needs the same trigger"]
pub struct Change {
    /// Trigger of [`Pin::intid`].
    pub parent: Parent,
    /// The new polarity may have raised the interrupt. Clear its pending
    /// state before it is unmasked.
    pub clear: bool,
}

/// One client region of the PDC, with its SPI configuration window.
pub struct Controller<M> {
    m: M,
    spi: M,
    cfg: Config,
    state: State,
    version: u32,
    // What a deep sleep forgets.
    triggers: [Option<Trigger>; 256],
    enabled: [u32; 8],
}
impl<M: Mmio> Controller<M> {
    /// Attach without an access.
    pub const fn new(m: M, spi: M, cfg: Config) -> Self {
        Self {
            m,
            spi,
            cfg,
            state: State::New,
            version: 0,
            triggers: [None; 256],
            enabled: [0; 8],
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Hardware version, 0 before [`Self::start`].
    pub const fn version(&self) -> u32 {
        self.version
    }
    // A bank with all bits set can be real, the version cannot.
    fn read(&self, w: &M, r: Reg<u32>) -> Result<u32> {
        let v = w.read(r);
        if v == u32::MAX && self.m.read(PDC_VERSION) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(v)
    }
    fn pin(&self, pin: Pin) -> Result<(Reg<Cfg>, Cfg)> {
        let r = IRQ_CFG.at(usize::from(pin.index), 4);
        match self.m.read(r) {
            Cfg(u32::MAX) => Err(Error::Gone),
            v => Ok((r, v)),
        }
    }
    // linux: __pdc_enable_intr.
    fn forward(&self, pin: Pin, on: bool) -> Result<()> {
        if self.version < VERSION_3_2 {
            let (word, bit) = pin.enable_bit();
            let r = IRQ_ENABLE_BANK.at(word, 4);
            let v = self.read(&self.m, r)?;
            self.m.write(r, if on { v | bit } else { v & !bit });
        } else {
            let (r, v) = self.pin(pin)?;
            self.m.write(r, v.with(Cfg::ENABLE, u32::from(on)));
        }
        Ok(())
    }
    fn off(&mut self) -> Result<()> {
        for range in self.cfg.ranges {
            for i in 0..range.count {
                let index = range.pin.checked_add(i);
                if let Some(pin) = index.and_then(|i| self.cfg.pin(i)) {
                    self.forward(pin, false)?;
                }
            }
        }
        self.enabled = [0; 8];
        Ok(())
    }
    /// Read the version and turn all pins off. Their triggers stay as
    /// they are. linux: qcom_pdc_init, pdc_setup_pin_mapping.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.version = match self.m.read(PDC_VERSION) {
            u32::MAX => return Err(Error::Gone),
            v => v,
        };
        self.off()?;
        self.triggers = [None; 256];
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Turn all pins off.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopped);
        self.off()
    }
    fn ready(&self) -> Result<()> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Set the trigger of a pin. The interrupt must be masked at the GIC,
    /// and the answer applied there before it is unmasked.
    /// linux: qcom_pdc_gic_set_type.
    pub fn configure(&mut self, pin: Pin, trigger: Trigger) -> Result<Change> {
        self.ready()?;
        let (word, bit) = pin.spi_bit();
        if word >= self.cfg.spi_size / 4 {
            return Err(Invalid::Window.into());
        }
        let (r, old) = self.pin(pin)?;
        let new = old.with(Cfg::TYPE, trigger as u32);
        self.m.write(r, new);
        self.triggers[usize::from(pin.index)] = Some(trigger);
        let parent = trigger.parent();
        let r = SPI_CFG.at(word, 4);
        let v = self.read(&self.spi, r)?;
        self.spi.write(
            r,
            match parent {
                Parent::Level => v | bit,
                Parent::Edge => v & !bit,
            },
        );
        Ok(Change {
            parent,
            clear: old != new,
        })
    }
    /// Forward the pin to the GIC, or stop doing so. Call it before the
    /// same change at the GIC. linux: qcom_pdc_gic_enable,
    /// qcom_pdc_gic_disable.
    pub fn enable(&mut self, pin: Pin, on: bool) -> Result<()> {
        self.ready()?;
        if on && self.triggers[usize::from(pin.index)].is_none() {
            return Err(Invalid::Trigger.into());
        }
        self.forward(pin, on)?;
        let (word, bit) = pin.enable_bit();
        if on {
            self.enabled[word] |= bit;
        } else {
            self.enabled[word] &= !bit;
        }
        Ok(())
    }
    /// Write all pins again after a sleep that lost them. Can be repeated
    /// if it was dropped. The configuration of the SPIs survives, as in
    /// Linux. linux: pdc_resume.
    pub async fn restore<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Restoring) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Restoring);
        for index in 0..=u8::MAX {
            let Some(trigger) = self.triggers[usize::from(index)] else {
                continue;
            };
            let Some(pin) = self.cfg.pin(index) else {
                continue;
            };
            let (r, v) = self.pin(pin)?;
            let want = trigger as u32;
            self.m.write(r, v.with(Cfg::TYPE, want));
            wait::until(h, Wait::Restore(index), self.cfg.restore, || {
                match self.pin(pin) {
                    Ok((_, v)) if v.get(Cfg::TYPE) != want => None,
                    r => Some(r),
                }
            })
            .await??;
            let (word, bit) = pin.enable_bit();
            if self.enabled[word] & bit != 0 {
                self.forward(pin, true)?;
            }
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
}
