//! Synchronous mux, pad and GPIO service.
use crate::{
    Error, Fault, Invalid, Pin, Result, Unsupported,
    regs::{
        GPIO_CFG, GPIO_IN_OUT, GPIO_INTR_CFG, GPIO_INTR_STATUS, SDC1_CTL, SDC1_RCLK_CTL, SDC2_CTL,
        UFS_RESET_CTL, UFS_RESET_IO, WAKE_ENABLE,
    },
    wire,
};
use gpio::{Bias, Gpio, Trigger};
use hw::{Mmio, Reg};

/// GPIO mode or alternate function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode<'a> {
    /// Input, OE clear.
    Input,
    /// Output with initial physical level.
    Output(bool),
    /// Exact Holi function name. This selects the mux only. Use `"gpio"`
    /// to return to GPIO with the previous output enable setting.
    Function(&'a str),
}
/// Selected pad fields. A missing field retains its previous value.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings<'a> {
    /// A mux or direction change also masks the interrupt.
    pub mode: Option<Mode<'a>>,
    /// Bias applied in the selected function.
    pub bias: Option<Bias>,
    /// Drive strength in milliamps, even values from 2 through 16.
    pub drive_ma: Option<u8>,
}

impl Settings<'_> {
    fn target(self, m: &impl Mmio, pin: Pin) -> Result<(u32, u32)> {
        let (mux, enable) = match self.mode {
            None => (None, None),
            Some(Mode::Input) => (Some(0), Some(false)),
            Some(Mode::Output(_)) => (Some(0), Some(true)),
            Some(Mode::Function(name)) => (Some(pin.mux(name)?), None),
        };
        let strength = self.drive_ma.map(drive).transpose()?;
        let old = read(m, reg(GPIO_CFG, pin))?;
        Ok((old, wire::patch(old, mux, self.bias, strength, enable)))
    }
}

/// Pads with shared pull and drive registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pad {
    /// eMMC return clock, pull only.
    EmmcRclk,
    /// eMMC CLK.
    EmmcClk,
    /// eMMC CMD.
    EmmcCmd,
    /// eMMC DAT.
    EmmcData,
    /// SD CLK.
    SdClk,
    /// SD CMD.
    SdCmd,
    /// SD DAT.
    SdData,
    /// UFS reset.
    UfsReset,
}
/// Pull and drive fields for one storage pad.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PadSnapshot {
    pad: Pad,
    bits: u32,
}
impl Pad {
    const fn mask(self) -> u32 {
        let (_, p, d) = self.fields();
        (3 << p)
            | if matches!(self, Self::EmmcRclk) {
                0
            } else {
                7 << d
            }
    }
    const fn fields(self) -> (Reg<u32>, u8, u8) {
        match self {
            Self::EmmcRclk => (SDC1_RCLK_CTL, 0, 0),
            Self::EmmcClk => (SDC1_CTL, 13, 6),
            Self::EmmcCmd => (SDC1_CTL, 11, 3),
            Self::EmmcData => (SDC1_CTL, 9, 0),
            Self::SdClk => (SDC2_CTL, 14, 6),
            Self::SdCmd => (SDC2_CTL, 11, 3),
            Self::SdData => (SDC2_CTL, 9, 0),
            Self::UfsReset => (UFS_RESET_CTL, 3, 0),
        }
    }
}
/// Pad state for release or power transitions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    pin: Pin,
    cfg: u32,
    high: bool,
    irq: u32,
}
fn reg(base: Reg<u32>, pin: Pin) -> Reg<u32> {
    base.at(usize::from(pin.number()), 0x1000)
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    Ok(())
}
fn verify(m: &impl Mmio, r: Reg<u32>, mask: u32, expected: u32) -> Result<()> {
    if (read(m, r)? ^ expected) & mask != 0 {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}

fn modify_checked(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    update(m, r, mask, bits)?;
    verify(m, r, mask, bits)
}

// GPIO_CFG bits 0..9 are the static pad fields. Bit 12 is meaningful
// only when the read-only EGPIO_PRESENT flag (bit 11) is set.
fn set_cfg(m: &impl Mmio, pin: Pin, cfg: u32) -> Result<()> {
    let r = reg(GPIO_CFG, pin);
    m.write(r, cfg);
    verify(m, r, 0x3ff | ((cfg & (1 << 11)) << 1), cfg)
}
fn drive(ma: u8) -> Result<u32> {
    wire::drive(ma).ok_or(Error::Invalid(Invalid::Drive(ma)))
}

/// One TLMM owner, without global changes at attach.
pub struct Controller<M> {
    regs: M,
}
impl<M: Mmio> Controller<M> {
    /// Attach to the TLMM mapping.
    pub const fn new(regs: M) -> Self {
        Self { regs }
    }
    /// Snapshot configuration and output latch.
    pub fn save(&self, pin: Pin) -> Result<Snapshot> {
        Ok(Snapshot {
            pin,
            cfg: read(&self.regs, reg(GPIO_CFG, pin))?,
            high: read(&self.regs, reg(GPIO_IN_OUT, pin))? & 2 != 0,
            irq: read(&self.regs, reg(GPIO_INTR_CFG, pin))?,
        })
    }
    /// Restore output level before enabling output, unmask last.
    pub fn restore(&mut self, old: Snapshot) -> Result<()> {
        let p = old.pin;
        self.mask(p)?;
        // Release a live output before restoring its idle latch. When
        // becoming an output, verify the level before enabling the driver.
        if old.cfg & 0x23c == 0x200 {
            self.preload(p, old.high)?;
            set_cfg(&self.regs, p, old.cfg)?;
        } else {
            set_cfg(&self.regs, p, old.cfg)?;
            self.preload(p, old.high)?;
        }
        self.irq_config(p, old.irq, 0xff)
    }
    fn preload(&self, pin: Pin, high: bool) -> Result<()> {
        modify_checked(&self.regs, reg(GPIO_IN_OUT, pin), 2, u32::from(high) << 1)
    }
    /// Select direction or function, bias and 2 to 16 mA drive. Program
    /// the latch before switching to output to avoid a transient pulse.
    pub fn configure(&mut self, pin: Pin, mode: Mode<'_>, bias: Bias, ma: u8) -> Result<()> {
        self.apply(
            pin,
            Settings {
                mode: Some(mode),
                bias: Some(bias),
                drive_ma: Some(ma),
            },
        )
    }
    /// Apply a complete or partial pad request. Selecting a function keeps
    /// the direction and latch. Bias and drive changes leave interrupts alone.
    // linux: msm_pinmux_set_mux and msm_config_group_set.
    pub fn apply(&mut self, pin: Pin, fields: Settings<'_>) -> Result<()> {
        if fields == Settings::default() {
            return Ok(());
        }
        let (_, next) = fields.target(&self.regs, pin)?;
        if fields.mode.is_some() {
            self.mask(pin)?;
        }
        if let Some(Mode::Output(high)) = fields.mode {
            self.preload(pin, high)?;
        }
        set_cfg(&self.regs, pin, next)
    }
    /// Verify the selected pad fields, including the output latch if supplied.
    pub fn matches(&self, pin: Pin, fields: Settings<'_>) -> Result<bool> {
        if fields == Settings::default() {
            return Ok(true);
        }
        let (old, next) = fields.target(&self.regs, pin)?;
        if old != next {
            return Ok(false);
        }
        if let Some(Mode::Output(high)) = fields.mode {
            return Ok((read(&self.regs, reg(GPIO_IN_OUT, pin))? & 2 != 0) == high);
        }
        Ok(true)
    }

    /// Save only this storage pad's pull and drive. UFS reset level
    /// belongs to the storage host's reset sequence.
    pub fn save_pad(&self, pad: Pad) -> Result<PadSnapshot> {
        let (r, _, _) = pad.fields();
        Ok(PadSnapshot {
            pad,
            bits: read(&self.regs, r)? & pad.mask(),
        })
    }
    /// Reapply one pad without rolling back a neighbor's newer settings.
    pub fn restore_pad(&mut self, state: PadSnapshot) -> Result<()> {
        let (r, _, _) = state.pad.fields();
        modify_checked(&self.regs, r, state.pad.mask(), state.bits)
    }
    /// Program a shared storage pad without altering its neighbors.
    /// Pass no drive strength for RCLK.
    pub fn pad(&mut self, pad: Pad, bias: Bias, ma: Option<u8>) -> Result<()> {
        let (r, p, d) = pad.fields();
        let mut mask = 3 << p;
        let mut value = wire::pull(bias) << p;
        if let Some(ma) = ma {
            if pad == Pad::EmmcRclk {
                return Err(Error::Unsupported(Unsupported::Drive));
            }
            value |= drive(ma)? << d;
            mask |= 7 << d;
        }
        modify_checked(&self.regs, r, mask, value)
    }
    /// Dedicated output-only GPIO156. The reset line is active low.
    pub fn ufs_reset(&mut self, asserted: bool) -> Result<()> {
        modify_checked(&self.regs, UFS_RESET_IO, 1, u32::from(!asserted))
    }
    /// Program the local wake gate. The caller handles the associated
    /// wake interrupt at the parent.
    pub fn wake(&mut self, pin: Pin, on: bool) -> Result<()> {
        let (i, mask) = pin.wake().ok_or(Error::Unsupported(Unsupported::Wake))?;
        update(
            &self.regs,
            WAKE_ENABLE.at(i, 4),
            mask,
            if on { mask } else { 0 },
        )
    }
    /// Sample the local wake gate. This reports the TLMM bit only,
    /// independent of IRQ configuration and parent wake routing.
    pub fn wake_enabled(&self, pin: Pin) -> Result<bool> {
        let (i, mask) = pin.wake().ok_or(Error::Unsupported(Unsupported::Wake))?;
        Ok(read(&self.regs, WAKE_ENABLE.at(i, 4))? & mask != 0)
    }
    /// Program the local wake gate and confirm it by a fresh register read.
    /// No cached state is used. On failure retain the pin, keep the parent
    /// masked and retry or restore the original level before sleeping.
    /// linux: msm_gpio_mpm_wake_set.
    pub fn wake_checked(&mut self, pin: Pin, on: bool) -> Result<()> {
        self.wake(pin, on)?;
        if self.wake_enabled(pin)? == on {
            Ok(())
        } else {
            Err(Error::Device(Fault::Wake(pin.number())))
        }
    }
    // linux: pinctrl-holi.c, pinctrl-msm.c msm_gpio_irq_set_type.
    // Bits 7:5 target KPSS, 4 selects raw latching, 3:1 set sense and
    // 0 enables forwarding. Only verify these static control fields.
    fn irq_config(&self, pin: Pin, cfg: u32, mask: u32) -> Result<()> {
        let r = reg(GPIO_INTR_CFG, pin);
        self.regs.write(r, cfg);
        if (read(&self.regs, r)? ^ cfg) & mask != 0 {
            return Err(Error::Device(Fault::Interrupt(pin.number())));
        }
        Ok(())
    }
    /// Route an input to KPSS. Clear stale status before unmasking.
    /// Keep the parent masked on error and retry from a known state.
    pub fn interrupt(&mut self, pin: Pin, t: Trigger) -> Result<()> {
        if read(&self.regs, reg(GPIO_CFG, pin))? & 0x23c != 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        let r = reg(GPIO_INTR_CFG, pin);
        let cfg = wire::interrupt(read(&self.regs, r)?, t);
        self.irq_config(pin, cfg, 0xff)?;
        let status = reg(GPIO_INTR_STATUS, pin);
        update(&self.regs, status, 1, 0)?;
        self.irq_config(pin, cfg | 1, 0xff)
    }
    /// Stop forwarding interrupts and verify the mask. Raw status
    /// remains enabled for edges. An error leaves delivery uncertain.
    pub fn mask(&mut self, pin: Pin) -> Result<()> {
        let r = reg(GPIO_INTR_CFG, pin);
        let old = read(&self.regs, r)?;
        let mask = if old & 0xc == 0 { 0x11 } else { 1 };
        self.irq_config(pin, old & !mask, mask)
    }
    /// Read and acknowledge one pending interrupt.
    pub fn take_irq(&mut self, pin: Pin) -> Result<bool> {
        ack(&self.regs, pin)
    }
    /// Share only the read/ack portion with the interrupt handler.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }
}
impl<M: Mmio> Gpio for Controller<M> {
    type Pin = Pin;
    type Error = Error;
    #[inline]
    fn get(&self, pin: Pin) -> Result<bool> {
        level(&self.regs, pin)
    }
    #[inline]
    fn set(&mut self, pin: Pin, high: bool) -> Result<()> {
        if read(&self.regs, reg(GPIO_CFG, pin))? & 0x23c != 0x200 {
            return Err(Error::Invalid(Invalid::State));
        }
        update(&self.regs, reg(GPIO_IN_OUT, pin), 2, u32::from(high) << 1)
    }
}
impl<M: Mmio> gpio::Interrupt for Controller<M> {
    fn interrupt(&mut self, pin: Pin, t: Trigger) -> Result<()> {
        Controller::interrupt(self, pin, t)
    }
    fn mask(&mut self, pin: Pin) -> Result<()> {
        Controller::mask(self, pin)
    }
    fn take_irq(&mut self, pin: Pin) -> Result<bool> {
        Controller::take_irq(self, pin)
    }
}
impl<M: Mmio> gpio::Direction for Controller<M> {
    fn set_direction(&mut self, pin: Pin, level: Option<bool>) -> Result<()> {
        let r = reg(GPIO_CFG, pin);
        let cfg = read(&self.regs, r)?;
        if cfg & 0x3c != 0 {
            return Err(Invalid::State.into());
        }
        if let Some(high) = level {
            self.preload(pin, high)?;
        }
        set_cfg(
            &self.regs,
            pin,
            (cfg & !0x200) | (u32::from(level.is_some()) << 9),
        )
    }
}
fn level(m: &impl Mmio, pin: Pin) -> Result<bool> {
    Ok(read(m, reg(GPIO_IN_OUT, pin))? & 1 != 0)
}
fn ack(m: &impl Mmio, pin: Pin) -> Result<bool> {
    let r = reg(GPIO_INTR_STATUS, pin);
    let v = read(m, r)?;
    if v & 1 == 0 {
        return Ok(false);
    }
    m.write(r, v & !1);
    Ok(true)
}
/// Interrupt-side view. One acknowledger per source.
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Sample the physical input level without consuming an interrupt.
    /// Keep the bank powered and the pin configured while sampling.
    #[inline]
    pub fn level(&self, pin: Pin) -> Result<bool> {
        level(&self.0, pin)
    }
    /// Acknowledge only this pin's pending status, write zero to clear.
    pub fn take_irq(&self, pin: Pin) -> Result<bool> {
        ack(&self.0, pin)
    }
}

#[cfg(kani)]
#[kani::proof]
fn storage_masks_are_disjoint() {
    use Pad::*;
    let pads = [
        EmmcRclk, EmmcClk, EmmcCmd, EmmcData, SdClk, SdCmd, SdData, UfsReset,
    ];
    let a = pads[usize::from(kani::any::<u8>() & 7)];
    let b = pads[usize::from(kani::any::<u8>() & 7)];
    let mask = a.mask();
    assert_eq!(mask.count_ones(), if a == EmmcRclk { 2 } else { 5 });
    if a != b && a.fields().0.offset == b.fields().0.offset {
        assert_eq!(mask & b.mask(), 0);
    }
}
