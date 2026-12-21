//! One GPIO register window, no global mux changes.
use crate::{
    Error, Fault, Group, Invalid, Pin, Result, Unsupported,
    regs::{CON, CON_PDN, DAT, DRV, ECON, EFLTCON, EMASK, EPEND, PUD, PUD_PDN, SVC},
    wire,
};
pub mod suspend;
use gpio::{Bias, Gpio, Trigger};
use hw::{Mmio, Reg};

/// Active pin mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Input with a selectable pull.
    Input,
    /// Output and initial physical level.
    Output(bool),
    /// Select output without writing DAT. The hardware latch determines the level.
    Latched,
    /// Route the pad to EINT but keep it masked until `interrupt`.
    Interrupt,
    /// DT mux number in 2..=14.
    Function(u8),
}
/// Power down function for type 6 pads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SleepMode {
    /// Drive low.
    Low = 0,
    /// Drive high.
    High = 1,
    /// Switch to input.
    Input = 2,
    /// Retain previous configuration.
    Keep = 3,
}
/// An independent selection of active and sleep fields for a pad.
/// Omitted fields retain their firmware or previous driver settings.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Settings {
    /// A mux change masks the pad interrupt before touching its function.
    pub mode: Option<Mode>,
    /// Active bias.
    pub bias: Option<Bias>,
    /// Drive multiplier X1 through X6.
    pub drive: Option<u8>,
    /// Power down behavior on type 6 banks.
    pub sleep: Option<SleepMode>,
    /// Power down bias on type 6 banks.
    pub sleep_bias: Option<Bias>,
}

impl Settings {
    fn check(self, group: Group) -> Result<Option<u8>> {
        if !group.has_sleep() && (self.sleep.is_some() || self.sleep_bias.is_some()) {
            return Err(Unsupported::Sleep.into());
        }
        if let Some(drive) = self.drive
            && !(1..=6).contains(&drive)
        {
            return Err(Invalid::Drive(drive).into());
        }
        Ok(match self.mode {
            None => None,
            Some(Mode::Input) => Some(0),
            Some(Mode::Output(_) | Mode::Latched) => Some(1),
            Some(Mode::Function(x @ 2..=14)) => Some(x),
            Some(Mode::Function(x)) => return Err(Invalid::Mux(x).into()),
            Some(Mode::Interrupt) => Some(15),
        })
    }
}

/// One pad's active, power down and interrupt fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    pin: Pin,
    mode: u8,
    high: bool,
    bias: u8,
    drive: u8,
    sleep: Option<(u8, u8)>,
    sense: u8,
    filter: u8,
    masked: bool,
}

#[inline]
fn pad(r: Reg<u32>, p: Pin) -> Reg<u32> {
    r.at(usize::from(p.bank()), 32)
}
#[inline]
fn eint(r: Reg<u32>, p: Pin) -> Reg<u32> {
    r.at(usize::from(p.bank()), 4)
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

// CON may legitimately contain eight EINTs and EFLTCON four maximum
// filters. DAT has reserved high bits on every bank.
#[inline]
fn shared(m: &impl Mmio, r: Reg<u32>, p: Pin) -> Result<u32> {
    let value = m.read(r);
    if value == u32::MAX {
        read(m, pad(DAT, p))?;
    }
    Ok(value)
}
#[inline]
fn update(m: &impl Mmio, r: Reg<u32>, p: Pin, mask: u32, bits: u32) -> Result<()> {
    let old = shared(m, r, p)?;
    m.write(r, (old & !mask) | (bits & mask));
    verify(m, r, p, mask, bits)
}
// Ordinary configuration fields only. EPEND is write-one-to-clear
// and DAT returns the wire value before the mux switches to output.
#[inline]
fn verify(m: &impl Mmio, r: Reg<u32>, p: Pin, mask: u32, bits: u32) -> Result<()> {
    if (shared(m, r, p)? ^ bits) & mask != 0 {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
#[inline]
fn nibble(m: &impl Mmio, r: Reg<u32>, p: Pin) -> Result<u8> {
    Ok(((shared(m, r, p)? >> (4 * p.bit())) & 15) as u8)
}
#[inline]
fn put(m: &impl Mmio, r: Reg<u32>, p: Pin, v: u8) -> Result<()> {
    let shift = 4 * p.bit();
    update(m, r, p, 15 << shift, u32::from(v) << shift)
}
#[inline]
fn mask_bit(m: &impl Mmio, p: Pin, masked: bool) -> Result<()> {
    update(
        m,
        eint(EMASK, p),
        p,
        1 << p.bit(),
        u32::from(masked) << p.bit(),
    )
}
fn set_filter(m: &impl Mmio, p: Pin, filter: u8) -> Result<()> {
    let (word, byte) = p.filter();
    update(
        m,
        EFLTCON.at(word, 4),
        p,
        255 << (8 * byte),
        u32::from(filter) << (8 * byte),
    )
}
fn set_sleep(m: &impl Mmio, p: Pin, mode: u8, bias: u8) -> Result<()> {
    put(m, pad(PUD_PDN, p), p, bias)?;
    set_sleep_mode(m, p, mode)
}
fn set_sleep_mode(m: &impl Mmio, p: Pin, mode: u8) -> Result<()> {
    let shift = p.bit() * 2;
    update(m, pad(CON_PDN, p), p, 3 << shift, u32::from(mode) << shift)
}
/// Exclusive writer of shared registers.
pub struct Controller<M> {
    regs: M,
    group: Group,
}
impl<M: Mmio> Controller<M> {
    /// Bind one mapped resource.
    pub const fn new(regs: M, group: Group) -> Self {
        Self { regs, group }
    }
    /// Selected bank group.
    pub const fn group(&self) -> Group {
        self.group
    }
    /// Save only the owned pin's fields, so intervening changes to
    /// other pins in the same bank survive restore.
    pub fn save(&self, p: Pin) -> Result<Snapshot> {
        p.check(self.group)?;
        let m = &self.regs;
        let (word, byte) = p.filter();
        Ok(Snapshot {
            pin: p,
            high: self.get(p)?,
            mode: nibble(m, pad(CON, p), p)?,
            bias: nibble(m, pad(PUD, p), p)?,
            drive: nibble(m, pad(DRV, p), p)?,
            sleep: if self.group.has_sleep() {
                Some((
                    ((read(m, pad(CON_PDN, p))? >> (2 * p.bit())) & 3) as u8,
                    nibble(m, pad(PUD_PDN, p), p)?,
                ))
            } else {
                None
            },
            sense: nibble(m, eint(ECON, p), p)?,
            filter: (shared(m, EFLTCON.at(word, 4), p)? >> (8 * byte)) as u8,
            masked: read(m, eint(EMASK, p))? & (1 << p.bit()) != 0,
        })
    }
    /// Restore one pad, unmasking last.
    pub fn restore(&mut self, s: Snapshot) -> Result<()> {
        let p = s.pin;
        self.mask(p)?;
        let m = &self.regs;
        if let Some((mode, bias)) = s.sleep {
            set_sleep(m, p, mode, bias)?;
        }
        if s.mode == 1 {
            self.latch(p, s.high)?;
        }
        put(m, pad(PUD, p), p, s.bias)?;
        put(m, pad(DRV, p), p, s.drive)?;
        put(m, eint(ECON, p), p, s.sense)?;
        set_filter(m, p, s.filter)?;
        put(m, pad(CON, p), p, s.mode)?;
        m.write(eint(EPEND, p), 1 << p.bit());
        mask_bit(m, p, s.masked)
    }
    #[inline]
    fn latch(&self, p: Pin, high: bool) -> Result<()> {
        let r = pad(DAT, p);
        let old = read(&self.regs, r)?;
        self.regs
            .write(r, (old & !(1 << p.bit())) | (u32::from(high) << p.bit()));
        Ok(())
    }
    /// Program bias and drive (X1 to X6), then change the mux.
    /// Preload the output latch before enabling output.
    pub fn configure(&mut self, p: Pin, mode: Mode, bias: Bias, drive: u8) -> Result<()> {
        self.apply(
            p,
            Settings {
                mode: Some(mode),
                bias: Some(bias),
                drive: Some(drive),
                ..Settings::default()
            },
        )
    }
    /// Program a type 6 bank's power down state.
    pub fn sleep(&mut self, p: Pin, mode: SleepMode, bias: Bias) -> Result<()> {
        self.apply(
            p,
            Settings {
                sleep: Some(mode),
                sleep_bias: Some(bias),
                ..Settings::default()
            },
        )
    }
    /// Change just the supplied fields. Validate the entire request before
    /// I/O. Only an explicit mux change masks the pad interrupt. Save the pad
    /// before use if a failed update needs to be rolled back.
    // linux: samsung_pinmux_setup, samsung_pinconf_rw.
    pub fn apply(&mut self, p: Pin, fields: Settings) -> Result<()> {
        p.check(self.group)?;
        let mux = fields.check(self.group)?;
        if mux.is_some() {
            self.mask(p)?;
        }
        if let Some(Mode::Output(high)) = fields.mode {
            self.latch(p, high)?;
        }
        let m = &self.regs;
        if let Some(bias) = fields.bias {
            put(m, pad(PUD, p), p, wire::pull(bias))?;
        }
        if let Some(drive) = fields.drive {
            put(m, pad(DRV, p), p, drive - 1)?;
        }
        if let Some(bias) = fields.sleep_bias {
            put(m, pad(PUD_PDN, p), p, wire::pull(bias))?;
        }
        if let Some(mode) = fields.sleep {
            set_sleep_mode(m, p, mode as u8)?;
        }
        if let Some(mode) = mux {
            put(m, pad(CON, p), p, mode)?;
        }
        Ok(())
    }
    /// Read back only fields selected for this pad. An explicit output
    /// level is sampled from DAT after the mux changes. This does not
    /// acknowledge pending interrupts or change the mask.
    pub fn matches(&self, p: Pin, fields: Settings) -> Result<bool> {
        p.check(self.group)?;
        let mux = fields.check(self.group)?;
        let m = &self.regs;
        for (reg, expected) in [
            (CON, mux),
            (PUD, fields.bias.map(wire::pull)),
            (DRV, fields.drive.map(|v| v - 1)),
            (PUD_PDN, fields.sleep_bias.map(wire::pull)),
        ] {
            if let Some(value) = expected
                && nibble(m, pad(reg, p), p)? != value
            {
                return Ok(false);
            }
        }
        if let Some(mode) = fields.sleep
            && (read(m, pad(CON_PDN, p))? >> (2 * p.bit())) & 3 != mode as u32
        {
            return Ok(false);
        }
        if let Some(Mode::Output(high)) = fields.mode {
            return Ok(self.get(p)? == high);
        }
        Ok(true)
    }
    /// Enable an input interrupt. Supply digital filter width in clocks
    /// (zero is the Linux default) or None to disable filtering.
    /// linux: pinctrl-exynos.c exynos_irq_set_type, exynos_eint_flt_config.
    pub fn interrupt(&mut self, p: Pin, t: Trigger, width: Option<u8>) -> Result<()> {
        p.check(self.group)?;
        let filter = match width {
            None => 0,
            Some(x @ 0..=63) => 0x80 | (u8::from(p.wake_bank()) << 6) | x,
            Some(x) => return Err(Error::Invalid(Invalid::Filter(x))),
        };
        let m = &self.regs;
        if !matches!(nibble(m, pad(CON, p), p)?, 0 | 15) {
            return Err(Error::Invalid(Invalid::State));
        }
        mask_bit(m, p, true)?;
        put(m, eint(ECON, p), p, wire::sense(t))?;
        set_filter(m, p, filter)?;
        put(m, pad(CON, p), p, 15)?;
        m.write(eint(EPEND, p), 1 << p.bit());
        mask_bit(m, p, false)
    }
    /// Disable delivery from one line.
    pub fn mask(&mut self, p: Pin) -> Result<()> {
        p.check(self.group)?;
        mask_bit(&self.regs, p, true)
    }
    /// Read and acknowledge a pending interrupt.
    #[inline]
    pub fn take_irq(&mut self, p: Pin) -> Result<bool> {
        ack(&self.regs, self.group, p)
    }
    /// Read/ack view for an interrupt handler.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            group: self.group,
        }
    }
}
impl<M: Mmio> Gpio for Controller<M> {
    type Pin = Pin;
    type Error = Error;
    #[inline]
    fn get(&self, p: Pin) -> Result<bool> {
        level(&self.regs, self.group, p)
    }
    #[inline]
    fn set(&mut self, p: Pin, high: bool) -> Result<()> {
        p.check(self.group)?;
        if nibble(&self.regs, pad(CON, p), p)? != 1 {
            return Err(Error::Invalid(Invalid::State));
        }
        self.latch(p, high)
    }
}
impl<M: Mmio> gpio::Interrupt for Controller<M> {
    fn interrupt(&mut self, pin: Pin, t: Trigger) -> Result<()> {
        Controller::interrupt(self, pin, t, None)
    }
    fn mask(&mut self, pin: Pin) -> Result<()> {
        Controller::mask(self, pin)
    }
    fn take_irq(&mut self, pin: Pin) -> Result<bool> {
        Controller::take_irq(self, pin)
    }
}
// linux: pinctrl-samsung.c samsung_gpio_set_direction. Only
// already configured GPIOs may turn around during a transaction.
impl<M: Mmio> gpio::Direction for Controller<M> {
    #[inline]
    fn set_direction(&mut self, p: Pin, level: Option<bool>) -> Result<()> {
        p.check(self.group)?;
        let r = pad(CON, p);
        let old = shared(&self.regs, r, p)?;
        let mode = (old >> (4 * p.bit())) & 15;
        if mode > 1 {
            return Err(Invalid::State.into());
        }
        if let Some(high) = level {
            self.latch(p, high)?;
        }
        let mux = u8::from(level.is_some());
        if mode != u32::from(mux) {
            let bits = wire::nibble(old, p.bit(), mux);
            self.regs.write(r, bits);
            verify(&self.regs, r, p, 15 << (4 * p.bit()), bits)?;
        }
        Ok(())
    }
}
#[inline]
fn level(m: &impl Mmio, group: Group, pin: Pin) -> Result<bool> {
    pin.check(group)?;
    Ok(read(m, pad(DAT, pin))? & (1 << pin.bit()) != 0)
}
fn ack(m: &impl Mmio, group: Group, p: Pin) -> Result<bool> {
    p.check(group)?;
    let r = eint(EPEND, p);
    let mask = 1 << p.bit();
    if read(m, r)? & mask == 0 {
        return Ok(false);
    }
    m.write(r, mask);
    Ok(true)
}
/// One consumer per interrupt line.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
    group: Group,
}
impl<M: Mmio> IrqHandle<M> {
    /// Sample the physical input level without consuming an interrupt.
    /// Keep the bank powered and the pin configured while sampling.
    #[inline]
    pub fn level(&self, pin: Pin) -> Result<bool> {
        level(&self.regs, self.group, pin)
    }
    /// Decode the GPIO group service register without acknowledging.
    #[inline]
    pub fn service(&self) -> Result<Option<Pin>> {
        let word = read(&self.regs, SVC)?;
        wire::service(word)
            .map(|(bank, bit)| {
                self.group
                    .pin(bank, bit)
                    .map_err(|_| Error::Device(Fault::Service(word)))
            })
            .transpose()
    }
    /// W1C only the selected line.
    #[inline]
    pub fn take_irq(&self, p: Pin) -> Result<bool> {
        ack(&self.regs, self.group, p)
    }
}

#[cfg(kani)]
#[kani::proof]
fn check_partial_settings() {
    let mux: u8 = kani::any();
    let drive: u8 = kani::any();
    let fields = Settings {
        mode: Some(Mode::Function(mux)),
        drive: Some(drive),
        sleep_bias: kani::any::<bool>().then_some(Bias::Down),
        ..Settings::default()
    };
    let expected = (2..=14).contains(&mux) && (1..=6).contains(&drive);
    let decoded = fields.check(Group::Peric0);
    assert_eq!(decoded.is_ok(), expected);
    if let Ok(value) = decoded {
        assert_eq!(value, Some(mux));
    }
    assert_eq!(
        fields.check(Group::FarAlive).is_ok(),
        expected && fields.sleep_bias.is_none()
    );
}
