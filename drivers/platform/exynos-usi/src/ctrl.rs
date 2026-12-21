//! USI handoff, timing and reset. linux: exynos_usi_init in each of
//! spi-s3c64xx.c, i2c-exynos5.c and exynos_tty.c.
use crate::{
    Error, Invalid, Result,
    regs::{
        HSI2C_CONF, HSI2C_CTL, HSI2C_INT_ENABLE, HSI2C_INT_STATUS, HSI2C_TIMEOUT, HSI2C_TIMING_FS1,
        HSI2C_TIMING_FS2, HSI2C_TIMING_FS3, HSI2C_TRAILING_CTL, S3C64XX_SPI_CH_CFG,
        S3C64XX_SPI_FB_CLK, S3C64XX_SPI_INT_EN, S3C64XX_SPI_MODE_CFG, S3C64XX_SPI_PACKET_CNT,
        S3C64XX_SPI_PENDING_CLR, S3C64XX_SPI_SLAVE_SEL, S3C64XX_SPI_SWAP_CFG, S3C64XX_UINTM,
        S3C64XX_UINTP, S3C2410_UBRDIV, S3C2410_UCON, S3C2410_UFCON, S3C2410_ULCON, S3C2410_UMCON,
        S3C2443_DIVSLOT, USI_CON, USI_OPTION,
    },
    wire,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
};

/// Protocol mapped into this port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// S3C64XX PIO. Set the source clock to four times the bus rate.
    Spi {
        /// Hardware line or externally routed chip select.
        cs: u8,
        /// Feedback delay in clock steps.
        feedback: u8,
        /// Setup delay from cs-clock-delay.
        setup: Duration,
    },
    /// Fast or fast-plus auto mode.
    I2c {
        /// Requested bus frequency.
        hz: u32,
        /// samsung,reset-before-trans on the camera buses.
        reset_before: bool,
    },
    /// Console or radio, 8N1.
    Uart {
        /// Requested baud rate.
        baud: u32,
        /// Automatic hardware handshaking.
        flow: bool,
        /// Preserve the debug port through USI reset.
        debug: bool,
    },
}
impl Protocol {
    /// Low three bits of USI_SW_CONF in the SYSREG window.
    pub const fn selection(self) -> u32 {
        match self {
            Self::Uart { .. } => 1,
            Self::Spi { .. } => 2,
            Self::I2c { .. } => 4,
        }
    }
}

/// Transfer bounds and fixed delays.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Minimum FIFO service deadline.
    pub transfer: Bound,
    /// I²C master idle and UART drain.
    pub idle: Bound,
    /// UART reset pulse and recovery.
    pub reset: Duration,
}
impl Timeouts {
    /// exynos5_i2c_xfer_msg, wait_for_xfer and exynos_usi_init.
    pub const LINUX: Self = Self {
        transfer: Bound::new(ms(100), us(2)),
        idle: Bound::new(ms(100), us(10)),
        reset: us(1),
    };
    pub(crate) fn for_bytes(self, count: u32, hz: u32, i2c: bool) -> Bound {
        let cycles = if i2c { 9 } else { 8 };
        let wire_ms = u64::from(count) * cycles * 1000 / u64::from(hz);
        let limit = ms(if i2c { wire_ms * 3 } else { wire_ms * 10 + 30 });
        self.transfer.with_limit(self.transfer.limit.max(limit))
    }
}

/// Board parameters for one USIv2 engine.
#[derive(Debug, Copy, Clone)]
pub struct Config {
    /// Protocol and wiring.
    pub protocol: Protocol,
    /// Measured or selected ipclk.
    pub input_hz: u32,
    /// Wait bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// Zuma Pro defaults for the chosen mode.
    pub const fn zumapro(protocol: Protocol, input_hz: u32) -> Self {
        Self {
            protocol,
            input_hz,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Validated, untouched.
    Attached,
    /// Releasing reset.
    Reset,
    /// May accept a message.
    Running,
    /// Holding SPI CS with the clock idle. Release before a message.
    Selected,
    /// In progress. Restart after a cancelled future.
    Busy,
    /// Port quiesced.
    Stopped,
    /// Inaccessible.
    Failed,
}
hw::staged! {State{Attached=>Attached,Reset=>Reset,Running=>Running,Selected=>Running,Busy=>Running,Stopped=>Stopped,Failed=>Failed}}

/// Port owner.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn field(m: &impl Mmio, r: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    m.write(r, (read(m, r)? & !mask) | (value & mask));
    Ok(())
}

impl<M: Mmio> Controller<M> {
    /// Validate settings, including the parent rate, before touching hardware.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        match cfg.protocol {
            Protocol::I2c { hz, .. } if wire::timing(cfg.input_hz, hz).is_none() => {
                return Err(Error::Invalid(Invalid::Clock));
            }
            Protocol::Spi { feedback, .. } if feedback > 3 || cfg.input_hz < 4 => {
                return Err(Error::Invalid(Invalid::Field));
            }
            Protocol::Uart { baud, .. } if wire::baud(cfg.input_hz, baud).is_none() => {
                return Err(Error::Invalid(Invalid::Clock));
            }
            _ => {}
        }
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Select this protocol at the DT-provided samsung,usi-offset in SYSREG.
    /// Pass the whole SYSREG mapping, with the caller holding its register lock.
    pub fn select(&mut self, sysreg: &impl Mmio, offset: usize) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        if !offset.is_multiple_of(4) {
            return Err(Error::Invalid(Invalid::Field));
        }
        field(sysreg, Reg::new(offset), 7, self.cfg.protocol.selection())
    }

    /// Reset and configure. Re-enter after a cancelled transaction.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let r = self.configure(h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }

    async fn configure<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        let m = &self.regs;
        read(m, USI_CON)?;
        if matches!(self.cfg.protocol, Protocol::Uart { debug: false, .. }) {
            m.write(USI_CON, 1);
            hw::wait::delay(h, self.cfg.timeouts.reset).await;
        }
        m.write(USI_CON, 0);
        match self.cfg.protocol {
            Protocol::Spi { feedback, .. } => {
                // linux: s3c64xx_spi_hwinit. PIO byte transfers use no swap.
                m.write(S3C64XX_SPI_SLAVE_SEL, 1);
                m.write(S3C64XX_SPI_INT_EN, 0);
                m.write(S3C64XX_SPI_CH_CFG, 1 << 5);
                m.write(S3C64XX_SPI_CH_CFG, 0);
                m.write(S3C64XX_SPI_PACKET_CNT, 0);
                let (mode, swap) = wire::spi_words(spi::Word::Byte);
                m.write(S3C64XX_SPI_MODE_CFG, mode);
                m.write(S3C64XX_SPI_SWAP_CFG, swap);
                m.write(S3C64XX_SPI_FB_CLK, feedback.into());
                m.write(S3C64XX_SPI_PENDING_CLR, 0x1f);
                m.write(S3C64XX_SPI_PENDING_CLR, 0);
            }
            Protocol::I2c { hz, .. } => self.reset_i2c(hz)?,
            Protocol::Uart { baud, flow, .. } => {
                // linux: exynos_serial_resetport, exynos_serial_set_termios.
                hw::wait::delay(h, self.cfg.timeouts.reset).await;
                m.write(USI_OPTION, 2);
                let (div, frac) =
                    wire::baud(self.cfg.input_hz, baud).ok_or(Error::Invalid(Invalid::Clock))?;
                m.write(S3C64XX_UINTM, 15);
                m.write(S3C64XX_UINTP, 15);
                m.write(S3C2410_UCON, 0x3c5);
                m.write(S3C2410_UFCON, 0x117);
                m.write(S3C2410_UFCON, 0x111);
                m.write(S3C2410_ULCON, 3);
                m.write(S3C2410_UBRDIV, div.into());
                m.write(S3C2443_DIVSLOT, frac.into());
                m.write(S3C2410_UMCON, u32::from(flow) << 4);
            }
        }
        read(m, USI_CON)?;
        Ok(())
    }

    pub(crate) fn reset_i2c(&self, hz: u32) -> Result<()> {
        // linux: exynos5_i2c_reset, exynos5_i2c_set_timing, exynos5_i2c_init.
        let t = wire::timing(self.cfg.input_hz, hz).ok_or(Error::Invalid(Invalid::Clock))?;
        let m = &self.regs;
        m.write(HSI2C_INT_ENABLE, 0);
        m.write(HSI2C_CTL, 1 << 31);
        m.write(HSI2C_CTL, 0);
        field(m, HSI2C_TIMING_FS3, 0xff_0000, u32::from(t.div) << 16)?;
        field(m, HSI2C_TIMING_FS2, 0xff, t.high.into())?;
        field(m, HSI2C_TIMING_FS1, 0xff_0000, u32::from(t.hold) << 16)?;
        m.write(HSI2C_CTL, 8);
        field(m, HSI2C_CONF, 7 << 29, 1 << 31)?;
        field(m, HSI2C_TIMEOUT, 1 << 31, 0)?;
        m.write(HSI2C_TRAILING_CTL, 0xff_ffff);
        m.write(HSI2C_INT_STATUS, 0xfff);
        Ok(())
    }

    /// Mask interrupts, release CS and hold the port in reset.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        let m = &self.regs;
        match self.cfg.protocol {
            Protocol::I2c { .. } => m.write(HSI2C_INT_ENABLE, 0),
            Protocol::Spi { .. } => {
                m.write(S3C64XX_SPI_SLAVE_SEL, 1);
                m.write(S3C64XX_SPI_CH_CFG, 0);
            }
            Protocol::Uart { .. } => m.write(S3C64XX_UINTM, 15),
        }
        m.write(USI_CON, 1);
        enter(h, &mut self.state, State::Stopped);
    }
}
