//! USIv2 with a serial port, I²C targets or a packetised SPI FIFO.
#![forbid(unsafe_code)]
pub mod link;
use exynos_usi::{
    Protocol,
    regs::{
        HSI2C_ADDR, HSI2C_AUTO_CONF, HSI2C_CONF, HSI2C_CTL, HSI2C_FIFO_STATUS, HSI2C_INT_STATUS,
        HSI2C_RX_DATA, HSI2C_TRANS_STATUS, HSI2C_TX_DATA, S3C64XX_SPI_CH_CFG, S3C64XX_SPI_MODE_CFG,
        S3C64XX_SPI_PACKET_CNT, S3C64XX_SPI_RX_DATA, S3C64XX_SPI_SLAVE_SEL, S3C64XX_SPI_STATUS,
        S3C64XX_SPI_SWAP_CFG, S3C64XX_SPI_TX_DATA, S3C64XX_UINTM, S3C64XX_UINTP, S3C2410_UERSTAT,
        S3C2410_UFSTAT, S3C2410_URXH, S3C2410_UTRSTAT, S3C2410_UTXH, USI_CON,
    },
};
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;

/// Selected function of one USI port.
#[derive(Debug, Copy, Clone)]
pub struct ModelConfig {
    /// Selected interface and external wiring.
    pub protocol: Protocol,
}
/// Inject at the next transfer.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Fault {
    /// Withhold packet or bus completion.
    Stall,
    /// I²C completion one FIFO sample before the trailing data.
    Trailing,
    /// SPI overflow.
    Overrun,
}

/// Device side of an engine.
pub struct UsiModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u32; 64],
    rx: VecDeque<u8>,
    line_errors: VecDeque<u8>,
    out: Vec<u8>,
    stop: bool,
    left: usize,
    fault: Option<Fault>,
    held: bool,
    external: Option<u8>,
    trailing: bool,
    /// SPI targets on the wired chip select.
    pub spi: spi_model::TargetBus,
    /// I²C targets.
    pub i2c: i2c_model::TargetBus,
    /// UART output.
    pub console: Vec<u8>,
}
impl UsiModel {
    /// Port in reset.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut dev = Self {
            cfg,
            presence: Presence::new(0x100),
            regs: [0; 64],
            rx: VecDeque::new(),
            line_errors: VecDeque::new(),
            out: Vec::new(),
            stop: false,
            left: 0,
            fault: None,
            held: false,
            external: None,
            trailing: false,
            spi: spi_model::TargetBus::default(),
            i2c: i2c_model::TargetBus::new(),
            console: Vec::new(),
        };
        dev.set(USI_CON, 1);
        dev
    }
    /// Selection at power-on.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove the controller.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a single command fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// UART RX with line errors.
    pub fn receive(&mut self, byte: u8, errors: u8) {
        self.rx.push_back(byte);
        self.line_errors.push_back(errors);
        let irq = self.reg(S3C64XX_UINTP) | if errors == 0 { 1 } else { 3 };
        self.set(S3C64XX_UINTP, irq);
    }
    fn reg(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }

    fn spi_width(&self) -> usize {
        1 << ((self.reg(S3C64XX_SPI_MODE_CFG) >> 17) & 3).min(2)
    }
    fn swap(&self, rx: bool) -> bool {
        let bits = self.reg(S3C64XX_SPI_SWAP_CFG) >> if rx { 4 } else { 0 };
        let mask = if self.spi_width() == 4 { 13 } else { 5 };
        bits & mask == mask
    }
    /// Route forced automatic mode to an additional target on the SPI
    /// model. The fixture can independently check the GPIO signal over
    /// every target exchange. Native selection keeps its original index.
    pub fn external_cs(&mut self, cs: u8) {
        assert!(matches!(self.cfg.protocol, Protocol::Spi {cs:native,..} if cs!=native));
        assert!(self.spi.active().is_none());
        self.external = Some(cs);
    }
    /// Current SLAVE_SEL value, including the auto and quiescence bits.
    pub fn selection(&self) -> u32 {
        self.reg(S3C64XX_SPI_SLAVE_SEL)
    }
    fn target_cs(&self) -> Option<u8> {
        let Protocol::Spi { cs, .. } = self.cfg.protocol else {
            return None;
        };
        match self.selection() {
            0 => Some(cs),
            0x23 => self.external,
            _ => None,
        }
    }
    fn valid_cs(&self) -> bool {
        self.target_cs()
            .is_some_and(|cs| self.spi.active() == Some(cs))
    }
    fn spi_write(&mut self, o: usize, v: u32) {
        if o == S3C64XX_SPI_SLAVE_SEL.offset {
            if let Some(cs) = self.target_cs() {
                self.spi.select(cs);
            } else {
                self.spi.deselect();
            }
        } else if o == S3C64XX_SPI_TX_DATA.offset {
            let mut bytes = v.to_le_bytes();
            let chunk = &mut bytes[..self.spi_width()];
            if !self.swap(false) {
                chunk.reverse();
            }
            self.out.extend_from_slice(chunk);
        } else if o == S3C64XX_SPI_CH_CFG.offset {
            if v & 32 != 0 {
                self.rx.clear();
                self.out.clear();
                self.set(S3C64XX_SPI_STATUS, 0);
            }
            if v & 3 != 3 || self.reg(S3C64XX_SPI_MODE_CFG) & 6 != 0 {
                return;
            }
            let n = self.out.len();
            let bytes = self.spi_width();
            let mode = self.reg(S3C64XX_SPI_MODE_CFG);
            if n > 64
                || (mode >> 29) & 3 != (mode >> 17) & 3
                || (mode >> 29) & 3 == 3
                || self.reg(S3C64XX_SPI_PACKET_CNT) != (n / bytes) as u32 | 1 << 16
                || !self.valid_cs()
            {
                self.set(S3C64XX_SPI_STATUS, 8);
                return;
            }
            match self.fault.take() {
                Some(Fault::Stall) => return,
                Some(Fault::Overrun) => {
                    self.set(S3C64XX_SPI_STATUS, 32);
                    return;
                }
                _ => {}
            }
            for b in self.out.drain(..) {
                self.rx.push_back(self.spi.exchange(b));
            }
            self.set(S3C64XX_SPI_STATUS, 1 << 25);
        }
    }
    fn finish(&mut self, status: u32) {
        if self.stop || status != 128 {
            self.i2c.stop();
            self.set(HSI2C_TRANS_STATUS, 0);
        }
        self.left = 0;
        self.set(HSI2C_INT_STATUS, status);
    }
    fn fill(&mut self) {
        while self.left != 0 && self.rx.len() < 64 {
            self.rx.push_back(self.i2c.read());
            self.left -= 1;
        }
        if self.left == 0 {
            self.finish(128);
        }
    }
    fn i2c_write(&mut self, o: usize, v: u32) {
        if o == HSI2C_CTL.offset && v >> 31 != 0 {
            if self.reg(HSI2C_TRANS_STATUS) != 0 {
                self.i2c.stop();
            }
            self.left = 0;
            self.rx.clear();
            self.held = false;
            self.trailing = false;
            self.set(HSI2C_TRANS_STATUS, 0);
            self.set(HSI2C_INT_STATUS, 0);
        } else if o == HSI2C_AUTO_CONF.offset && v >> 31 != 0 {
            let read = v & (1 << 16) != 0;
            self.stop = v & (1 << 17) != 0;
            self.set(HSI2C_TRANS_STATUS, 1 << 17);
            if self.reg(HSI2C_CONF) >> 31 == 0 || self.reg(HSI2C_CTL) != if read { 72 } else { 136 }
            {
                self.finish(0x800);
                return;
            }
            if let Some(f) = self.fault.take() {
                self.held = f == Fault::Stall;
                self.trailing = f == Fault::Trailing;
            }
            if self.held {
                return;
            }
            let addr = i2c::Addr::new((self.reg(HSI2C_ADDR) >> 10) as u8);
            if !self.i2c.start(addr, read) {
                self.finish(0x400);
                return;
            }
            self.left = (v & 0xffff) as usize;
            if read {
                self.fill();
            }
        } else if o == HSI2C_TX_DATA.offset && !self.held {
            if self.left == 0 || !self.i2c.write(v as u8) {
                self.finish(0x400);
                return;
            }
            self.left -= 1;
            if self.left == 0 {
                self.finish(128);
            }
        }
    }
}
impl DwordRegs for UsiModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        match self.cfg.protocol {
            Protocol::Uart { .. } => {
                if o == S3C2410_UFSTAT.offset {
                    return self.rx.len() as u32;
                }
                if o == S3C2410_UTRSTAT.offset {
                    return 6;
                }
                if o == S3C2410_UERSTAT.offset {
                    return self.line_errors.front().copied().unwrap_or_default().into();
                }
                if o == S3C2410_URXH.offset {
                    self.line_errors.pop_front();
                    return self.rx.pop_front().unwrap_or(0).into();
                }
            }
            Protocol::Spi { .. } => {
                if o == S3C64XX_SPI_STATUS.offset {
                    return self.reg(S3C64XX_SPI_STATUS) | (self.rx.len() as u32) << 15;
                }
                if o == S3C64XX_SPI_RX_DATA.offset {
                    let mut bytes = [0; 4];
                    let chunk = &mut bytes[..self.spi_width()];
                    for b in chunk.iter_mut() {
                        *b = self.rx.pop_front().unwrap_or(0);
                    }
                    if !self.swap(true) {
                        chunk.reverse();
                    }
                    return u32::from_le_bytes(bytes);
                }
            }
            Protocol::I2c { .. } => {
                if o == HSI2C_FIFO_STATUS.offset {
                    if self.trailing && !self.rx.is_empty() && self.left == 0 {
                        self.trailing = false;
                        return 1 << 24;
                    }
                    return (self.rx.len() as u32) << 16 | 0x100;
                }
                if o == HSI2C_RX_DATA.offset {
                    let b = self.rx.pop_front().unwrap_or(0);
                    if self.left != 0 {
                        self.fill();
                    }
                    return b.into();
                }
            }
        }
        self.regs[o / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == USI_CON.offset {
            self.set(USI_CON, v);
            return;
        }
        if self.reg(USI_CON) != 0 {
            return;
        }
        let old = self.regs[o / 4];
        self.regs[o / 4] = v;
        match self.cfg.protocol {
            Protocol::Spi { .. } => self.spi_write(o, v),
            Protocol::I2c { .. } if o == HSI2C_INT_STATUS.offset => {
                self.set(HSI2C_INT_STATUS, old & !v);
            }
            Protocol::I2c { .. } => self.i2c_write(o, v),
            Protocol::Uart { .. } => {
                if o == exynos_usi::regs::S3C2410_UFCON.offset && v & 2 != 0 {
                    self.rx.clear();
                    self.line_errors.clear();
                }
                if o == S3C2410_UTXH.offset {
                    self.console.push(v as u8);
                }
                if o == S3C64XX_UINTP.offset {
                    self.set(S3C64XX_UINTP, old & !v);
                }
            }
        }
    }
}
impl Device for UsiModel {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        if self.presence.is_present() {
            return self.i2c.tick(cx.now());
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && matches!(self.cfg.protocol, Protocol::Uart { .. })
            && self.reg(S3C64XX_UINTP) & !self.reg(S3C64XX_UINTM) != 0
    }
}

/// SPI mode used in FIFO and target tests.
pub const SPI_CONFIG: exynos_usi::Config = exynos_usi::Config::zumapro(
    Protocol::Spi {
        cs: 0,
        feedback: 0,
        setup: hw::time::us(2),
    },
    40_000_000,
);
/// Fast-plus mode used by test targets.
pub const I2C_CONFIG: exynos_usi::Config = exynos_usi::Config::zumapro(
    Protocol::I2c {
        hz: 950_000,
        reset_before: false,
    },
    200_000_000,
);
