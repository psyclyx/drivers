//! linux: msm-geni-se.c, geni_se_init, geni_se_select_fifo_mode and se_config_packing.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    regs::{
        GENI_CGC_CTRL, GENI_FORCE_DEFAULT_REG, GENI_FW_REVISION_RO, GENI_IF_FIFO_DISABLE_RO,
        GENI_OUTPUT_CTRL, GENI_SER_M_CLK_CFG, GENI_SER_S_CLK_CFG, SE_DMA_GENERAL_CFG,
        SE_DMA_RX_IRQ_CLR, SE_DMA_TX_IRQ_CLR, SE_GENI_BYTE_GRAN, SE_GENI_CLK_SEL,
        SE_GENI_DMA_MODE_EN, SE_GENI_IOS, SE_GENI_M_CMD_CTRL_REG, SE_GENI_M_IRQ_CLEAR,
        SE_GENI_M_IRQ_EN, SE_GENI_RX_PACKING_CFG0, SE_GENI_RX_PACKING_CFG1,
        SE_GENI_RX_RFR_WATERMARK_REG, SE_GENI_RX_WATERMARK_REG, SE_GENI_S_CMD_CTRL_REG,
        SE_GENI_S_CMD0, SE_GENI_S_IRQ_CLEAR, SE_GENI_S_IRQ_EN, SE_GENI_STATUS,
        SE_GENI_TX_PACKING_CFG0, SE_GENI_TX_PACKING_CFG1, SE_GENI_TX_WATERMARK_REG,
        SE_GSI_EVENT_EN, SE_HW_PARAM_0, SE_HW_PARAM_1, SE_HW_PARAM_2, SE_I2C_SCL_COUNTERS,
        SE_IRQ_EN, SE_SPI_DELAY_COUNTERS, SE_SPI_DEMUX_OUTPUT_INV, SE_SPI_LOOPBACK,
        SE_SPI_PRE_POST_CMD_DLY, SE_SPI_TRANS_CFG, SE_SPI_WORD_LEN, SE_UART_RX_PARITY_CFG,
        SE_UART_RX_STALE_CNT, SE_UART_RX_TRANS_CFG, SE_UART_RX_WORD_LEN, SE_UART_TX_PARITY_CFG,
        SE_UART_TX_STOP_BIT_LEN, SE_UART_TX_TRANS_CFG, SE_UART_TX_WORD_LEN,
    },
    wire,
};
use core::time::Duration;
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// `GEN_HW_FSM_I2C` in SE_HW_PARAM_2.
const GEN_HW_FSM_I2C: u32 = 1 << 15;
/// linux: geni_i2c_prepare, "i2c hub depth is fixed to 16".
const HUB_DEPTH: u8 = 16;

/// Line settings for the firmware loaded by the boot chain.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Protocol {
    /// SPI with per-target clock and chip select.
    Spi,
    /// Holi 8N1 with CONFIG_SERIAL_MSM_GENI_HALF_SAMPLING.
    Uart {
        /// Baud rate.
        baud: u32,
        /// RTS/CTS flow control.
        flow: bool,
    },
    /// Seven-bit I²C.
    I2c {
        /// SCL frequency.
        hz: u32,
    },
}
impl Protocol {
    /// Protocol ID in GENI_FW_REVISION_RO.
    pub const fn id(self) -> u8 {
        match self {
            Self::Spi => 1,
            Self::Uart { .. } => 2,
            Self::I2c { .. } => 3,
        }
    }
}

/// Sequencer and bus wait bounds.
#[derive(Debug, Copy, Clone)]
pub struct Timeouts {
    /// SPI_XFER_TIMEOUT_MS.
    pub spi: Bound,
    /// I2C_TIMEOUT_MIN_USEC, before accounting for message length.
    pub i2c: Bound,
    /// Cancellation and abort, each.
    pub cancel: Bound,
    /// Console drain.
    pub drain: Bound,
}
impl Timeouts {
    /// Holi time limits with short PIO service intervals.
    pub const LINUX: Self = Self {
        spi: Bound::new(Duration::from_millis(250), Duration::from_micros(2)),
        i2c: Bound::new(Duration::from_millis(500), Duration::from_micros(5)),
        cancel: Bound::new(Duration::from_secs(1), Duration::from_micros(10)),
        drain: Bound::new(Duration::from_millis(100), Duration::from_micros(10)),
    };
}

/// The wrapper around the serial engine.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Wrapper {
    /// SM4350, FIFOs below 64 words.
    Holi,
    /// SM8850, wrapper 3.10 or later: FIFOs through 255 words, and an
    /// I²C sequencer in firmware or hardware.
    Sm8850,
    /// The I²C hub of SM8850 (`qcom,i2c-hub`). PIO only, with a FIFO of
    /// sixteen words, no geometry registers and a fixed source clock.
    Sm8850Hub,
}
impl Wrapper {
    // linux: geni_se_get_{tx,rx}_fifo_depth.
    const fn depth_mask(self) -> u32 {
        match self {
            Self::Holi => 63,
            Self::Sm8850 | Self::Sm8850Hub => 255,
        }
    }
}

/// Clock source and expected engine type from the platform.
#[derive(Debug, Copy, Clone)]
pub struct Config {
    /// Expected SE firmware.
    pub protocol: Protocol,
    /// The wrapper's revision.
    pub wrapper: Wrapper,
    /// Actual selected input rate.
    pub source_hz: u32,
    /// Parent's DFS index.
    pub clock_index: u8,
    /// Time limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// SM4350 QUPv3, source clock programmed by the caller.
    pub const fn holi(protocol: Protocol, source_hz: u32) -> Self {
        Self {
            protocol,
            wrapper: Wrapper::Holi,
            source_hz,
            clock_index: 0,
            timeouts: Timeouts::LINUX,
        }
    }

    /// SM8850 QUPv3, source clock programmed by the caller.
    pub const fn sm8850(protocol: Protocol, source_hz: u32) -> Self {
        let mut c = Self::holi(protocol, source_hz);
        c.wrapper = Wrapper::Sm8850;
        c
    }

    /// An SM8850 I²C hub engine. The caller also votes for its core clock.
    pub const fn sm8850_hub(hz: u32) -> Self {
        let mut c = Self::holi(Protocol::I2c { hz }, 19_200_000);
        c.wrapper = Wrapper::Sm8850Hub;
        c
    }

    fn validate(self) -> Result<()> {
        if self.source_hz == 0 || self.clock_index > 7 {
            return Err(Error::Invalid(Invalid::Clock));
        }
        if self.wrapper == Wrapper::Sm8850Hub && !matches!(self.protocol, Protocol::I2c { .. }) {
            return Err(Unsupported::Hub.into());
        }
        match self.protocol {
            Protocol::I2c { hz }
                if self.source_hz != 19_200_000 || wire::i2c_timing(hz).is_none() =>
            {
                Err(Error::Invalid(Invalid::Clock))
            }
            Protocol::Uart { baud, .. }
                if baud
                    .checked_mul(16)
                    .and_then(|hz| wire::clock(self.source_hz, hz))
                    .is_none() =>
            {
                Err(Error::Invalid(Invalid::Clock))
            }
            _ => Ok(()),
        }
    }
}

/// Values read from the SE, in contrast to its firmware description.
#[derive(Debug, Copy, Clone)]
pub struct Detected {
    /// Firmware minor revision.
    pub revision: u8,
    /// Number of 32-bit TX entries.
    pub tx_depth: u8,
    /// Number of 32-bit RX entries.
    pub rx_depth: u8,
    /// The I²C sequencer is hardware, not firmware (`GEN_HW_FSM_I2C`).
    /// It must not be cancelled while a target holds a line low.
    pub hardware_i2c: bool,
}

/// Sequencer lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Identified.
    Attached,
    /// Taking over firmware commands.
    Handoff,
    /// Both sequencers idle.
    Stopped,
    /// Ready to transfer.
    Running,
    /// A command owns the FIFO.
    Busy,
    /// Restart required.
    Failed,
}
hw::staged! {State{Attached=>Attached,Handoff=>Handoff,Stopped=>Stopped,Running=>Running,Busy=>Running,Failed=>Failed}}

/// One QUPv3 serial engine.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) det: Detected,
    pub(crate) state: State,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// Identify the loaded protocol and FIFO dimensions. No writes.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let mut controller = Self::unprobed(regs, cfg)?;
        controller.identify(false)?;
        Ok(controller)
    }
    pub(crate) fn unprobed(regs: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            regs,
            cfg,
            det: Detected {
                revision: 0,
                tx_depth: 0,
                rx_depth: 0,
                hardware_i2c: false,
            },
            state: State::Attached,
        })
    }
    pub(crate) fn identify(&mut self, gsi: bool) -> Result<()> {
        let cfg = self.cfg;
        let regs = &self.regs;
        let fw = read(regs, GENI_FW_REVISION_RO)?;
        let id = (fw >> 8) as u8;
        if id != cfg.protocol.id() {
            return Err(Error::Unsupported(Unsupported::Firmware(id)));
        }
        let disabled = read(regs, GENI_IF_FIFO_DISABLE_RO)? & 1 != 0;
        // linux: geni_i2c_prepare.
        let i2c = matches!(cfg.protocol, Protocol::I2c { .. });
        let hardware_i2c = match cfg.wrapper {
            Wrapper::Holi => false,
            Wrapper::Sm8850 => i2c && read(regs, SE_HW_PARAM_2)? & GEN_HW_FSM_I2C != 0,
            Wrapper::Sm8850Hub => true,
        };
        if gsi {
            self.det = Detected {
                revision: fw as u8,
                tx_depth: 0,
                rx_depth: 0,
                hardware_i2c,
            };
            return Ok(());
        }
        if disabled {
            return Err(Error::Unsupported(Unsupported::Gsi));
        }
        if cfg.wrapper == Wrapper::Sm8850Hub {
            self.det = Detected {
                revision: fw as u8,
                tx_depth: HUB_DEPTH,
                rx_depth: HUB_DEPTH,
                hardware_i2c,
            };
            return Ok(());
        }
        let tx = read(regs, SE_HW_PARAM_0)?;
        let rx = read(regs, SE_HW_PARAM_1)?;
        let mask = cfg.wrapper.depth_mask();
        let tx_depth = ((tx >> 16) & mask) as u8;
        let rx_depth = ((rx >> 16) & mask) as u8;
        if tx >> 24 & 63 != 32 || tx_depth < 2 || rx_depth < 2 {
            return Err(Error::Unsupported(Unsupported::Geometry));
        }
        self.det = Detected {
            revision: fw as u8,
            tx_depth,
            rx_depth,
            hardware_i2c,
        };
        Ok(())
    }
    // The clock and SCL counters for this sequencer.
    pub(crate) fn i2c_timing(&self, hz: u32) -> Result<(u32, u32)> {
        let timing = if self.cfg.wrapper == Wrapper::Sm8850 && !self.det.hardware_i2c {
            wire::i2c_timing_sm8850(hz)
        } else {
            wire::i2c_timing(hz)
        };
        timing.ok_or(Error::Invalid(Invalid::Clock))
    }
    // linux: do_pending_cancel. A hardware I²C sequencer waits for both
    // lines before it accepts CANCEL.
    pub(crate) fn release_lines(&self) -> Result<()> {
        if !self.det.hardware_i2c || read(&self.regs, SE_GENI_IOS)? & 3 == 3 {
            return Ok(());
        }
        self.regs.write(GENI_FORCE_DEFAULT_REG, 1);
        if read(&self.regs, SE_GENI_IOS)? & 3 == 3 {
            Ok(())
        } else {
            Err(Fault::Lines.into())
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Values discovered at attach.
    pub const fn detected(&self) -> Detected {
        self.det
    }

    pub(crate) async fn idle<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        bit: u32,
        ctrl: Reg<u32>,
    ) -> Result<()> {
        if read(&self.regs, SE_GENI_STATUS)? & (1 << bit) == 0 {
            return Ok(());
        }
        self.release_lines()?;
        let bound = self.cfg.timeouts.cancel;
        self.regs.write(ctrl, 4);
        let active = Field::<u32>::bit(bit);
        match wait::bit(
            h,
            Wait::Cancel,
            &self.regs,
            SE_GENI_STATUS,
            active,
            false,
            bound,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(hw::Waited::Gone { .. }) => Err(Error::Gone),
            Err(hw::Waited::TimedOut { .. }) => {
                self.regs.write(ctrl, 2);
                wait::bit(
                    h,
                    Wait::Abort,
                    &self.regs,
                    SE_GENI_STATUS,
                    active,
                    false,
                    bound,
                )
                .await?;
                Ok(())
            }
        }
    }

    /// Cancel active commands with ABORT as the fallback. Resets pin states.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Handoff);
        self.regs.write(SE_IRQ_EN, 0);
        for (bit, ctrl) in [(0, SE_GENI_M_CMD_CTRL_REG), (12, SE_GENI_S_CMD_CTRL_REG)] {
            if let Err(e) = self.idle(h, bit, ctrl).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        self.regs.write(GENI_FORCE_DEFAULT_REG, 1);
        self.regs.write(SE_GENI_M_IRQ_CLEAR, u32::MAX);
        self.regs.write(SE_GENI_S_IRQ_CLEAR, u32::MAX);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Take ownership, set up packing and enable the configured protocol.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.stop(h).await?;
        self.configure(false)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    // The high-speed port starts the secondary sequencer only after
    // publishing the first receive mapping.
    pub(crate) fn configure(&self, uart_dma: bool) -> Result<()> {
        let m = &self.regs;
        let depth = u32::from(self.det.rx_depth);
        let uart = matches!(self.cfg.protocol, Protocol::Uart { .. });
        // One character per word. An SM4350 at 3 Mbaud never handed over a
        // word that the peer had filled in part, however long RX was idle.
        let rx = if uart && !uart_dma {
            [0xf, 0]
        } else {
            wire::packing(!uart)
        };
        let tx = rx;
        m.write(GENI_CGC_CTRL, read(m, GENI_CGC_CTRL)? | 0x7f);
        m.write(SE_DMA_GENERAL_CFG, read(m, SE_DMA_GENERAL_CFG)? | 15);
        m.write(GENI_OUTPUT_CTRL, 0x7f);
        m.write(GENI_FORCE_DEFAULT_REG, 1);
        m.write(SE_GSI_EVENT_EN, 0);
        m.write(SE_DMA_TX_IRQ_CLR, u32::MAX);
        m.write(SE_DMA_RX_IRQ_CLR, u32::MAX);
        m.write(SE_GENI_DMA_MODE_EN, 0);
        m.write(SE_GENI_TX_WATERMARK_REG, 0);
        m.write(SE_GENI_RX_WATERMARK_REG, depth - 1);
        // linux: rx_fifo_depth - 2, twice that much of single characters.
        // The peer sends a few more before it sees RFR.
        let spare = match (uart, uart_dma) {
            (true, false) => (depth / 2).min(4),
            (true, true) => 2.min(depth - 1),
            _ => 0,
        };
        m.write(SE_GENI_RX_RFR_WATERMARK_REG, depth - spare);
        m.write(SE_GENI_M_IRQ_EN, 0x7f00_7e3f);
        m.write(SE_GENI_S_IRQ_EN, 0x0f00_7e3f);
        if self.cfg.wrapper != Wrapper::Sm8850Hub {
            m.write(SE_GENI_CLK_SEL, self.cfg.clock_index.into());
        }
        m.write(SE_GENI_TX_PACKING_CFG0, tx[0]);
        m.write(SE_GENI_TX_PACKING_CFG1, tx[1]);
        m.write(SE_GENI_RX_PACKING_CFG0, rx[0]);
        m.write(SE_GENI_RX_PACKING_CFG1, rx[1]);
        m.write(SE_GENI_BYTE_GRAN, 0);
        match self.cfg.protocol {
            Protocol::I2c { hz } => {
                let (clk, scl) = self.i2c_timing(hz)?;
                m.write(GENI_SER_M_CLK_CFG, clk);
                m.write(SE_I2C_SCL_COUNTERS, scl);
            }
            Protocol::Spi => {
                m.write(SE_SPI_LOOPBACK, 0);
                m.write(SE_SPI_DEMUX_OUTPUT_INV, 0);
                m.write(SE_SPI_TRANS_CFG, 0);
                m.write(SE_SPI_WORD_LEN, 4);
                m.write(SE_SPI_PRE_POST_CMD_DLY, 0);
                m.write(SE_SPI_DELAY_COUNTERS, 0);
            }
            Protocol::Uart { baud, flow } => {
                // linux: msm_geni_serial_port_setup and msm_geni_serial_termios_cfg.
                let clk = wire::clock(self.cfg.source_hz, baud * 16)
                    .ok_or(Error::Invalid(Invalid::Clock))?;
                m.write(GENI_SER_M_CLK_CFG, clk);
                m.write(GENI_SER_S_CLK_CFG, clk);
                m.write(SE_UART_TX_TRANS_CFG, if flow { 0 } else { 2 });
                if !uart_dma {
                    m.write(crate::regs::SE_UART_MANUAL_RFR, 0);
                }
                m.write(SE_UART_RX_TRANS_CFG, 0);
                m.write(SE_UART_TX_WORD_LEN, 8);
                m.write(SE_UART_TX_STOP_BIT_LEN, 0);
                m.write(SE_UART_RX_WORD_LEN, 8);
                m.write(SE_UART_RX_STALE_CNT, 160);
                m.write(SE_UART_TX_PARITY_CFG, 0);
                m.write(SE_UART_RX_PARITY_CFG, 0);
                m.write(SE_GENI_RX_WATERMARK_REG, depth.min(3) - 1);
                m.write(SE_GENI_M_IRQ_EN, 0xb300_003f);
                if uart_dma {
                    m.write(crate::regs::SE_GENI_CFG_REG80, 0x431c);
                } else {
                    m.write(SE_GENI_S_CMD0, (1 << 27) | (1 << 7));
                }
            }
        }
        read(m, SE_GENI_STATUS)?;
        Ok(())
    }
}
