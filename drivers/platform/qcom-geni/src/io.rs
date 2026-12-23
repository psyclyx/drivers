//! FIFO service. linux: geni_i2c_irq, geni_i2c_xfer, spi_geni_transfer_one,
//! handle_rx, handle_tx, msm_geni_serial_isr.
use crate::{
    Controller, Error, Fault, Invalid, Protocol, Result, State, Unsupported, Wait,
    ctrl::read,
    regs::{
        GENI_SER_M_CLK_CFG, SE_GENI_M_CMD0, SE_GENI_M_IRQ_CLEAR, SE_GENI_M_IRQ_STATUS,
        SE_GENI_RX_FIFO, SE_GENI_RX_FIFO_STATUS, SE_GENI_S_IRQ_CLEAR, SE_GENI_S_IRQ_STATUS,
        SE_GENI_STATUS, SE_GENI_TX_FIFO, SE_GENI_TX_FIFO_STATUS, SE_IRQ_EN, SE_SPI_CPHA,
        SE_SPI_CPOL, SE_SPI_DEMUX_SEL, SE_SPI_RX_TRANS_LEN, SE_SPI_TX_TRANS_LEN,
        SE_UART_TX_TRANS_LEN,
    },
    wire,
};
use core::time::Duration;
use hw::{Bound, Diag, Field, Mmio, Sleep, lifecycle::enter, wait};
use i2c::{Adapter, Buf, Func, I2c, Msg};
use spi::{Client, Cursor, Spi, Transfer};

pub(crate) fn check_status(protocol: Protocol, status: u32) -> Result<()> {
    if matches!(protocol, Protocol::I2c { .. }) {
        if status & (1 << 13) != 0 {
            return Err(Error::Device(Fault::Arbitration));
        }
        if status & (1 << 10) != 0 {
            return Err(Error::Device(Fault::Nak));
        }
        if status & (1 << 12) != 0 {
            return Err(Error::Device(Fault::Bus));
        }
    }
    if status & 0x3300_003e != 0 {
        return Err(Error::Device(Fault::Command(status)));
    }
    Ok(())
}
pub(crate) fn validate(msgs: &[Msg<'_>]) -> Result<()> {
    if msgs.is_empty() {
        return Err(Error::Invalid(Invalid::Length));
    }
    for msg in msgs {
        if msg.addr.is_ten_bit() || !msg.flags.is_empty() {
            return Err(Error::Unsupported(Unsupported::Message));
        }
        if msg.is_empty() || msg.len() > u16::MAX as usize {
            return Err(Error::Invalid(Invalid::Length));
        }
    }
    Ok(())
}
pub(crate) fn i2c_bound(bound: Bound, len: u32, hz: u32) -> Bound {
    // linux: qcom_geni_i2c_calc_timeout.
    let extra = Duration::from_micros(u64::from(len) * 9_000_000 / u64::from(hz) * 10);
    bound.with_limit(bound.limit.saturating_add(extra))
}
enum Data<'a, 'b> {
    Duplex(Cursor<'a, 'b>),
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}
impl Data<'_, '_> {
    fn complete(&self) -> bool {
        match self {
            Self::Duplex(c) => c.complete(),
            Self::Read(r) => r.is_empty(),
            Self::Write(t) => t.is_empty(),
        }
    }
    fn tx_word(&mut self) -> Option<u32> {
        let mut bytes = [0; 4];
        match self {
            Self::Duplex(c) if c.remaining() != 0 => {
                for b in bytes.iter_mut().take(c.remaining()) {
                    *b = c.output()?;
                }
            }
            Self::Write(t) if !t.is_empty() => {
                let n = t.len().min(4);
                bytes[..n].copy_from_slice(&t[..n]);
                *t = &t[n..];
            }
            _ => return None,
        }
        Some(u32::from_le_bytes(bytes))
    }
    fn receive(&mut self, b: u8) -> Result<()> {
        match self {
            Self::Duplex(c) if c.pending() != 0 => {
                c.input(b);
                Ok(())
            }
            Self::Read(r) if !r.is_empty() => {
                r[0] = b;
                *r = &mut core::mem::take(r)[1..];
                Ok(())
            }
            _ => Err(Error::Device(Fault::Count)),
        }
    }
}

impl<M: Mmio> Controller<M> {
    #[inline]
    fn rx_word(&self) -> Result<u32> {
        // 0xffffffff is valid data. Qualify removal on the status register.
        let word = self.regs.read(SE_GENI_RX_FIFO);
        if word == u32::MAX {
            read(&self.regs, SE_GENI_STATUS)?;
        }
        Ok(word)
    }
    #[inline]
    fn rx_level(&self) -> Result<usize> {
        let level = read(&self.regs, SE_GENI_RX_FIFO_STATUS)?;
        wire::rx_bytes(level, self.det.rx_depth).ok_or(Error::Device(Fault::Count))
    }
    fn service(&self, data: &mut Data<'_, '_>) -> Result<bool> {
        let m = &self.regs;
        let status = read(m, SE_GENI_M_IRQ_STATUS)?;
        if status != 0 {
            m.write(SE_GENI_M_IRQ_CLEAR, status);
        }
        check_status(self.cfg.protocol, status)?;
        if !matches!(data, Data::Write(_)) {
            let n = self.rx_level()?;
            for i in (0..n).step_by(4) {
                for byte in self.rx_word()?.to_le_bytes().into_iter().take(n - i) {
                    data.receive(byte)?;
                }
            }
        }
        if status & 1 != 0 {
            return if data.complete() {
                Ok(true)
            } else {
                Err(Error::Device(Fault::Count))
            };
        }
        if !matches!(data, Data::Read(_)) {
            let used = read(m, SE_GENI_TX_FIFO_STATUS)? & 0x0fff_ffff;
            let mut space = u32::from(self.det.tx_depth)
                .checked_sub(used)
                .ok_or(Error::Device(Fault::Count))?;
            if let Data::Duplex(c) = data {
                // Bound queued output by the space for its replies.
                space = space.min(
                    u32::from(self.det.rx_depth).saturating_sub(c.pending().div_ceil(4) as u32),
                );
            }
            for _ in 0..space {
                let Some(word) = data.tx_word() else { break };
                m.write(SE_GENI_TX_FIFO, word);
            }
        }
        Ok(false)
    }
    async fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: u32,
        mut data: Data<'_, '_>,
        bound: Bound,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Busy);
        self.regs.write(SE_GENI_M_IRQ_CLEAR, u32::MAX);
        self.regs.write(SE_GENI_M_CMD0, cmd);
        let r = wait::until(h, Wait::Command, bound, || match self.service(&mut data) {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await
        .unwrap_or_else(|e| Err(e.into()));
        match r {
            Ok(()) => enter(h, &mut self.state, State::Running),
            Err(Error::Gone) => enter(h, &mut self.state, State::Failed),
            Err(_) => {
                // STOP_STRETCH or CS may remain asserted. Never replay a write.
                self.start(h).await?;
            }
        }
        r
    }
    pub(crate) fn uart(&self) -> Result<()> {
        if self.state != State::Running || !matches!(self.cfg.protocol, Protocol::Uart { .. }) {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Queue one byte, or return false if the main sequencer is busy.
    #[inline]
    pub fn put(&mut self, byte: u8) -> Result<bool> {
        self.uart()?;
        if read(&self.regs, SE_GENI_STATUS)? & 1 != 0 {
            return Ok(false);
        }
        self.regs.write(SE_UART_TX_TRANS_LEN, 1);
        self.regs.write(SE_GENI_M_CMD0, 1 << 27);
        self.regs.write(SE_GENI_TX_FIFO, u32::from(byte));
        Ok(true)
    }
    /// Drain queued input, one character per word.
    #[inline]
    pub fn read_uart(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.uart()?;
        let mut used = 0;
        while used < dst.len() {
            let level = read(&self.regs, SE_GENI_RX_FIFO_STATUS)?;
            let words = wire::rx_words(level, self.det.rx_depth);
            let words = words.ok_or(Error::Device(Fault::Count))?;
            if words == 0 {
                break;
            }
            for to in dst[used..].iter_mut().take(words) {
                *to = self.rx_word()? as u8;
                used += 1;
            }
        }
        Ok(used)
    }
    /// Wait until the last character has left the transmitter.
    pub async fn flush<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        self.uart()?;
        wait::bit(
            h,
            Wait::Drain,
            &self.regs,
            SE_GENI_STATUS,
            Field::<u32>::bit(0),
            false,
            self.cfg.timeouts.drain,
        )
        .await?;
        Ok(())
    }
    /// Gate the UART's main and secondary interrupts.
    pub fn uart_interrupts(&mut self, enabled: bool) -> Result<()> {
        self.uart()?;
        self.regs.write(SE_IRQ_EN, if enabled { 12 } else { 0 });
        Ok(())
    }
    /// Obtain the UART handler. I²C and SPI poll their own completion bits.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.uart()?;
        Ok(IrqHandle(self.regs.clone()))
    }
    /// Report TX sequencer errors. The caller handles RX parity, framing
    /// and break indications in the secondary snapshot alongside the data.
    pub fn on_irq(&mut self, irq: Irq) -> Result<()> {
        self.uart()?;
        if irq.main & 0x3000_000e != 0 {
            return Err(Error::Device(Fault::Command(irq.main)));
        }
        Ok(())
    }
}
/// Interrupt snapshot.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Irq {
    /// TX and secondary summary.
    pub main: u32,
    /// RX, parity, framing and break.
    pub secondary: u32,
}
/// UART interrupt context.
#[derive(Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Acknowledge observed bits, secondary first.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let main = read(&self.0, SE_GENI_M_IRQ_STATUS)?;
        let secondary = read(&self.0, SE_GENI_S_IRQ_STATUS)?;
        self.0.write(SE_GENI_S_IRQ_CLEAR, secondary);
        self.0.write(SE_GENI_M_IRQ_CLEAR, main);
        Ok(Irq { main, secondary })
    }
}

impl<M: Mmio> Adapter for Controller<M> {
    type Error = Error;
    fn functionality(&self) -> Func {
        if matches!(self.cfg.protocol, Protocol::I2c { .. }) {
            Func::I2C | Func::SMBUS_EMUL.without(Func::SMBUS_QUICK)
        } else {
            Func::NONE
        }
    }
}
impl<M: Mmio> I2c for Controller<M> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        let Protocol::I2c { hz } = self.cfg.protocol else {
            return Err(Error::Invalid(Invalid::State));
        };
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        validate(msgs)?;
        let last = msgs.len() - 1;
        for (i, msg) in msgs.iter_mut().enumerate() {
            let cmd = wire::i2c_command(msg.addr.raw() as u8, msg.is_read(), i != last);
            let len = msg.len() as u32;
            let bound = i2c_bound(self.cfg.timeouts.i2c, len, hz);
            let (reg, data) = match &mut msg.buf {
                Buf::Read(r) => (SE_SPI_RX_TRANS_LEN, Data::Read(r)),
                Buf::Write(t) => (SE_SPI_TX_TRANS_LEN, Data::Write(t)),
            };
            self.regs.write(reg, len);
            self.command(h, cmd, data, bound).await?;
        }
        Ok(())
    }
}
impl<M: Mmio> Controller<M> {
    pub(crate) fn spi_clock(&self, client: Client) -> Result<u32> {
        if self.cfg.protocol != Protocol::Spi {
            return Err(Invalid::State.into());
        }
        if client.cs >= 4 {
            return Err(Invalid::Select.into());
        }
        wire::clock(self.cfg.source_hz, client.max_hz).ok_or(Invalid::Clock.into())
    }
    fn spi_format(&self, client: Client, clk: u32) {
        let m = &self.regs;
        m.write(GENI_SER_M_CLK_CFG, clk);
        m.write(SE_SPI_CPHA, u32::from(client.mode.cpha()));
        m.write(SE_SPI_CPOL, u32::from(client.mode.cpol()) << 2);
        m.write(SE_SPI_DEMUX_SEL, client.cs.into());
    }
    // linux: spi-msm-geni.c spi_geni_transfer_one. Program the idle
    // polarity first when a GPIO selects the target before M_CMD0.
    pub(crate) fn external(&self, client: Client, word: spi::Word) -> Result<()> {
        if word != spi::Word::Byte {
            return Err(Invalid::Length.into());
        }
        self.spi_format(client, self.spi_clock(client)?);
        let polarity = read(&self.regs, SE_SPI_CPOL)?;
        if polarity & 4 != u32::from(client.mode.cpol()) << 2 {
            return Err(Fault::Polarity(polarity).into());
        }
        Ok(())
    }
}
impl<M: Mmio> spi::external::Preflight for Controller<M> {
    fn preflight(&mut self, client: Client, word: spi::Word, bytes: usize) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if bytes > 0xff_ffff {
            return Err(Invalid::Length.into());
        }
        self.external(client, word)
    }
}
impl<M: Mmio> Spi for Controller<M> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let clk = self.spi_clock(client)?;
        let data = Cursor::new(ops)
            .filter(|c| c.total() <= 0xff_ffff)
            .ok_or(Error::Invalid(Invalid::Length))?;
        let len = data.total() as u32;
        self.spi_format(client, clk);
        let m = &self.regs;
        m.write(SE_SPI_TX_TRANS_LEN, len);
        m.write(SE_SPI_RX_TRANS_LEN, len);
        self.command(h, 3 << 27, Data::Duplex(data), self.cfg.timeouts.spi)
            .await
    }
}
