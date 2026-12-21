//! Programmed I/O. linux: exynos5_i2c_xfer_msg, exynos5_i2c_irq,
//! enable_datapath, wait_for_xfer and exynos_serial_rx_chars.
use crate::{
    Controller, Error, Fault, Invalid, Protocol, Result, State, Unsupported, Wait,
    ctrl::read,
    regs::{
        HSI2C_ADDR, HSI2C_AUTO_CONF, HSI2C_CTL, HSI2C_FIFO_CTL, HSI2C_FIFO_STATUS,
        HSI2C_INT_ENABLE, HSI2C_INT_STATUS, HSI2C_RX_DATA, HSI2C_TRANS_STATUS, HSI2C_TX_DATA,
        S3C64XX_SPI_CH_CFG, S3C64XX_SPI_MODE_CFG, S3C64XX_SPI_PACKET_CNT, S3C64XX_SPI_RX_DATA,
        S3C64XX_SPI_SLAVE_SEL, S3C64XX_SPI_STATUS, S3C64XX_SPI_SWAP_CFG, S3C64XX_SPI_TX_DATA,
        S3C64XX_UINTM, S3C64XX_UINTP, S3C2410_UERSTAT, S3C2410_UFSTAT, S3C2410_URXH,
        S3C2410_UTRSTAT, S3C2410_UTXH,
    },
    secondary::{Route, Routed},
    wire,
};
use hw::{Diag, Field, Mmio, Sleep, lifecycle::enter, wait};
use i2c::{Adapter, Buf, Func, I2c, Msg};
use spi::{Client, Spi, Transfer, Word, WordCursor, Words};

impl<M: Mmio> Controller<M> {
    pub(crate) fn format(&self, word: Word) {
        let (mode, swap) = wire::spi_words(word);
        self.regs.write(S3C64XX_SPI_SWAP_CFG, swap);
        self.regs.write(S3C64XX_SPI_MODE_CFG, mode);
    }
    fn spi_mode(&self, client: Client) -> Result<(u32, core::time::Duration)> {
        let Protocol::Spi { cs, setup, .. } = self.cfg.protocol else {
            return Err(Error::Invalid(Invalid::State));
        };
        if client.cs != cs {
            return Err(Error::Unsupported(Unsupported::Select));
        }
        let hz = self.cfg.input_hz / 4;
        if self.cfg.input_hz.div_ceil(4) > client.max_hz {
            return Err(Error::Invalid(Invalid::Clock));
        }
        let mode = (u32::from(client.mode.cpol()) << 3)
            | (u32::from(client.mode.cpha()) << 2)
            | (u32::from(hz >= 30_000_000 && !client.mode.cpha()) << 6);
        Ok((mode, setup))
    }
    pub(crate) async fn begin_spi<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        word: Word,
        client: Client,
        route: Route,
    ) -> Result<u32> {
        let (mode, setup) = self.spi_mode(client)?;
        let m = &self.regs;
        m.write(S3C64XX_SPI_CH_CFG, mode);
        if word != Word::Byte {
            self.format(word);
        }
        m.write(S3C64XX_SPI_SLAVE_SEL, route.selection());
        if route == Route::Native && !setup.is_zero() {
            hw::wait::delay(h, setup).await;
        }
        Ok(mode)
    }
    pub(crate) fn end_spi(&self, word: Word, route: Route, result: Result<()>) -> Result<()> {
        self.regs.write(S3C64XX_SPI_SLAVE_SEL, 1);
        self.regs.write(S3C64XX_SPI_PACKET_CNT, 0);
        if word != Word::Byte {
            self.format(Word::Byte);
        }
        if route == Route::External && read(&self.regs, S3C64XX_SPI_SLAVE_SEL)? & 0x33 != 1 {
            return Err(Fault::Select.into());
        }
        result
    }
    pub(crate) async fn fifo_packet<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        data: &mut WordCursor<'_, '_>,
        mode: u32,
        n: u32,
    ) -> Result<()> {
        let m = &self.regs;
        let width = data.word().bytes();
        let bytes = n * width as u32;
        m.write(S3C64XX_SPI_PACKET_CNT, 0);
        m.write(S3C64XX_SPI_PACKET_CNT, n);
        m.write(S3C64XX_SPI_PACKET_CNT, n | 1 << 16);
        for _ in 0..n {
            m.write(S3C64XX_SPI_TX_DATA, data.output_le().ok_or(Fault::Fifo(n))?);
        }
        m.write(S3C64XX_SPI_CH_CFG, mode | 3);
        let bound = self
            .cfg
            .timeouts
            .for_bytes(bytes, self.cfg.input_hz / 4, false);
        wait::until(h, Wait::Spi, bound, || {
            let status = m.read(S3C64XX_SPI_STATUS);
            if status == u32::MAX {
                return Some(Err(Error::Gone));
            }
            if status & 0x3c != 0 || (status >> 15) & 0x7f > bytes {
                return Some(Err(Error::Device(Fault::Fifo(status))));
            }
            ((status >> 15) & 0x7f == bytes).then_some(Ok(()))
        })
        .await??;
        for _ in 0..n {
            let value = m.read(S3C64XX_SPI_RX_DATA);
            // A full-width word may legitimately be all ones.
            if value == u32::MAX {
                read(m, S3C64XX_SPI_STATUS)?;
            }
            if !data.input_le(value) {
                return Err(Error::Device(Fault::Fifo(n)));
            }
        }
        m.write(S3C64XX_SPI_CH_CFG, mode);

        Ok(())
    }
    async fn packet<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        data: &mut WordCursor<'_, '_>,
        client: Client,
        route: Route,
    ) -> Result<()> {
        let mode = self.begin_spi(h, data.word(), client, route).await?;
        // PACKET_CNT counts words. RX_FIFO_LVL counts bytes.
        let fifo = wire::FIFO_BYTES / data.word().bytes();
        while data.remaining() != 0 {
            let n = data.remaining().min(fifo);
            self.fifo_packet(h, data, mode, n as u32).await?;
        }
        Ok(())
    }

    fn pump(&self, buf: &mut Buf<'_>, pos: &mut usize, done: &mut bool) -> Result<bool> {
        let m = &self.regs;
        let status = read(m, HSI2C_INT_STATUS)?;
        if status != 0 {
            m.write(HSI2C_INT_STATUS, status);
        }
        if status & 0x600 != 0 {
            return Err(Error::Device(Fault::Nak));
        }
        if status & 0xf00 != 0 {
            return Err(Error::Device(Fault::Transfer(status)));
        }
        if status & 0x3c != 0 {
            return Err(Error::Device(Fault::Fifo(status)));
        }
        *done |= status & 0x80 != 0;
        // TRANSFER_DONE may precede the last FIFO bytes on Zuma. Remember
        // it across samples instead of declaring a short successful read.
        let fifo = read(m, HSI2C_FIFO_STATUS)?;
        match buf {
            Buf::Read(b) => {
                let n = ((fifo >> 16) & 127) as usize;
                if n > b.len() - *pos {
                    return Err(Error::Device(Fault::Fifo(fifo)));
                }
                for slot in &mut b[*pos..*pos + n] {
                    *slot = read(m, HSI2C_RX_DATA)? as u8;
                }
                *pos += n;
                Ok(*done && *pos == b.len())
            }
            Buf::Write(b) => {
                if *done && *pos != b.len() {
                    return Err(Error::Device(Fault::Transfer(status)));
                }
                // A port may expose less than the 64-entry maximum.
                let mut level = fifo;
                for byte in b[*pos..].iter().take(64) {
                    if level & 0x80 != 0 {
                        break;
                    }
                    m.write(HSI2C_TX_DATA, u32::from(*byte));
                    *pos += 1;
                    if *pos < b.len() {
                        level = read(m, HSI2C_FIFO_STATUS)?;
                    }
                }
                Ok(*done)
            }
        }
    }

    async fn message<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        msg: &mut Msg<'_>,
        stop: bool,
        hz: u32,
    ) -> Result<()> {
        let m = &self.regs;
        let len = msg.len() as u16;
        let read_msg = msg.is_read();
        let auto = wire::automatic(len, read_msg, stop);
        let trigger = u32::from(len.min(8)).max((read(m, HSI2C_CTL)? >> 12) & 3);
        m.write(HSI2C_FIFO_CTL, 3 | (trigger << 4) | (trigger << 16));
        m.write(HSI2C_ADDR, (7 << 24) | (u32::from(msg.addr.raw()) << 10));
        m.write(HSI2C_CTL, 8 | if read_msg { 64 } else { 128 });
        m.write(HSI2C_INT_ENABLE, 0xf80 | if read_msg { 0x42 } else { 1 });
        m.write(HSI2C_AUTO_CONF, auto);
        m.write(HSI2C_AUTO_CONF, auto | 1 << 31);
        let mut pos = 0;
        let mut done = false;
        let r = wait::until(
            h,
            Wait::I2c,
            self.cfg.timeouts.for_bytes(u32::from(len), hz, true),
            || match self.pump(&mut msg.buf, &mut pos, &mut done) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await;
        m.write(HSI2C_INT_ENABLE, 0);
        r??;
        if stop {
            wait::bit(
                h,
                Wait::Idle,
                m,
                HSI2C_TRANS_STATUS,
                Field::<u32>::bit(17),
                false,
                self.cfg.timeouts.idle,
            )
            .await?;
        }
        Ok(())
    }

    pub(crate) fn uart(&self) -> Result<()> {
        if !matches!(self.cfg.protocol, Protocol::Uart { .. }) || self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }

    /// Write a byte if space is available.
    #[inline]
    pub fn put(&mut self, byte: u8) -> Result<bool> {
        self.uart()?;
        if read(&self.regs, S3C2410_UFSTAT)? & (1 << 24) != 0 {
            return Ok(false);
        }
        self.regs.write(S3C2410_UTXH, byte.into());
        Ok(true)
    }
    /// Read a character with its associated error bits.
    #[inline]
    pub fn get(&mut self) -> Result<Option<RxByte>> {
        self.uart()?;
        let count = read(&self.regs, S3C2410_UFSTAT)? & 0x1ff;
        if count == 0 {
            return Ok(None);
        }
        let errors = read(&self.regs, S3C2410_UERSTAT)? as u8;
        let byte = read(&self.regs, S3C2410_URXH)? as u8;
        Ok(Some(RxByte { byte, errors }))
    }
    /// Wait for TX FIFO and shift register to drain.
    pub async fn flush<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        self.uart()?;
        wait::bit(
            h,
            Wait::Drain,
            &self.regs,
            S3C2410_UTRSTAT,
            Field::<u32>::bit(2),
            true,
            self.cfg.timeouts.idle,
        )
        .await?;
        Ok(())
    }
    /// Change receive, error and transmit interrupt enables.
    pub fn uart_interrupts(&mut self, rx: bool, tx: bool) -> Result<()> {
        self.uart()?;
        self.regs.write(
            S3C64XX_UINTM,
            15 ^ ((u32::from(rx) * 3) | (u32::from(tx) << 2)),
        );
        Ok(())
    }
    /// Independent UART interrupt context.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.uart()?;
        Ok(IrqHandle(self.regs.clone()))
    }
    /// Determine whether to service the RX FIFO. TX readiness is in the snapshot.
    pub fn on_irq(&self, irq: Irq) -> Result<bool> {
        self.uart()?;
        Ok(irq.rx || irq.error)
    }
}

/// UART character and UERSTAT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxByte {
    /// Received character.
    pub byte: u8,
    /// Overrun, parity, framing and break.
    pub errors: u8,
}
/// UART interrupt sources.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// RX data or timeout.
    pub rx: bool,
    /// UART line error.
    pub error: bool,
    /// TX FIFO below threshold.
    pub tx: bool,
}
/// Register-only interrupt handle.
#[derive(Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge pendings without draining the FIFO.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let pending = read(&self.0, S3C64XX_UINTP)? & 7;
        self.0.write(S3C64XX_UINTP, pending);
        Ok(Irq {
            rx: pending & 1 != 0,
            error: pending & 2 != 0,
            tx: pending & 4 != 0,
        })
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
        let Protocol::I2c { hz, reset_before } = self.cfg.protocol else {
            return Err(Error::Invalid(Invalid::State));
        };
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        if msgs.is_empty() {
            return Err(Error::Invalid(Invalid::Length));
        }
        for msg in msgs.iter() {
            if msg.addr.is_ten_bit() || !msg.flags.is_empty() {
                return Err(Error::Unsupported(Unsupported::Message));
            }
            if msg.is_empty() || msg.len() > u16::MAX as usize {
                return Err(Error::Invalid(Invalid::Length));
            }
        }
        if reset_before {
            self.reset_i2c(hz)?;
        }
        let last = msgs.len() - 1;
        enter(h, &mut self.state, State::Busy);
        for (i, msg) in msgs.iter_mut().enumerate() {
            if let Err(e) = self.message(h, msg, i == last, hz).await {
                enter(h, &mut self.state, State::Failed);
                if e != Error::Gone {
                    self.start(h).await?;
                }
                return Err(e);
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
// linux: spi-s3c64xx.c enable_cs/disable_cs, qm35s/qmrom_spi.c
// qmrom_spi_set_cs_level. The selected target sees no data clocks.
impl<M: Mmio> spi::Select for Controller<M> {
    fn set_cs(&mut self, h: &(impl Diag + ?Sized), client: Client, asserted: bool) -> Result<()> {
        let Protocol::Spi { cs, .. } = self.cfg.protocol else {
            return Err(Invalid::State.into());
        };
        if client.cs != cs {
            return Err(Unsupported::Select.into());
        }
        if self.state != State::Running && (asserted || self.state != State::Selected) {
            return Err(Invalid::State.into());
        }
        if asserted {
            let mode = (u32::from(client.mode.cpol()) << 3) | (u32::from(client.mode.cpha()) << 2);
            self.regs.write(S3C64XX_SPI_CH_CFG, mode);
        }
        let inactive = u32::from(!asserted);
        self.regs.write(S3C64XX_SPI_SLAVE_SEL, inactive);
        let result = read(&self.regs, S3C64XX_SPI_SLAVE_SEL).and_then(|v| {
            if v & 1 == inactive {
                Ok(())
            } else {
                Err(Fault::Select.into())
            }
        });
        let next = match result {
            Err(_) => State::Failed,
            Ok(()) if asserted => State::Selected,
            Ok(()) => State::Running,
        };
        enter(h, &mut self.state, next);
        result
    }
}
// linux: spi-s3c64xx.c enable_cs. Establish the new idle clock
// polarity before an external GPIO selects the peripheral.
impl<M: Mmio> spi::external::Preflight for Controller<M> {
    fn preflight(&mut self, client: Client, _: Word, _: usize) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let (mode, _) = self.spi_mode(client)?;
        self.regs.write(S3C64XX_SPI_CH_CFG, mode);
        if (read(&self.regs, S3C64XX_SPI_CH_CFG)? ^ mode) & 0x0f != 0 {
            return Err(Fault::Select.into());
        }
        Ok(())
    }
}
impl<M: Mmio> Spi for Controller<M> {
    type Error = Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<()>> {
        self.transfer_words(h, client, Word::Byte, ops)
    }
}
impl<M: Mmio> Words for Controller<M> {
    fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<()>> {
        self.routed(h, client, word, ops, Route::Native)
    }
}
impl<M: Mmio> Routed for Controller<M> {
    async fn routed<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
        route: Route,
    ) -> Result<()> {
        if self.state != State::Running || !matches!(self.cfg.protocol, Protocol::Spi { .. }) {
            return Err(Error::Invalid(Invalid::State));
        }
        let mut data = WordCursor::new(ops, word).ok_or(Error::Invalid(Invalid::Length))?;
        enter(h, &mut self.state, State::Busy);
        let r = self.packet(h, &mut data, client, route).await;
        if matches!(r, Err(Error::Invalid(_) | Error::Unsupported(_))) {
            enter(h, &mut self.state, State::Running);
            return r;
        }
        let r = self.end_spi(word, route, r);
        match r {
            Ok(()) => enter(h, &mut self.state, State::Running),
            Err(Error::Gone) => enter(h, &mut self.state, State::Failed),
            Err(_) => self.start(h).await?,
        }
        r
    }
}
