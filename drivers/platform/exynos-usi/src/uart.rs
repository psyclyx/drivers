//! Byte-oriented [`Uart`] adapter for a running port.
//!
//! linux: exynos_tty.c, exynos_serial_set_termios, disable_auto_flow_control,
//! enable_auto_flow_control and exynos_serial_set_mctrl. The divider pair
//! is written while the peer is quiescent, without resetting the FIFOs.
use crate::{
    Controller, Error, Fault, Invalid, Protocol, Result,
    ctrl::read,
    regs::{S3C2410_UBRDIV, S3C2410_UMCON, S3C2410_UTRSTAT, S3C2443_DIVSLOT},
    wire,
};
use ::uart::{Flow, Line, Uart};
use hw::{Diag, Mmio, Sleep};

impl<M: Mmio> Uart for Controller<M> {
    type Error = Error;

    async fn set_line<H: Sleep + Diag + ?Sized>(&mut self, h: &H, line: Line) -> Result<()> {
        self.uart()?;
        let Protocol::Uart { debug, .. } = self.cfg.protocol else {
            return Err(Invalid::State.into());
        };
        let (div, frac) = wire::baud(self.cfg.input_hz, line.baud).ok_or(Invalid::Clock)?;
        let actual = self.cfg.input_hz / ((u32::from(div) + 1) * 16 + u32::from(frac));
        if !line.accepts(actual, 20_000) {
            return Err(Invalid::Clock.into());
        }
        self.flush(h).await?;
        let m = &self.regs;
        let modem = read(m, S3C2410_UMCON)? & !0x11;
        let value = match line.flow {
            Flow::RtsCts => 1 << 4,
            Flow::Ready => 1,
            Flow::Hold => 0,
        };
        m.write(S3C2410_UMCON, modem);
        m.write(S3C2410_UBRDIV, div.into());
        m.write(S3C2443_DIVSLOT, frac.into());
        m.write(S3C2410_UMCON, modem | value);
        read(m, S3C2410_UMCON)?;
        self.cfg.protocol = Protocol::Uart {
            baud: line.baud,
            flow: line.flow == Flow::RtsCts,
            debug,
        };
        Ok(())
    }

    #[inline]
    fn write(&mut self, src: &[u8]) -> Result<usize> {
        self.uart()?;
        for (n, &byte) in src.iter().enumerate() {
            if !self.put(byte)? {
                return Ok(n);
            }
        }
        Ok(src.len())
    }
    #[inline]
    fn read(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.uart()?;
        for (n, out) in dst.iter_mut().enumerate() {
            let Some(rx) = self.get()? else {
                return Ok(n);
            };
            if rx.errors != 0 {
                return Err(Fault::Line(rx.errors).into());
            }
            *out = rx.byte;
        }
        Ok(dst.len())
    }
    #[inline]
    fn tx_idle(&mut self) -> Result<bool> {
        self.uart()?;
        Ok(read(&self.regs, S3C2410_UTRSTAT)? & 4 != 0)
    }
}
