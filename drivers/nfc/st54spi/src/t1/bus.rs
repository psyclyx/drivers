//! AOSP: esehal/src/transport.c, block_send, block_recv.
use super::{Buffer, Config, Session};
use crate::{Controller, Error, Fault, Result, Wait, pins::Connection};
use hw::{
    Diag, Sleep,
    wait::{Paced, delay},
};
use iso7816::{
    atr::Atr,
    t1::{Block, Control, Function},
};
use spi::Spi;

pub(super) struct Bus<'a, S: ?Sized, P> {
    pub controller: &'a mut Controller,
    pub spi: &'a mut S,
    pub pins: &'a mut P,
    pub scratch: &'a mut Buffer,
    pub cfg: Config,
}
pub(super) fn retryable(error: Error) -> bool {
    matches!(
        error,
        Error::Device(Fault::Frame(iso7816::Error::Checksum))
            | Error::Timeout {
                waiting_for: Wait::Block,
                ..
            }
    )
}
impl<S: Spi + ?Sized, P: Connection<S>> Bus<'_, S, P> {
    pub(super) async fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        control: Control,
        info: &[u8],
    ) -> Result<()> {
        let block = Block {
            address: self.cfg.address,
            control,
            info,
        };
        let n = block
            .encode(self.scratch, self.cfg.checksum)
            .map_err(Fault::Frame)?;
        self.controller
            .write(self.spi, self.pins, h, &self.scratch[..n])
            .await
    }
    async fn nad<H: Sleep + Diag + ?Sized>(&mut self, h: &H, scale: u8) -> Result<()> {
        let block = self.cfg.block;
        let bound = block.with_limit(block.limit.saturating_mul(u32::from(scale)));
        let mut wait = Paced::start(h, Wait::Block, bound);
        delay(h, bound.poll).await;
        loop {
            self.controller
                .read(self.spi, self.pins, h, &mut self.scratch[..1])
                .await?;
            if self.scratch[0] == self.cfg.address.reversed().bits() {
                wait.ready(());
                return Ok(());
            }
            // A byte before the expected NAD may be unrelated payload.
            // Keep it out of timeout diagnostics.
            wait.not_yet(0u8).await?;
        }
    }
    pub(super) async fn receive<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        scale: u8,
    ) -> Result<Block<'_>> {
        self.nad(h, scale).await?;
        // Read PCB, LEN and one or two prefetched bytes. The last
        // read is exactly LEN bytes, irrespective of the checksum.
        let first = 3 + self.cfg.checksum.width();
        self.controller
            .read(self.spi, self.pins, h, &mut self.scratch[1..first])
            .await?;
        let total = self
            .cfg
            .checksum
            .size(self.scratch[2])
            .map_err(Fault::Frame)?;
        if total > first {
            self.controller
                .read(self.spi, self.pins, h, &mut self.scratch[first..total])
                .await?;
        }
        Block::parse(&self.scratch[..total], self.cfg.checksum).map_err(|e| Fault::Frame(e).into())
    }
}
impl Session {
    async fn request<S: Spi + ?Sized, P: Connection<S>, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Bus<'_, S, P>,
        h: &H,
        function: Function,
    ) -> Result<()> {
        let control = Control::Supervisory {
            function,
            response: false,
        };
        let expected = Control::Supervisory {
            function,
            response: true,
        };
        let size = [self.cfg.ifsd];
        let info = if function == Function::Ifs {
            &size[..]
        } else {
            &[]
        };
        let mut attempts = self.cfg.retries.attempts;
        loop {
            io.send(h, control, info).await?;
            let frame = match io.receive(h, 1).await {
                Err(e) if attempts > 1 && retryable(e) => {
                    attempts -= 1;
                    continue;
                }
                other => other?,
            };
            if frame.control != expected {
                return Err(Fault::Sequence.into());
            }
            if function == Function::Reset {
                if !frame.info.is_empty() {
                    let answer = Atr::body(frame.info).map_err(Fault::Frame)?;
                    if let Some(ifsc) = answer.ifsc {
                        self.ifsc = ifsc;
                    }
                    self.answer[..frame.info.len()].copy_from_slice(frame.info);
                }
                self.length = frame.info.len() as u8;
            } else if frame.info != info {
                return Err(Fault::Sequence.into());
            }
            return Ok(());
        }
    }
    pub(super) async fn initialize<S: Spi + ?Sized, P: Connection<S>, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Bus<'_, S, P>,
        h: &H,
        reset: bool,
    ) -> Result<()> {
        self.request(
            io,
            h,
            if reset {
                Function::Reset
            } else {
                Function::Resync
            },
        )
        .await?;
        self.tx = false;
        self.rx = false;
        self.request(io, h, Function::Ifs).await
    }
}
