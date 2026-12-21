//! Camera transfers. Command lists are validated in full by Config
//! before entering any function that copies a returned byte.
use crate::{
    Addressing, Buffers, Bus, Command, Controller, Error, Gate, Invalid, Poll, Register, Result,
    State, Target, Wait, Write,
};
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};

/// An addressed raw transfer. A calibration page may use an alias.
#[derive(Clone, Copy)]
pub(crate) struct Window<T> {
    pub target: T,
    pub offset: u32,
    pub addressing: Addressing,
}

impl<T: Target> Controller<T> {
    pub(crate) async fn sample<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        target: T,
        reg: Register,
    ) -> Result<u32> {
        let header = self.cfg.offset.address(reg.offset, T::SPI, false)?;
        let mut raw = [0; 4];
        let data = &mut raw[..reg.width.bytes()];
        b.fetch(h, target, header.bytes(), data).await?;
        reg.width.unpack(data)
    }
    pub(crate) async fn put<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        target: T,
        op: Write,
    ) -> Result<()> {
        let mut frame = [0; 8];
        let end = op.encode(self.cfg.offset, T::SPI, &mut frame)?;
        b.store(h, target, &frame[..end]).await?;
        if !op.delay.is_zero() {
            delay(h, op.delay).await;
        }
        Ok(())
    }
    pub(crate) async fn poll<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        target: T,
        poll: Poll,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Value(poll.reg.offset), poll.bound);
        loop {
            let raw = self.sample(b, h, target, poll.reg).await?;
            if poll.matches(raw) {
                return wait.ready(Ok(()));
            }
            wait.not_yet(raw).await?;
        }
    }

    pub(crate) async fn read_batch<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        w: Window<T>,
        out: &mut [u8],
    ) -> Result<()> {
        for chunk in out.chunks_mut(usize::from(self.cfg.read_limit)) {
            let at = w
                .addressing
                .next(w.offset, self.progress.batch)
                .ok_or(Invalid::Offset(w.offset))?;
            let prefix = self.cfg.offset.address(at, T::SPI, false)?;
            b.fetch(h, w.target, prefix.bytes(), chunk).await?;
            self.progress.batch += chunk.len();
            self.progress.output += chunk.len();
        }
        Ok(())
    }

    pub(crate) async fn write_batch<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        w: Window<T>,
        bytes: &[u8],
        scratch: &mut [u8],
    ) -> Result<()> {
        let n = self.cfg.offset.bytes();
        for chunk in bytes.chunks(usize::from(self.cfg.write_limit)) {
            let at = w
                .addressing
                .next(w.offset, self.progress.batch)
                .ok_or(Invalid::Offset(w.offset))?;
            let prefix = self.cfg.offset.address(at, T::SPI, true)?;
            let end = n + chunk.len();
            scratch[..n].copy_from_slice(prefix.bytes());
            scratch[n..end].copy_from_slice(chunk);
            b.store(h, w.target, &scratch[..end]).await?;
            self.progress.batch += chunk.len();
        }
        Ok(())
    }

    pub(crate) async fn run<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        list: &[Command<'_>],
        buffers: Buffers<'_>,
    ) -> Result<()> {
        let target = self.cfg.target;
        for &command in list {
            let first = self.progress.output;
            match command {
                Command::Read(r) => {
                    let raw = self.sample(b, h, target, r).await?;
                    let end = first + r.width.bytes();
                    buffers.output[first..end].copy_from_slice(r.width.pack(raw)?.bytes());
                    self.progress.output = end;
                }
                Command::Write(op) => self.put(b, h, target, op).await?,
                Command::Modify { reg, mask, value } => {
                    let old = self.sample(b, h, target, reg).await?;
                    let bits = (old & !mask) | (value & mask);
                    self.put(b, h, target, reg.set(bits)).await?;
                }
                Command::Poll(poll) => self.poll(b, h, target, poll).await?,
                Command::ReadBatch {
                    offset,
                    len,
                    addressing,
                } => {
                    let w = Window {
                        target,
                        offset,
                        addressing,
                    };
                    self.read_batch(b, h, w, &mut buffers.output[first..first + len])
                        .await?;
                }
                Command::WriteBatch {
                    offset,
                    bytes,
                    addressing,
                } => {
                    self.write_batch(
                        b,
                        h,
                        Window {
                            target,
                            offset,
                            addressing,
                        },
                        bytes,
                        buffers.scratch,
                    )
                    .await?;
                }
                Command::Timestamp(offset) => {
                    // cam_ois_update_time emits QTimer ns, low byte first.
                    let data = h.now().as_nanos().to_le_bytes();
                    let w = Window {
                        target,
                        offset,
                        addressing: Addressing::Single,
                    };
                    self.write_batch(b, h, w, &data, &mut [0; 12]).await?;
                }
                Command::Delay(d) => delay(h, d).await,
            }
            self.progress.batch = 0;
            self.progress.completed += 1;
        }
        Ok(())
    }

    pub(crate) async fn open<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        target: T,
        gate: Gate,
    ) -> Result<()> {
        self.hold = Some((target, gate.release));
        self.put(b, h, target, gate.enable).await
    }
    pub(crate) async fn release<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some((target, release)) = self.hold {
            self.put(b, h, target, release).await?;
            self.hold = None;
        }
        Ok(())
    }

    pub(crate) async fn finish<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        state: State,
        result: Result<()>,
    ) -> Result<()> {
        if result != Err(Error::Gone) {
            self.release(b, h).await.map_err(|e| self.fail(h, e))?;
        }
        result.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, state);
        Ok(())
    }

    pub(crate) async fn cleanup<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.release_stream(b, h).await?;
        self.confirm_standby(b, h).await
    }

    // A sensor may need extra shutdown writes after releasing the
    // stream but before the counter reaches standby. Retain the
    // release across cancellation until all checks have succeeded.
    pub(crate) async fn release_stream<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.release(b, h).await.map_err(|e| self.fail(h, e))?;
        if let Some(crate::frame::Stream {
            select, release, ..
        }) = self.stream
        {
            if let Some(op) = select {
                self.put(b, h, self.cfg.target, op)
                    .await
                    .map_err(|e| self.fail(h, e))?;
            }
            self.put(b, h, self.cfg.target, release)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        Ok(())
    }

    pub(crate) async fn confirm_standby<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(p) = self.stream.and_then(|s| s.standby) {
            self.poll(b, h, self.cfg.target, p)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        self.stream = None;
        self.last_frame = None;
        Ok(())
    }
}
