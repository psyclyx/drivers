//! Reconfiguration of a live ADC.
use super::{Batch, Controller, Fault, HOLD, Invalid, MODE, Result, S2, bus};
use crate::profile::Cadence;
use hw::{Diag, Sleep};
use spmi::Spmi;
const ENTRY: u8 = 0x5d;
const PARALLEL: u8 = 0x80;

enum Update {
    Sense(u8),
    Rate([u8; 3]),
}
impl Controller {
    pub(super) async fn checked<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if !self
            .cfg
            .page
            .update_checked(b, h, register, mask, value)
            .await
            .map_err(bus)?
        {
            return Err(Fault::Readback(register).into());
        }
        Ok(())
    }
    pub(super) async fn write_pair<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
        data: [u8; 2],
    ) -> Result<()> {
        let mut actual = [0; 2];
        self.read(b, h, register, &mut actual).await?;
        if actual != data {
            self.cfg
                .page
                .write(b, h, register, &data)
                .await
                .map_err(bus)?;
            self.read(b, h, register, &mut actual).await?;
            if actual != data {
                return Err(Fault::Readback(register).into());
            }
        }
        Ok(())
    }
    /// Return a completed drain if the subsequent handoff was interrupted.
    /// Call once after failure or cancellation and before another handoff.
    /// Discard when the pack identity changed.
    pub const fn take_interrupted(&mut self) -> Option<Batch> {
        self.pending.take()
    }
    /// Change the parallel current input with the secondary charger off.
    /// Return the complete and partial samples preceding the switch, only
    /// when a change was necessary. Disabling is allowed after pack removal.
    /// linux: process_rt_fifo_data.
    pub async fn parallel<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enable: bool,
    ) -> Result<Option<Batch>> {
        self.active()?;
        let next = if enable { PARALLEL } else { 0 };
        if enable {
            self.present(b, h).await?;
        }
        if self.cfg.page.byte(b, h, MODE).await.map_err(bus)? & PARALLEL == next {
            return Ok(None);
        }
        self.change(b, h, Update::Sense(next)).await
    }
    /// Read S2 and S3 timing from hardware.
    pub async fn cadence<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Cadence> {
        self.active()?;
        let mut data = [0; 3];
        self.read(b, h, S2, &mut data[..2]).await?;
        data[2] = self.cfg.page.byte(b, h, ENTRY).await.map_err(bus)?;
        Cadence::decode(data)
    }
    /// Reconfigure S2 timing and S3 entry length under the same hold as
    /// the preceding FIFO drain. Identical effective settings are a no-op.
    /// linux: qg_config_s2_state and qg_update_fifo_length.
    pub async fn retime<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cadence: Cadence,
    ) -> Result<Option<Batch>> {
        let data = cadence.encode()?;
        if self.cadence(b, h).await? == Cadence::decode(data)? {
            return Ok(None);
        }
        self.change(b, h, Update::Rate(data)).await
    }
    async fn change<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        change: Update,
    ) -> Result<Option<Batch>> {
        let range = self.active()?;
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let present = self.cfg.page.byte(b, h, super::STATUS).await.map_err(bus)? & 1 != 0;
        if !present && !matches!(change, Update::Sense(0)) {
            return Err(Fault::Missing.into());
        }
        let result = async {
            self.begin(b, h, HOLD).await?;
            if present {
                let batch = self.drain(b, h, range, true).await?;
                if !batch.entries().is_empty() || batch.tail().is_some() {
                    self.pending = Some(batch);
                }
            }
            match change {
                Update::Sense(value) => self.checked(b, h, MODE, PARALLEL, value).await,
                Update::Rate([mode, time, entry]) => {
                    self.checked(b, h, S2, 0x3f, mode).await?;
                    self.checked(b, h, S2 + 1, u8::MAX, time).await?;
                    self.checked(b, h, ENTRY, 7, entry).await
                }
            }
        }
        .await;
        self.finish(b, h, HOLD, result).await?;
        Ok(self.take_interrupted())
    }
}
