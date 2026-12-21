//! Sleep FIFO transition, S7 conversion and battery replacement.
use super::{COUNT, Controller, Fault, HOLD, Invalid, Restart, Result, STATUS, State, Wait, bus};
use crate::{
    Batch, Range, Sample,
    profile::{Cadence, Wake},
    wire,
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};
use spmi::Spmi;
const LATCHED: u8 = 0x18;
const STATE_TRIGGER: u8 = 0x40;
const START_S7: u8 = 8;
const S5: u8 = 0x60;
const S7: u8 = 0x64;
const S7_RESULT: u8 = 0x70;
const S3_RESULT: u8 = 0x74;
const LAST_SLEEP: u8 = 0xcc;
impl Controller {
    /// Disable S5 validation and set S7 ADC delay to 512 ms for the
    /// full PMIC5 QG. Carry this out once during configuration.
    /// linux: qg_hw_init.
    pub async fn setup_ocv<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?;
        self.checked(b, h, S5, 0x80, 0).await?;
        self.checked(b, h, S7, 0xf, 10).await
    }
    /// Last S3 sleep voltage in microvolts. Unlike a qualified OCV this
    /// only indicates that a sleep measurement took place.
    pub async fn sleep_voltage<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        self.active()?;
        self.present(b, h).await?;
        let mut data = [0; 2];
        self.read(b, h, LAST_SLEEP, &mut data).await?;
        let code = u16::from_le_bytes(data);
        if code == 0x8000 {
            return Err(Fault::Sample.into());
        }
        Ok(wire::voltage(code))
    }
    /// Process the FIFO before releasing the parent bus. Service pending
    /// events first. Leave a charging pack at its active cadence. For a
    /// discharging pack, optionally supply the S2 sleep cadence. Otherwise
    /// drain only if required for sleep qualification.
    /// linux: process_suspend.
    pub async fn suspend<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        charging: bool,
        sleep: Option<Cadence>,
    ) -> Result<Option<Batch>> {
        self.active()?;
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let data = if charging {
            None
        } else if let Some(cadence) = sleep {
            self.retime(b, h, cadence).await?
        } else {
            let cadence = self.cadence(b, h).await?;
            let count = self.cfg.page.byte(b, h, COUNT).await.map_err(bus)? & 15;
            if cadence.drain_before_sleep(count) {
                Some(self.snapshot(b, h).await?)
            } else {
                None
            }
        };
        enter(h, &mut self.state, State::Suspended);
        Ok(data)
    }
    /// Recover sticky wake events before clearing them. A latched FIFO
    /// completion requires the normal FIFO worker. Restore the active
    /// cadence separately with `retime` after processing the wakeup.
    /// linux: process_resume.
    pub async fn resume<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Wake> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let range = self.range.ok_or(Invalid::State)?;
        let events = self.read_events(b, h).await?;
        let completed = self.cfg.page.byte(b, h, LATCHED).await.map_err(bus)? & 8 != 0;
        let relaxed = if events.present() && !events.removed() && events.good_ocv() {
            Some(self.read_ocv(b, h, range, S3_RESULT).await?)
        } else {
            None
        };
        self.clear_events(b, h, events).await?;
        enter(h, &mut self.state, State::Running);
        Ok(Wake {
            events,
            completed,
            relaxed,
        })
    }
    pub(super) async fn read_ocv<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        range: Range,
        offset: u8,
    ) -> Result<Sample> {
        let mut bytes = [0; 4];
        self.read(b, h, offset, &mut bytes).await?;
        let [v0, v1, i0, i1] = bytes;
        range.sample(u16::from_le_bytes([v0, v1]), u16::from_le_bytes([i0, i1]))
    }
    async fn power_on<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        range: Range,
        bound: Bound,
    ) -> Result<Sample> {
        let mut poll = Paced::start(h, Wait::Ready, bound);
        loop {
            let status = self.cfg.page.byte(b, h, STATUS).await.map_err(bus)?;
            if status & 1 == 0 {
                return Err(Fault::Missing.into());
            }
            if status & 0x80 != 0 {
                poll.ready(());
                return self.read_ocv(b, h, range, S7_RESULT).await;
            }
            poll.not_yet(status).await?;
        }
    }
    /// Obtain the S7 measurement after a presence interrupt.
    /// linux: qg_handle_battery_insertion.
    pub async fn wait_ready<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<Sample> {
        self.power_on(b, h, self.active()?, bound).await
    }
    /// Explicitly restart S7 acquisition. Quiesce charging, drain the
    /// FIFO and verify the cell is sufficiently relaxed before this.
    /// A partial reset requires `start` before the next operation.
    /// linux: qg_reset.
    pub async fn reset<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        timing: Restart,
    ) -> Result<Sample> {
        let range = self.active()?;
        self.present(b, h).await?;
        let result = async {
            self.begin(b, h, HOLD).await?;
            delay(h, timing.hold).await;
            self.checked(b, h, HOLD, 1, 0).await?;
            delay(h, timing.settle).await;
            self.update(b, h, STATE_TRIGGER, START_S7, START_S7).await?;
            self.power_on(b, h, range, timing.ready).await
        }
        .await;
        self.finish(b, h, HOLD, result).await
    }
}
