//! Shared AF and OIS service port for the SEM1215 protocol.
//!
//! Xiaomi `Sem1215.h` and `cam_sem1215_ois_fw_download` describe
//! controller shutdown, the application header, data port and checks.
//! A separate idle service call is the only path to programming.
//! The caller supplies a verified image for the exact hardware.

use super::{Actuator, Drive};
pub use crate::sem::{Image, Outcome, Payload, Status, Timeouts};
use crate::{
    Bus, Controller, Error, Invalid, Result, State, Unsupported,
    sem::{AF_STATUS, Dialect, Loader, OIS_STATUS, VERSION},
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::Addr;

/// Complete SEM1215 application size in bytes.
pub const APP_BYTES: usize = 32 * 1024;

/// A complete SEM1215 application.
pub type Application<'a> = Image<'a, APP_BYTES>;

/// Exclusive loan of the combined target. The actuator cannot accept
/// focus commands while an operation on this loan is in progress.
pub struct Service<'a> {
    ctrl: &'a mut Controller<Addr>,
    loading: &'a mut bool,
    loader: Loader,
}

impl Actuator<Addr> {
    /// Borrow the service port of a split-register SEM1215S actuator.
    pub fn sem1215_service(&mut self) -> Result<Service<'_>> {
        self.sem1215_with_timeouts(Timeouts::LINUX)
    }

    /// Borrow the same service with explicit firmware programming delays.
    /// Servo readiness still uses the actuator's own polling bound.
    pub fn sem1215_with_timeouts(&mut self, timeouts: Timeouts) -> Result<Service<'_>> {
        let Drive::Sem1215s(bound) = self.drive else {
            return Err(Unsupported::Control.into());
        };
        Ok(Service {
            ctrl: &mut self.controller,
            loading: &mut self.loading,
            loader: Loader {
                dialect: Dialect::Sem1215,
                bound,
                timeouts,
            },
        })
    }
}

impl Service<'_> {
    /// Immutable application-loader timing.
    #[must_use]
    pub const fn timeouts(&self) -> Timeouts {
        self.loader.timeouts
    }
    /// Number of complete payload bytes sent in the latest update.
    /// A failed transfer may also have reached the peripheral.
    #[must_use]
    pub const fn transferred(&self) -> usize {
        self.ctrl.progress().batch
    }

    async fn acquire<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        idle: bool,
    ) -> Result<()> {
        if self.ctrl.state() == State::Gone {
            return Err(Error::Gone);
        }
        if *self.loading {
            return Err(Invalid::State.into());
        }
        self.ctrl.config().readable(VERSION)?;
        match self.ctrl.state() {
            State::Stopped | State::Attached => self.ctrl.start(b, h).await,
            State::Streaming if !idle => Ok(()),
            State::Ready => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    /// Read the version and both servo states without shutting down AF.
    pub async fn status<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.acquire(b, h, false).await?;
        Ok(Status {
            version: self.ctrl.read(b, h, VERSION).await?.swap_bytes(),
            focus: self.ctrl.read(b, h, AF_STATUS).await? as u8,
            stabilizer: self.ctrl.read(b, h, OIS_STATUS).await? as u8,
        })
    }

    /// Shut down both servos after parking. An active lens must first
    /// be parked with [`Actuator::stop`].
    pub async fn quiesce<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.acquire(b, h, true).await?;
        self.ctrl.applying(h);
        self.loader
            .quiet(self.ctrl, b, h)
            .await
            .map_err(|e| self.ctrl.fail(h, e))?;
        enter(h, &mut self.ctrl.state, State::Ready);
        Ok(())
    }

    /// Explicitly install an application if its version differs.
    ///
    /// The caller is responsible for update authorization, authenticity,
    /// compatibility, rollback policy and continuous power. Park the
    /// lens first. Do not cancel an update. After interruption or a
    /// failed programming operation apply the vendor recovery procedure
    /// before reattaching. Never resume a partial message sequence.
    pub async fn install<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        app: Application<'_>,
        payload: Payload,
        scratch: &mut [u8],
    ) -> Result<Outcome> {
        Loader::check(self.ctrl, payload, scratch)?;
        self.acquire(b, h, true).await?;
        self.ctrl.applying(h);
        let result = self
            .loader
            .update(self.ctrl, self.loading, (b, h), app, (payload, scratch))
            .await
            .map_err(|e| self.ctrl.fail(h, e))?;
        *self.loading = false;
        enter(h, &mut self.ctrl.state, State::Stopped);
        Ok(result)
    }
}
