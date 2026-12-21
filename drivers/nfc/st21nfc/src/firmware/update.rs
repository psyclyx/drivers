//! Authorized firmware maintenance. AOSP: hal_fd.cc and hal_wrapper.cc.
//! The caller owns continuous power, I²C and a detached parent IRQ.
//! Keep the controller quiescent until the verified return to router mode.
use super::{APDU, Boot, Chip, Customer, PROPERTY, Patch, Records, Router, Transitions, Uwb};
use crate::{
    Controller, Fault, Invalid, Port, Result, State,
    ctrl::{command, wire_error},
    error::gpio,
};
use gpio::{Gpio, Line};
use hw::{Diag, Sleep, error::BusError, lifecycle::enter};
use i2c::I2c;
use nci::{Info, Packet, Tag, init::Init, op};
use nfc::{Endpoint, Package};

/// Current authorized maintenance phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// No maintenance request.
    Idle,
    /// Hardware reset or boot notification.
    Inspect,
    /// Enter normal mode from hibernation.
    Wake,
    /// Request entry into the authenticated loader.
    Request,
    /// Query the existing legacy loader.
    Identify,
    /// Vendor authorization exchange.
    Authorize,
    /// Device-approved area preparation.
    Prepare,
    /// Firmware or customer data.
    Transfer,
    /// Device-specific post-image settings.
    Configure,
    /// Customer field preservation or update.
    Customer,
    /// Return to normal operation.
    Activate,
    /// Reboot and verify metadata.
    Verify,
    /// Verified successful return to normal operation.
    Complete,
}
/// Progress is diagnostic only. It is insufficient to resume or replay a
/// failed loader transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    /// Most recent step, including a possible outstanding command.
    pub stage: Stage,
    /// Complete transfer records acknowledged by the controller.
    pub confirmed: usize,
}
/// One authorized parameter update.
#[derive(Clone, Copy)]
pub enum Parameters<'a> {
    /// Apply the vendor customer records for this chip.
    Customer {
        /// Intended hardware.
        chip: Chip,
        /// Preflighted binary configuration.
        image: Customer<'a>,
        /// Newer firmware shares the customer field with UWB. Select
        /// this for the AOSP HAL variant that preserves the old revision.
        preserve_uwb: bool,
    },
    /// Apply the calibration block and update its revision.
    Uwb {
        /// Intended hardware.
        chip: Chip,
        /// Calibration from the external provider.
        data: Uwb<'a>,
    },
}
impl Parameters<'_> {
    const fn chip(self) -> Chip {
        match self {
            Self::Customer { chip, .. } | Self::Uwb { chip, .. } => chip,
        }
    }
    fn current(self, before: Router, after: Router) -> bool {
        self.chip() == after.chip
            && before.firmware == after.firmware
            && match self {
                Self::Customer {
                    image,
                    preserve_uwb,
                    ..
                } => {
                    image.version() == after.customer && (!preserve_uwb || before.uwb == after.uwb)
                }
                Self::Uwb { data, .. } => {
                    data.version() == after.uwb && before.customer == after.customer
                }
            }
    }
}
impl Controller {
    /// Exit ST hibernate after CORE_INIT. Wait for the mode-change reset
    /// notification, then issue CORE_INIT again and replace the negotiated
    /// values. Use this before opening a managed session. AOSP:
    /// ExitHibernateHandler and HAL_WRAPPER_STATE_NFC_ENABLE_ON.
    pub async fn wake<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Info> {
        self.check()?;
        self.config.timeouts.validate()?;
        let (prior, _) = self.negotiated.ok_or(Invalid::State)?;
        if prior.version >> 4 != 2 {
            return Err(crate::Unsupported::Version(prior.version).into());
        }
        self.transaction = true;
        self.negotiated = None;
        enter(io.h, &mut self.state, State::Starting);
        let result = self.exit_hibernate(io, prior, &mut notify).await;
        self.transaction = result.is_err();
        enter(
            io.h,
            &mut self.state,
            if self.transaction {
                State::Failed
            } else {
                State::Running
            },
        );
        result
    }
    async fn exit_hibernate<
        B: I2c + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: FnMut() -> Result<bool>,
    >(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        prior: Info,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<Info> {
        self.issue(io, PROPERTY, &[2, 1], notify).await?;
        let len = self
            .expect(io, Tag::Notification(op::RESET), notify)
            .await?;
        if io.scratch.get(3..len).and_then(|s| s.first()) != Some(&0xa0) {
            return Err(Fault::Reset.into());
        }
        let end = self.issue(io, op::INIT, &[0, 0], notify).await?;
        let init = Init::parse(prior.version, prior.manufacturer, &io.scratch[3..end])
            .map_err(wire_error)?;
        self.negotiated = Some((init.info, init.hci));
        Ok(init.info)
    }
    async fn issue<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        opcode: u16,
        payload: &[u8],
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<usize> {
        io.write(self, command(opcode, payload)).await?;
        self.expect(io, Tag::Response(opcode), notify).await
    }
    /// Bind maintenance operations to the physical reset line. Keep this
    /// object between inspection and the selected update. On a shared
    /// module add [`Maintenance::shared`] before inspection.
    pub fn maintenance<'a, G: Gpio + ?Sized>(
        &'a mut self,
        pins: &'a mut G,
        reset: Line<G::Pin>,
    ) -> Maintenance<'a, G> {
        Maintenance {
            wire: Wire {
                controller: self,
                pins,
                reset,
                progress: Progress {
                    stage: Stage::Idle,
                    confirmed: 0,
                },
            },
            package: None,
            boot: None,
        }
    }
}
/// One exclusive maintenance binding.
pub struct Maintenance<'a, G: Gpio + ?Sized> {
    wire: Wire<'a, G>,
    package: Option<&'a mut Package>,
    boot: Option<Boot>,
}
struct Wire<'a, G: Gpio + ?Sized> {
    controller: &'a mut Controller,
    pins: &'a mut G,
    reset: Line<G::Pin>,
    progress: Progress,
}

#[derive(Clone, Copy)]
enum Operation<'a> {
    Inspect,
    Patch(Boot, Patch<'a>),
    Parameters(Router, Parameters<'a>),
}

impl<'a, G: Gpio<Error: BusError> + ?Sized> Maintenance<'a, G> {
    /// Use an existing controller power claim. A shared reset remains
    /// reserved through validation of normal boot, including across
    /// cancellation or a loader-mode inspection.
    #[must_use]
    pub fn shared(mut self, package: &'a mut Package) -> Self {
        self.package = Some(package);
        self.boot = None;
        self
    }
    /// Current phase and accepted transfer count.
    pub const fn progress(&self) -> Progress {
        self.wire.progress
    }
    /// Last verified boot response. Invalidated before every operation.
    pub const fn boot(&self) -> Option<Boot> {
        self.boot
    }
    /// Pulse reset and parse the hardware-boot notification. A normal
    /// boot leaves the controller ready for CORE_RESET. A loader boot
    /// requires the approved image or external recovery.
    pub async fn inspect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Boot> {
        self.run(io, Operation::Inspect, &mut notify).await
    }
    /// Install one authorized patch. The host decides when to call
    /// this, including whether the requested revision is permitted.
    /// No automatic retries after negative or ambiguous status.
    pub async fn install<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        patch: Patch<'_>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Router> {
        let boot = self.boot.ok_or(Invalid::State)?;
        if boot.chip() != patch.image.chip() {
            return Err(Invalid::Target.into());
        }
        let Boot::Router(router) = self
            .run(io, Operation::Patch(boot, patch), &mut notify)
            .await?
        else {
            return Err(Fault::Verify.into());
        };
        Ok(router)
    }
    /// Apply one approved customer or UWB file. Reboot and check the
    /// resulting firmware and parameter versions before returning.
    pub async fn configure<
        B: I2c + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: FnMut() -> Result<bool>,
    >(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        settings: Parameters<'_>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Router> {
        let Some(Boot::Router(router)) = self.boot else {
            return Err(Invalid::State.into());
        };
        if settings.chip() != router.chip || router.chip.format().is_none() {
            return Err(Invalid::Target.into());
        }
        let Boot::Router(after) = self
            .run(io, Operation::Parameters(router, settings), &mut notify)
            .await?
        else {
            return Err(Fault::Verify.into());
        };
        Ok(after)
    }
    async fn run<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        operation: Operation<'_>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<Boot> {
        if self.wire.controller.irq_driven() {
            return Err(Invalid::Pins.into());
        }
        self.wire.controller.config.timeouts.validate()?;
        let guard = self
            .package
            .as_deref_mut()
            .map(|p| p.reset(Endpoint::Controller))
            .transpose()
            .map_err(Invalid::Package)?;
        self.boot = None;
        self.wire.progress.confirmed = 0;
        let result = self.wire.execute(io, operation, notify).await;
        let controller = &mut *self.wire.controller;
        let boot = match result {
            Ok(boot) => boot,
            Err(e) => {
                controller.transaction = true;
                enter(io.h, &mut controller.state, State::Failed);
                return Err(e);
            }
        };
        self.boot = Some(boot);
        controller.transaction = false;
        if matches!(boot, Boot::Router(_)) {
            if let Some(guard) = guard {
                guard.complete();
            }
            self.wire.progress.stage = Stage::Complete;
            enter(io.h, &mut controller.state, State::Reset);
        } else {
            enter(io.h, &mut controller.state, State::Loader);
        }
        Ok(boot)
    }
}

impl<G: Gpio<Error: BusError> + ?Sized> Wire<'_, G> {
    async fn reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<Boot> {
        self.controller
            .pulse(self.reset, self.pins, io.h)
            .await
            .map_err(gpio)?;
        self.controller.transaction = true;
        let end = self
            .controller
            .expect(io, Tag::Notification(op::RESET), notify)
            .await?;
        Boot::parse(&io.scratch[3..end]).ok_or_else(|| Fault::Boot.into())
    }
    async fn awake<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()> {
        self.progress.stage = Stage::Wake;
        self.controller.start_on(io, &mut *notify).await?;
        self.controller.wake(io, &mut *notify).await?;
        self.controller.transaction = true;
        enter(io.h, &mut self.controller.state, State::Programming);
        Ok(())
    }
    async fn execute<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        operation: Operation<'_>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<Boot> {
        match operation {
            Operation::Inspect => {
                self.progress.stage = Stage::Inspect;
                return self.reset(io, notify).await;
            }
            Operation::Patch(boot, patch) => {
                let boot = if matches!(boot, Boot::Router(_)) {
                    self.awake(io, notify).await?;
                    self.progress.stage = Stage::Request;
                    self.controller
                        .issue(io, PROPERTY, &[6, 0, 1, 2, 3], notify)
                        .await?;
                    self.reset(io, notify).await?
                } else {
                    boot
                };
                let Boot::Loader(loader) = boot else {
                    return Err(Fault::Boot.into());
                };
                if loader.chip != patch.image.chip() || Some(loader.format) != loader.chip.format()
                {
                    return Err(Fault::Verify.into());
                }
                self.controller.transaction = true;
                enter(io.h, &mut self.controller.state, State::Programming);
                self.flash(io, patch, notify).await?;
            }
            Operation::Parameters(router, settings) => {
                self.awake(io, notify).await?;
                self.settings(io, router, settings, notify).await?;
            }
        }
        self.progress.stage = Stage::Verify;
        let Boot::Router(after) = self.reset(io, notify).await? else {
            return Err(Fault::Verify.into());
        };
        let verified = match operation {
            Operation::Patch(_, p) => p.image.current(after),
            Operation::Parameters(before, p) => p.current(before, after),
            Operation::Inspect => false,
        };
        if !verified {
            return Err(Fault::Verify.into());
        }
        Ok(Boot::Router(after))
    }
    async fn records<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mut records: Records<'_>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()> {
        self.progress.stage = Stage::Transfer;
        while records.len() != 0 {
            self.controller
                .issue(io, records.opcode, records.consume()?, notify)
                .await?;
            self.progress.confirmed += 1;
        }
        Ok(())
    }
    async fn flash<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        patch: Patch<'_>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()> {
        let activate = match patch.steps {
            Transitions::Legacy { prepare, activate } => {
                let auth = patch.image.auth.ok_or(Invalid::Image)?;
                self.progress.stage = Stage::Identify;
                self.controller
                    .issue(io, APDU, &[0x80, 0x8a, 0, 0, 4], notify)
                    .await?;
                self.progress.stage = Stage::Authorize;
                self.controller.issue(io, APDU, auth, notify).await?;
                self.progress.stage = Stage::Prepare;
                self.controller.issue(io, APDU, prepare, notify).await?;
                self.records(io, patch.image.records, notify).await?;
                activate
            }
            Transitions::V3 {
                authorize,
                prepare,
                configure,
                activate,
            } => {
                self.progress.stage = Stage::Authorize;
                self.controller.issue(io, APDU, authorize, notify).await?;
                self.progress.stage = Stage::Prepare;
                for step in prepare {
                    self.controller.issue(io, APDU, step, notify).await?;
                }
                self.records(io, patch.image.records, notify).await?;
                self.progress.stage = Stage::Configure;
                self.controller.issue(io, APDU, configure, notify).await?;
                activate
            }
        };
        self.progress.stage = Stage::Activate;
        self.controller.issue(io, APDU, activate, notify).await?;
        Ok(())
    }
    async fn settings<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        before: Router,
        settings: Parameters<'_>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()> {
        let version = match settings {
            Parameters::Customer {
                image,
                preserve_uwb,
                ..
            } => {
                self.records(io, image.records, notify).await?;
                if !preserve_uwb {
                    return Ok(());
                }
                before.uwb
            }
            Parameters::Uwb { data, .. } => {
                self.progress.stage = Stage::Transfer;
                let mut payload = [0; 106];
                let end = 6 + data.0.len();
                payload[..6].copy_from_slice(&[4, 0, 0x16, 1, 0, data.0.len() as u8]);
                payload[6..end].copy_from_slice(data.0);
                self.controller
                    .issue(io, PROPERTY, &payload[..end], notify)
                    .await?;
                self.progress.confirmed += 1;
                data.version()
            }
        };
        self.progress.stage = Stage::Customer;
        let end = self
            .controller
            .issue(io, PROPERTY, &[3, 0, 6, 1, 0], notify)
            .await?;
        let mut payload = [0; 61];
        let len = customer_field(&io.scratch[3..end], version, &mut payload)?;
        self.controller
            .issue(io, PROPERTY, &payload[..len], notify)
            .await?;
        Ok(())
    }
}

// AOSP: ApplyCustomParamHandler, ApplyUwbParamHandler. The HAL
// allocates 64 bytes for the command including NCI framing.
fn customer_field(reply: &[u8], version: u16, dst: &mut [u8; 61]) -> Result<usize> {
    let [0, _, _, n, field @ ..] = reply else {
        return Err(Fault::Response.into());
    };
    if !(6..=55).contains(n) || usize::from(*n) != field.len() {
        return Err(Fault::Response.into());
    }
    let len = 6 + field.len();
    dst[..6].copy_from_slice(&[4, 0, 6, 1, 0, *n]);
    dst[6..len].copy_from_slice(field);
    dst[10..12].copy_from_slice(&version.to_be_bytes());
    Ok(len)
}

#[cfg(kani)]
#[kani::proof]
fn calibration_isolation() {
    let input: [u8; 60] = kani::any();
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= input.len());
    let version = kani::any();
    let mut output = [0; 61];
    let result = customer_field(&input[..n], version, &mut output);
    let valid = (10..=59).contains(&n) && input[0] == 0 && usize::from(input[3]) + 4 == n;
    assert_eq!(valid, result.is_ok());
    if let Ok(len) = result {
        assert_eq!(len, n + 2);
        assert_eq!(output[5], input[3]);
        assert_eq!(u16::from_be_bytes([output[10], output[11]]), version);
        let i = usize::from(kani::any::<u8>());
        kani::assume((6..len).contains(&i) && !(10..=11).contains(&i));
        assert_eq!(output[i], input[i - 2]);
    }
}
