//! Host transport activation, power management and recovery.
//!
//! linux: icnss_send_wlan_enable_to_fw, icnss_event_soc_wake_request,
//! icnss_event_soc_wake_release, icnss_vph_notify and ath10k_snoc_hif_power_down.
use crate::{
    Address, Battery, Controller, Error, Invalid, Resource, Result, State, Wait,
    error::{RESPONSE, STATE},
    policy::psf_voltage,
    protocol::Command,
};
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::Datagram;
use qmi::wlfw::{Configuration, Features, Mode, Reply, Request};

impl<const N: usize> Controller<'_, N> {
    /// Acquire hardware, configure target copy engines and select a
    /// WLAN mode. Prepare host DMA only after this call has succeeded.
    pub async fn enable(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        configuration: &Configuration<'_>,
        mode: Mode,
    ) -> Result<()> {
        self.require_on(port, h, &[State::Ready])?;
        if mode == Mode::Off {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Enabling);
        let result = self.activate(port, h, action, configuration, mode).await;
        if result.is_err() {
            // A submitted mode change may have taken effect. Keep power
            // and force an explicit stop if its result is ambiguous.
            if self.state == State::Enabling && self.mode.is_none() && self.pending().is_none() {
                // linux: ath10k_snoc_hif_power_up err_hw_power_off.
                let cleanup = self.managed.power_off(action, &self.cfg.power, false).await;
                if cleanup.is_ok() {
                    enter(h, &mut self.state, State::Ready);
                }
                hw::ignore(h, Wait::Unwind, cleanup);
            }
            return result;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn activate(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        configuration: &Configuration<'_>,
        mode: Mode,
    ) -> Result<()> {
        self.managed.power_on(h, action, &self.cfg.power).await?;
        if !matches!(mode, Mode::Waltest | Mode::Ccpm) {
            self.call(port, h, Command::Configure(configuration))
                .await?;
        }
        self.mode = Some(mode);
        let request = Request::Mode {
            mode,
            debug: Some(false),
        };
        if let Err(e) = self.request(port, h, &request).await {
            if self.pending().is_none() {
                self.mode = None;
            }
            return Err(e);
        }
        self.managed.unvote(action, &self.cfg.power).await
    }
    /// Select copy engine logging when true and firmware diagnostic
    /// logging when false. linux: ath10k_snoc_hif_set_target_log_mode.
    pub async fn logging(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        enabled: bool,
    ) -> Result<()> {
        self.require_on(port, h, &[State::Ready, State::Running])?;
        self.request(port, h, &Request::Logging(enabled)).await?;
        Ok(())
    }
    /// Query the dynamic mask with None or request a new mask.
    pub async fn update_features(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        mask: Option<u64>,
    ) -> Result<Features> {
        self.require_on(port, h, &[State::Booting, State::Ready, State::Running])?;
        let Reply::Features(features) = self.request(port, h, &Request::Features(mask)).await?
        else {
            return Err(RESPONSE);
        };
        self.features = features;
        Ok(features)
    }
    /// Send an ADC measurement on the first sample and each threshold
    /// crossing. Reprogram the host ADC using the returned trip points.
    pub async fn battery(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        microvolts: u32,
    ) -> Result<Battery> {
        self.require_on(port, h, &[State::Booting, State::Ready, State::Running])?;
        let sample = self
            .cfg
            .thresholds
            .sample(microvolts)
            .ok_or(Invalid::Voltage)?;
        if self.battery != Some(sample.band) {
            self.request(port, h, &Request::Battery(u64::from(microvolts)))
                .await?;
            self.battery = Some(sample.band);
            self.psf = None;
        }
        Ok(sample)
    }
    /// Report battery level to firmware using the ICNSS PSF calibration
    /// curve. Returns the selected voltage in microvolts.
    pub async fn charge_level(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        percent: u8,
    ) -> Result<u32> {
        self.require_on(port, h, &[State::Booting, State::Ready, State::Running])?;
        let voltage = psf_voltage(percent).ok_or(Invalid::Voltage)?;
        if self.psf != Some(voltage) {
            self.request(port, h, &Request::Battery(u64::from(voltage)))
                .await?;
            self.psf = Some(voltage);
            self.battery = None;
        }
        Ok(voltage)
    }
    /// Request or release a wake reference on firmware supporting
    /// SOC_WAKE. Only the first request and last release send messages.
    pub async fn wake(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        on: bool,
    ) -> Result<()> {
        self.require_on(port, h, &[State::Running])?;
        if on {
            let next = self.wake.checked_add(1).ok_or(Invalid::Wake)?;
            if self.wake == 0 {
                self.request(port, h, &Request::Wake(true)).await?;
            }
            self.wake = next;
        } else {
            if self.wake == 0 {
                return Err(Invalid::Wake.into());
            }
            if self.wake == 1 {
                self.request(port, h, &Request::Wake(false)).await?;
            }
            self.wake -= 1;
        }
        Ok(())
    }
    /// Quiesce the host data plane first. Use only for firmware with
    /// the WLFW_POWER_SAVE extension. WAKE and transport state stay separate.
    pub async fn suspend(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.require_on(port, h, &[State::Running])?;
        if self.wake != 0 {
            return Err(Invalid::Wake.into());
        }
        self.request(port, h, &Request::PowerSave(true)).await?;
        self.sleep = true;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Release firmware power save before resuming host DMA.
    pub async fn resume(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.require_on(port, h, &[State::Suspended])?;
        self.request(port, h, &Request::PowerSave(false)).await?;
        self.sleep = false;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Report impending modem shutdown to WLFW.
    pub async fn modem_shutdown(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.require_on(port, h, &[State::Running, State::Ready])?;
        self.request(port, h, &Request::Shutdown(true)).await?;
        Ok(())
    }

    /// Disable WLAN and return host power. The caller must stop all host
    /// submissions first. A failed stop leaves the remaining resources
    /// owned and can be retried. MSA grants stay in place.
    pub async fn stop(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if !matches!(
            self.state,
            State::Enabling | State::Running | State::Suspended | State::Stopping | State::Ready
        ) {
            return Err(STATE);
        }
        self.check_transport(port, h)?;
        enter(h, &mut self.state, State::Stopping);
        // Any unconfirmed command is ordered before these requests on
        // this endpoint. Replies to superseded transactions are stale.
        if let Some((_, header)) = self.link.pending.take() {
            if header.id == qmi::wlfw::id::POWER_SAVE {
                self.sleep = true;
            }
            if header.id == qmi::wlfw::id::SOC_WAKE {
                self.wake = self.wake.max(1);
            }
        }
        if self.sleep {
            self.request(port, h, &Request::PowerSave(false)).await?;
            self.sleep = false;
        }
        if self.wake != 0 {
            self.request(port, h, &Request::Wake(false)).await?;
            self.wake = 0;
        }
        if self.mode.is_some() {
            self.request(
                port,
                h,
                &Request::Mode {
                    mode: Mode::Off,
                    debug: Some(false),
                },
            )
            .await?;
            self.mode = None;
        }
        self.managed
            .power_off(action, &self.cfg.power, false)
            .await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    /// Acknowledge a firmware-requested restart after the host client
    /// has quiesced. Retain all resources until remote reset completes.
    pub async fn restart_ack(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Restart {
            return Err(STATE);
        }
        self.check_transport(port, h)?;
        self.link.pending = None;
        self.request(port, h, &Request::RestartAck).await?;
        enter(h, &mut self.state, State::Failed);
        Ok(())
    }
    /// Record fatal IRQ, early crash, QRTR departure or process-domain
    /// removal. Do not touch the remote or release shared mappings.
    pub fn removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.link.peer = None;
        self.link.events.latest.ready = false;
        self.link.pending = None;
        enter(h, &mut self.state, State::Removed);
    }
    /// After remote isolation or reset, release any surviving power votes
    /// and restore host MSA ownership. Retry if a platform action fails.
    /// Use a fresh or externally drained socket on the next start.
    pub async fn after_reset(
        &mut self,
        h: &(impl Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.removed(h);
        self.managed
            .power_off(action, &self.cfg.power, true)
            .await?;
        self.managed.release(action).await?;
        self.reset_epoch();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
