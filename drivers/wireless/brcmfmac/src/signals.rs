//! Optional module power and out-of-band wake lines.
//! linux: `dhd_custom_google.c` dhd_wlan_power and
//! `dhd_pcie.c` dhd_bus_set_device_wake.
//! Platform code owns pinmux, regulators and PCIe link sequencing.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use core::time::Duration;
use gpio::{Direction, Gpio, Interrupt, Line, Trigger};
use hw::{Kind, Sleep, error::BusError, time::ms, wait::delay};

fn gpio(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        _ => Fault::Gpio.into(),
    }
}

/// Electrical interrupt mode for WL_HOST_WAKE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HostMode {
    /// Interrupt on assertion. linux: dhd_custom_google.c
    /// dhd_wlan_resources uses a positive edge.
    Edge,
    /// Interrupt for the duration of assertion. linux:
    /// dhd_linux_platdev.c wifi_plat_dev_drv_probe.
    Level,
}
impl HostMode {
    /// Physical assertion trigger on this line.
    #[must_use]
    pub const fn trigger<P: Copy>(self, line: Line<P>) -> Trigger {
        line.trigger(match self {
            Self::Edge => Trigger::Rising,
            Self::Level => Trigger::High,
        })
    }
}

/// Minimum dwell times after module power changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// Wait before enumerating the PCI device.
    pub start: Duration,
    /// Wait after power down before another start.
    pub stop: Duration,
}
impl Timing {
    /// linux: `dhd.h` DEFAULT_WIFI_TURNON_DELAY and
    /// `Kbuild` WIFI_TURNOFF_DELAY.
    pub const LINUX: Self = Self {
        start: ms(200),
        stop: ms(10),
    };
}

/// Logical signals. Caller supplies the line numbers, polarity and
/// timing. Pins may be routed through an aggregate GPIO provider.
/// Use push-pull output pins with immediate level readback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signals<P> {
    /// WL_REG_ON.
    pub enable: Line<P>,
    /// WL_DEV_WAKE, required in external wake mode.
    pub device: Option<Line<P>>,
    /// WL_HOST_WAKE, when routed separately.
    pub host: Option<Line<P>>,
    /// Module dwell times.
    pub timing: Timing,
}
impl<P: Copy> Signals<P> {
    /// Take over GPIOs before first module power-up. Set both
    /// outputs inactive and mask a wired host wake source. Configure
    /// the pads for GPIO mode, input bias and drive strength beforehand.
    /// For pins in different groups use [`gpio::output::Pair`].
    /// Retry after a partial failure before applying power.
    pub fn claim(
        &self,
        g: &mut (impl Direction<Pin = P, Error: BusError> + Interrupt + ?Sized),
    ) -> Result<()>
    where
        P: Eq,
    {
        if self.device.is_some_and(|line| line.pin == self.enable.pin)
            || self.host.is_some_and(|line| {
                line.pin == self.enable.pin || self.device.is_some_and(|d| line.pin == d.pin)
            })
        {
            return Err(Invalid::Config.into());
        }
        if let Some(host) = self.host {
            g.mask(host.pin).map_err(gpio)?;
            host.set_direction(g, None).map_err(gpio)?;
        }
        if let Some(device) = self.device {
            device.output_checked(g, false).map_err(gpio)?;
        }
        self.enable.output_checked(g, false).map_err(gpio)
    }

    /// Enable the module, retry a low readback once and wait for
    /// settling. On failure or cancellation drive it down again with
    /// [`Self::power_off`] before removing supplies.
    pub async fn power_on(
        &self,
        h: &(impl Sleep + ?Sized),
        g: &mut (impl Gpio<Pin = P, Error: BusError> + ?Sized),
    ) -> Result<()> {
        self.enable.write(g, true).map_err(gpio)?;
        if !self.enable.read(g).map_err(gpio)? {
            self.enable.write(g, true).map_err(gpio)?;
            if !self.enable.read(g).map_err(gpio)? {
                return Err(Fault::Gpio.into());
            }
        }
        delay(h, self.timing.start).await;
        Ok(())
    }
    /// Power down after quiescing PCI DMA and removing the link.
    /// Deassert the optional device wake signal first.
    pub async fn power_off(
        &self,
        h: &(impl Sleep + ?Sized),
        g: &mut (impl Gpio<Pin = P, Error: BusError> + ?Sized),
    ) -> Result<()> {
        if let Some(device) = self.device {
            device.write_checked(g, false).map_err(gpio)?;
        }
        self.enable.write_checked(g, false).map_err(gpio)?;
        delay(h, self.timing.stop).await;
        Ok(())
    }
    /// Assert before starting external-wake IPC or before resuming from
    /// PCI D3. Deassert after a successful suspend.
    pub fn device_wake(
        &self,
        g: &mut (impl Gpio<Pin = P, Error: BusError> + ?Sized),
        on: bool,
    ) -> Result<()> {
        self.device
            .ok_or(Unsupported::Wake)?
            .write_checked(g, on)
            .map_err(gpio)
    }
    /// Sample the external host wake indication, for example after
    /// receiving a wake interrupt.
    pub fn host_wake(&self, g: &(impl Gpio<Pin = P, Error: BusError> + ?Sized)) -> Result<bool> {
        self.host.ok_or(Unsupported::Wake)?.read(g).map_err(gpio)
    }
    /// Arm the out-of-band host IRQ, including for modules that use
    /// in-band device wake. Call after firmware D3 acknowledgment,
    /// before gating the PCIe link. An already asserted line or a new
    /// pending edge returns true. Resume immediately in that case.
    /// Serialize with the top half until this returns. Mask and
    /// synchronize the parent before recovery if this fails.
    pub fn arm_host(
        &self,
        g: &mut (impl Interrupt<Pin = P, Error: BusError> + ?Sized),
        mode: HostMode,
    ) -> Result<bool> {
        let host = self.host.ok_or(Unsupported::Wake)?;
        g.interrupt(host.pin, mode.trigger(host)).map_err(gpio)?;
        self.take_host(g)
    }

    /// Check the latched assertion and live signal while the PCIe
    /// windows may be inaccessible. An assertion followed by a release
    /// still counts. The GPIO owner's detached IRQ handle can perform
    /// this acknowledgment instead. Do not acknowledge from both.
    pub fn take_host(
        &self,
        g: &mut (impl Interrupt<Pin = P, Error: BusError> + ?Sized),
    ) -> Result<bool> {
        let host = self.host.ok_or(Unsupported::Wake)?;
        let pending = g.take_irq(host.pin).map_err(gpio)?;
        Ok(self.host_wake(g)? || pending)
    }

    /// Mask a serviced source before returning to active operation.
    /// For a level interrupt also mask the parent in the top half
    /// before completing the interrupt. Synchronize in-flight delivery
    /// before dropping GPIO ownership or rearming on the next suspend.
    pub fn mask_host(
        &self,
        g: &mut (impl Interrupt<Pin = P, Error: BusError> + ?Sized),
    ) -> Result<()> {
        g.mask(self.host.ok_or(Unsupported::Wake)?.pin)
            .map_err(gpio)
    }
}
