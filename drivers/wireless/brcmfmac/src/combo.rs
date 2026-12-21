//! WLAN and Bluetooth enable interlock on shared Broadcom modules.
//!
//! linux: `wb_regon_coordinator.c`, `wb_regon_coordinator.h` and
//! `dhd_linux_platdev.c`, WBRC_WLAN_ON_FIRST_ALWAYS and WBRC_HW_QUIRKS.
//! The caller serializes startup, shutdown and fatal reset through one
//! owner. Keep the same owner across failures. The two callbacks can
//! use different transports, including PCIe for WLAN and H:4 for Bluetooth.
//! Each must have its own bounded waits and return only after its hardware
//! operation has settled. Cancellation leaves an explicit recovery path.
use crate::{Error, Fault, Invalid, Result};
use core::time::Duration;
use hw::{Kind, Sleep, error::BusError, time::ms, wait::delay};

/// Module function being changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Radio {
    /// WLAN PCIe function.
    Wlan,
    /// Bluetooth controller.
    Bluetooth,
}

/// Confirmed state of one radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Rail disabled and discharge interval complete.
    Off,
    /// Firmware running, power transition complete.
    On,
    /// A transition may have changed hardware or the radio faulted.
    /// Stop the radio before any further startup.
    Recover,
}

/// Interlock across the full startup and download, including any latch
/// pulses. It does not own the supplies or the caller's firmware buffers.
#[derive(Debug)]
pub struct Coordinator {
    gap: Duration,
    wlan: Status,
    bluetooth: Status,
}
impl Coordinator {
    /// linux: `wb_regon_coordinator.h` MIN_REGOFF_TO_REGON_DELAY
    /// applies before both rising edges on BCM4390.
    pub const BCM4390_GAP: Duration = ms(20);

    /// Both radios must initially be off. Use the hardware's minimum
    /// guard time from the most recent disable of *either* function
    /// to enabling either one. For modules with only the WLAN-first
    /// requirement, use `Duration::ZERO`.
    #[must_use]
    pub const fn new(gap: Duration) -> Self {
        Self {
            gap,
            wlan: Status::Off,
            bluetooth: Status::Off,
        }
    }

    /// Last result, including incomplete operations.
    #[must_use]
    pub const fn status(&self, radio: Radio) -> Status {
        match radio {
            Radio::Wlan => self.wlan,
            Radio::Bluetooth => self.bluetooth,
        }
    }

    fn state(&mut self, radio: Radio) -> &mut Status {
        match radio {
            Radio::Wlan => &mut self.wlan,
            Radio::Bluetooth => &mut self.bluetooth,
        }
    }

    /// Whether a startup can begin. WLAN can be turned off after the
    /// Bluetooth download. To start Bluetooth again, first restart WLAN.
    #[must_use]
    pub fn can_start(&self, radio: Radio) -> bool {
        match radio {
            Radio::Wlan => self.wlan == Status::Off && self.bluetooth != Status::Recover,
            Radio::Bluetooth => self.wlan == Status::On && self.bluetooth == Status::Off,
        }
    }

    /// Request Bluetooth reset after a fatal WLAN fault.
    /// Returns true when the caller must quiesce and stop Bluetooth
    /// before stopping WLAN. A successful Bluetooth stop acknowledges
    /// reset. Repeated requests cannot clear an outstanding reset.
    /// linux: `wb_regon_coordinator.c` wl2wbrc_req_bt_reset.
    pub fn fatal(&mut self) -> bool {
        self.wlan = Status::Recover;
        if self.bluetooth == Status::Off {
            return false;
        }
        self.bluetooth = Status::Recover;
        true
    }

    /// Run one complete power-up to firmware-ready. For WLAN the
    /// callback includes [`crate::Signals::power_on`], enumeration,
    /// download and host setup. For Bluetooth include controller power,
    /// UART startup and the vendor patch sequence. On cancellation or
    /// error inspect [`Self::status`] and call [`Self::stop`] if needed.
    pub async fn start<T, E: BusError>(
        &mut self,
        h: &(impl Sleep + ?Sized),
        radio: Radio,
        enable: impl AsyncFnOnce() -> core::result::Result<T, E>,
    ) -> Result<T> {
        if !self.can_start(radio) {
            return Err(Invalid::State.into());
        }
        delay(h, self.gap).await;
        *self.state(radio) = Status::Recover;
        let result = enable().await.map_err(|e| failure(radio, e))?;
        *self.state(radio) = Status::On;
        Ok(result)
    }

    /// Run an idempotent shutdown including interrupts, transports
    /// and enable lines. Accepts retry after a partial stop or start.
    /// A confirmed stop is a no-op. Keep all mappings and clock votes
    /// live until the particular transport has quiesced.
    pub async fn stop<E: BusError>(
        &mut self,
        radio: Radio,
        disable: impl AsyncFnOnce() -> core::result::Result<(), E>,
    ) -> Result<()> {
        if self.status(radio) == Status::Off {
            return Ok(());
        }
        if radio == Radio::Wlan && self.bluetooth == Status::Recover {
            return Err(Invalid::Busy.into());
        }
        *self.state(radio) = Status::Recover;
        disable().await.map_err(|e| failure(radio, e))?;
        *self.state(radio) = Status::Off;
        Ok(())
    }
}

fn failure(radio: Radio, error: impl BusError) -> Error {
    match error.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Radio { radio, kind }.into(),
    }
}

#[cfg(kani)]
#[kani::proof]
fn only_ready_wlan_allows_bluetooth_start() {
    fn status() -> Status {
        match kani::any::<u8>() {
            0 => Status::Off,
            1 => Status::On,
            _ => Status::Recover,
        }
    }
    let mut c = Coordinator {
        gap: Duration::ZERO,
        wlan: status(),
        bluetooth: status(),
    };
    assert_eq!(
        c.can_start(Radio::Bluetooth),
        c.wlan == Status::On && c.bluetooth == Status::Off
    );
    assert_eq!(
        c.can_start(Radio::Wlan),
        c.wlan == Status::Off && c.bluetooth != Status::Recover
    );
    let active = c.bluetooth != Status::Off;
    assert_eq!(c.fatal(), active);
    assert!(!c.can_start(Radio::Bluetooth));
    assert!(!c.can_start(Radio::Wlan));
    assert_eq!(c.fatal(), active);
}
