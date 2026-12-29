//! Platform services behind the sequence.
use core::{future::Future, time::Duration};
use hw::{Diag, Sleep, error::BusError};
use regulator::demand::Demand;

/// One radio of the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Side {
    /// WLAN over PCIe.
    Wlan,
    /// Bluetooth over UART, with UWB behind the same enable.
    Bluetooth,
}

/// Lines between host and chip. True is a high level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Line {
    /// WLAN_EN output.
    WlanEnable,
    /// BT_EN output.
    BluetoothEnable,
    /// SW_CTRL input, high while the chip wants its supplies up.
    SwControl,
    /// Device sign of life, input, active low.
    DeviceSol,
    /// Host sign of life, output, active high.
    HostSol,
}

/// Requirements of one supply consumer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rail {
    /// Inclusive microvolt window, or none to leave the voltage alone.
    pub voltage: Option<(u32, u32)>,
    /// Requested microamps, or none for no load vote.
    pub load_ua: Option<u32>,
    /// Time between programming the constraints and enabling.
    pub settle: Duration,
    /// Drop floor and load while keeping the supply on: for WLAN once the
    /// firmware controls it, for Bluetooth in retention.
    pub relax: bool,
}
impl Rail {
    /// The complete request, enabled or only prepared.
    #[must_use]
    pub const fn demand(self, enabled: bool) -> Demand {
        Demand {
            enabled,
            voltage: self.voltage,
            load_ua: self.load_ua,
        }
    }
}

/// Everything the sequence asks of the platform.
///
/// A returned success means the change has taken effect. Repeating a
/// request must be harmless. After a dropped future or an error the
/// change may or may not have happened. Line outputs are glitch free.
pub trait Board {
    /// Provider failure.
    type Error: BusError;
    /// Replace the request of consumer `rail` of `side`. Each index is a
    /// separate consumer, also where both radios share a regulator.
    fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        side: Side,
        rail: usize,
        request: Demand,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Drive an output.
    fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
        high: bool,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Sample the pad level, for outputs too.
    fn sample<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> impl Future<Output = Result<bool, Self::Error>>;
    /// Gate the WLAN reference clock. Called only if configured.
    fn clock<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        on: bool,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Send one request to the AOP and wait for its acknowledgement. Pad
    /// it with zeros to [`crate::aop::SIZE`] bytes.
    fn message<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        text: &str,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Vote average and peak kB/s on one interconnect path.
    fn bandwidth<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: usize,
        vote: (u32, u32),
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
