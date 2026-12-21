//! Budgeted operation of a parallel charger or switched-capacitor path.
//!
//! The primary supplies an actual programmed load and the independently
//! authorized aggregate ceiling. Only the remainder may be lent to the
//! secondary. Isolate the secondary before increasing the primary share
//! or changing the source. In a system-rail topology the primary charger
//! still regulates all battery current.
//!
//! linux: `smb5-lib.c`, smblib_select_sec_charger, `battery.c`,
//! `smb1398-charger.c` and `oplus_bq25600_slave.c`.
use crate::{Load, Point};
use core::future::Future;
use hw::{Diag, Kind, Sleep, error::BusError};

/// Electrical connection of a secondary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// An independently regulated charger in parallel with the primary.
    Parallel,
    /// A current-limited converter feeding the battery.
    Battery,
    /// A converter feeding the system rail before the main charger.
    System,
}
/// Source of the power authorization. Adapter settings are verified
/// by the port owner and remain constant throughout this grant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Supply {
    /// Fixed USB supply after BC1.2 or Type-C detection.
    Usb,
    /// Explicit fixed USB PD agreement.
    Pd,
    /// Programmable supply under USB PD.
    Pps,
    /// Negotiated high voltage at a fixed setting.
    QuickCharge2,
    /// Pulse-controlled supply with settled input current.
    QuickCharge3,
    /// Inductive receiver.
    Wireless,
}
/// Attachment and last confirmed supply point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Feed {
    /// Protocol authorizing the draw.
    pub supply: Supply,
    /// Confirmed voltage and negotiated current ceiling.
    pub point: Point,
}
/// A verified division of input and pack current budgets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grant {
    role: Role,
    feed: Feed,
    primary: Load,
    remaining: Load,
}
impl Grant {
    /// Subtract the primary's reserved share, preserving an independently
    /// limited float voltage. Both currents use microamps. System-rail
    /// converters receive zero additional battery current.
    pub const fn split(role: Role, feed: Feed, total: Load, primary: Load) -> Option<Self> {
        if feed.point.uv == 0
            || total.input_ua > feed.point.ua
            || total.input_ua <= primary.input_ua
            || total.charge_ua == 0
            || total.charge_ua < primary.charge_ua
            || primary.float_uv == 0
            || primary.float_uv > total.float_uv
        {
            return None;
        }
        let charge_ua = if matches!(role, Role::System) {
            0
        } else {
            let ua = total.charge_ua - primary.charge_ua;
            if ua == 0 {
                return None;
            }
            ua
        };
        Some(Self {
            role,
            feed,
            primary,
            remaining: Load {
                float_uv: total.float_uv,
                input_ua: total.input_ua - primary.input_ua,
                charge_ua,
            },
        })
    }
    /// Bound topology.
    pub const fn role(self) -> Role {
        self.role
    }
    /// Supply authorization.
    pub const fn feed(self) -> Feed {
        self.feed
    }
    /// Reserved primary load.
    pub const fn primary(self) -> Load {
        self.primary
    }
    /// Remaining current and voltage ceilings.
    pub const fn remaining(self) -> Load {
        self.remaining
    }
    /// Confirm the quantized secondary limits before connecting power.
    pub const fn allows(self, actual: Load) -> bool {
        actual.input_ua > 0
            && actual.input_ua <= self.remaining.input_ua
            && actual.float_uv > 0
            && actual.float_uv <= self.remaining.float_uv
            && actual.charge_ua <= self.remaining.charge_ua
            && (actual.charge_ua == 0) == matches!(self.role, Role::System)
    }
}
/// One transaction context for hardware on separate transports.
/// A control pin on the primary PMIC can share the same bus as the
/// primary and gauge. The secondary uses its own command transport.
pub struct Bus<'a, P: ?Sized, D: ?Sized> {
    /// Primary controller, shared pins and fuel gauge.
    pub control: &'a mut P,
    /// Secondary device or bus bridge.
    pub device: &'a mut D,
}
/// One externally permitted branch. A hardware failure may leave
/// either of the requested states in force. Inhibit the external
/// permission first and retry [`Self::stop`] after recovering the bus.
pub trait Device<P: ?Sized, D: ?Sized> {
    /// Device-specific failure.
    type Error: BusError;
    /// Physical connection of the device.
    fn role(&self) -> Role;
    /// Validate and quantize the grant without modifying hardware.
    fn plan(&self, grant: Grant) -> Result<Load, Self::Error>;
    /// Verify identity and protection with all loads disconnected.
    fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Connect only after receiving external permission. Verify the
    /// programmed grant and actual operating status.
    fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Revalidate settings, check faults and service any watchdog.
    fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Revoke every local enable, including after interrupted startup.
    fn stop<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
/// Gauge shunt selection on the primary transport. Change it while
/// the secondary is off. Account for any old FIFO samples exactly once.
pub trait Sense<P: ?Sized> {
    /// Provider-specific failure.
    type Error: BusError;
    /// Set the intended topology, or restore primary-only measurement.
    fn select<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut P,
        h: &H,
        active: Option<Role>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
/// Synchronous external shunt or accounting callback.
impl<P: ?Sized, F: FnMut(Option<Role>) -> Result<(), Kind>> Sense<P> for F {
    type Error = Kind;
    async fn select<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut P,
        _: &H,
        active: Option<Role>,
    ) -> Result<(), Kind> {
        core::future::ready(self(active)).await
    }
}
