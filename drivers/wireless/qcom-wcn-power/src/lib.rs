//! # halos-qcom-wcn-power
//!
//! Power sequencing of a Qualcomm WCN786x (Peach) WLAN and Bluetooth
//! combo chip: supply votes, the two enable lines and the interlock
//! between them, the always-on processor (AOP) requests, the interconnect
//! vote and the sign-of-life pair used when the PCIe link is gone.
//!
//! ## Layers
//!
//! [`board`] is what the platform provides: supply consumers, lines, the
//! AOP channel and the interconnect. [`aop`] formats AOP requests and
//! turns firmware voltage needs into them. [`ctrl`] owns the order.
//! [`canoe`] holds the published values for one phone, [`wcn7850`] those
//! mainline has for the predecessor.
//!
//! ## Who owns what
//!
//! One [`Controller`] owns both radios, because either enable line
//! constrains the other. Behind BT_EN sit two subsystems, Bluetooth and
//! UWB. Each has its own [`Need`], and the controller joins them. The host owns the regulators, pin mux, wake
//! routing, interrupt delivery, the PCIe link and both firmware loads.
//!
//! ## Concurrency contract
//!
//! Every operation borrows the controller exclusively. Keep it behind an
//! async lock shared by the WLAN and Bluetooth stacks. A dropped or
//! failed operation keeps the record of every vote that may be held.
//! Recover the providers and call the matching `off` before starting
//! again. No I/O on drop.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | cnss_probe, bt_power_probe |
//! | configure | [`Controller::configure`] | cnss_aop_pdc_reconfig, bt_aop_pdc_reconfig |
//! | start | [`Controller::wlan_on`], [`Controller::bluetooth_on`] | cnss_power_on_device, platform_regulators_pwr |
//! | run | [`Controller::wlan_ready`], [`Controller::trim`], [`Controller::bandwidth`] | cnss_vreg_unvote_type, cnss_aop_ol_cpr_cfg_setup, cnss_setup_bus_bandwidth |
//! | idle | [`Controller::bluetooth_retain`] | btpower_retenion |
//! | share | [`Controller::client_on`], [`Controller::request`], [`Controller::crashed`] | power_enable, btpower_access_ctrl, client_state_notified |
//! | stop | [`Controller::wlan_off`], [`Controller::bluetooth_off`] | cnss_power_off_device, platform_regulators_pwr |
//! | recover | [`Controller::retrain`], [`Controller::host_sol`] | cnss_qca6290_powerup, cnss_pci_assert_host_sol |
//!
//! ## Wiring it into a kernel
//!
//! Implement [`Board`]. Call `configure` once, then `wlan_on`, release
//! PERST and train the link. On a training failure call `retrain` and try
//! again. Hand the running link to the WLAN driver and call `wlan_ready`
//! when its firmware reports ready. Route the falling edge of the device
//! sign-of-life line to [`Controller::device_sol`].
//!
//! linux: vendor `cnss2/power.c`, `cnss2/pci.c`, `cnss2/main.c` and
//! `bt-kernel/pwr/btpower.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Diagnostic name.
pub const DEVICE: &str = "qcom-wcn-power";

pub mod aop;
pub mod board;
pub mod canoe;
pub mod ctrl;
#[cfg(kani)]
mod proofs;
mod rails;
pub mod wcn7850;

pub use aop::{Message, PmuPin, Regulators};
pub use board::{Board, Line, Rail, Side};
pub use ctrl::{Client, Config, Controller, Need, Retries, Sol, State, Timeouts};

hw::errors! {
    /// Steps whose failure does not stop the sequence.
    pub enum Wait {
        /// Withdrawing votes after a failed start.
        Unwind => "WCN power unwind",
        /// Regulator modes requested ahead of power-off.
        Mode => "WCN regulator mode request",
    }
    /// Caller errors.
    pub enum Invalid {
        /// The radio is in the wrong stage.
        State => "WCN power state",
        /// Too many supplies, or an impossible voltage window.
        Plan => "WCN supply plan",
        /// An AOP request exceeds the channel's message size.
        Message => "AOP request length",
        /// No such interconnect level.
        Level => "WCN interconnect level",
    }
    /// Absent platform parts.
    pub enum Unsupported {
        /// No sign-of-life lines on this board.
        Sol => "sign-of-life lines",
    }
    /// Provider or chip failures.
    pub enum Fault {
        /// Supply request of one radio, by plan index.
        Rail(Side, u8, hw::Kind) => "{:?} supply {} ({:?})",
        /// Line access.
        Line(Line, hw::Kind) => "{:?} line ({:?})",
        /// Reference clock request.
        Clock(hw::Kind) => "WLAN reference clock ({:?})",
        /// AOP channel.
        Aop(hw::Kind) => "AOP request ({:?})",
        /// Interconnect vote.
        Bandwidth(hw::Kind) => "WLAN interconnect vote ({:?})",
        /// The link never trained within the permitted power cycles.
        Link => "WLAN link after repeated power cycles",
        /// Firmware asked for a voltage outside the arithmetic range.
        Voltage => "firmware voltage request",
    }
}
