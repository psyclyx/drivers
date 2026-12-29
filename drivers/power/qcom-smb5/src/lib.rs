//! # halos-qcom-smb5
//!
//! Qualcomm PM7250B and PM8150B SMB5 charger, input paths and
//! Type-C peripheral over SPMI.
//!
//! ## Layers
//!
//! [`wire`] encodes register values and charger status. [`ctrl`] owns
//! the converter and pack settings. [`input`] selects the input path,
//! BC1.2, AICL and PD adapter allowance. [`policy::Port`] coordinates
//! negotiated supplies with an independent packet controller. [`typec`]
//! drives CC and VCONN. [`qc`] controls dedicated high-voltage adapters.
//! [`sdam`] reads and clears the optional retained charger result.
//! [`secondary`] arbitrates SMB_EN, [`connector`] handles external
//! temperature and moisture, [`regulation`] programs JEITA and cooling,
//! and [`feedback`] exposes gauge controls. [`sweep`] qualifies a dedicated
//! source and [`oplus`] applies an optional battery profile to the
//! primary path under the existing input budget.
//!
//! ## Who owns what
//!
//! The caller supplies the peripheral pages and conservative maxima
//! from the actual hardware and battery. It owns pack identification,
//! input budgets, thermal and JEITA thresholds, termination policy,
//! PD negotiation, watchdog service and secondary topology. [`Controller`]
//! serializes updates across all seven pages. It retains the gate,
//! adapter and connector cleanup obligations across worker borrows.
//! [`feedback::termination`] provides opt-in overshoot protection with
//! caller-supplied gauge data and deadlines for the suspend worker.
//!
//! ## Concurrency contract
//!
//! Latch and acknowledge per-page interrupts through the SPMI arbiter.
//! Pass the line bits to the worker, which calls [`Controller::events`]
//! and reads the corresponding live status. The separately addressed
//! PD PHY delivers packets independently. Quiesce other writers when
//! changing charge or input limits. Check the adapter and secondary
//! after relevant interrupts and at their required service cadence.
//! Keep the same ADC, GPIO and secondary providers across recovery.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | smb5_probe |
//! | handoff | `start` | smb5_init_hw, read existing configuration |
//! | configure | `configure`, `usb`, `typec` | smblib_set_charge_param, smblib_set_icl_current, smb5_configure_typec |
//! | start | `enable` | smblib_chg_disable_vote_callback |
//! | run | `status`, `port`, `events` | smblib_get_prop_batt_status, smblib_get_prop_typec_mode |
//! | thermal | `thermal`, `regulate`, `monitor` | smb5_configure_mitigation, smblib_soft_jeita_arb_wa |
//! | secondary | `allocation`, `secondary` | smblib_select_sec_charger |
//! | stop | `stop` | inhibit SMB_EN, disable charging, VCONN and boost |
//! | recover | `stop`, `start`, `configure` | quiesce and reapply limits |
//!
//! ## Wiring it into a kernel
//!
//! Select the PMIC variant outside the driver. Read firmware state
//! before taking control. Use [`Controller::reset_legacy`] when a cable
//! was already present at boot. On a detached port [`Controller::input_setup`]
//! applies the selected float and collapse response while CC is disabled.
//! Configure the pack with other chargers off.
//! Only enable after supplying a valid, negotiated input budget and
//! checking thermals. Leave the battery path powered when stopping.
//! Recover failed or interrupted configuration before enabling again.
//! On an alarm finish [`Controller::protect`], stop independent supplies
//! and release grants through [`secondary::Link::stop`]. Close any QC
//! session through [`qc::Link::release`]. The connector interlock
//! requires [`Controller::recover_connector`] before a new cycle.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-smb5";
pub mod connector;
pub mod ctrl;
pub mod error;
pub mod feedback;
pub mod input;
mod io;
pub mod oplus;
pub mod policy;
#[cfg(kani)]
mod proofs;
pub mod qc;
pub mod regs;
pub mod regulation;
pub mod sdam;
pub mod secondary;
pub mod sweep;
pub mod typec;
pub mod wire;
pub use ctrl::{Chip, Config, Controller, Events, Handoff, Pages, State, Status, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use input::{Aicl, Allowance, Input, Standard};
pub use typec::{Partner, Port, Role};
pub use usb_pd::typec::{Charger, Orientation, Rp};
pub use wire::{Adapter, Cap, Charge, Frequency, Phase, Recharge, Safety, Termination, Watchdog};
