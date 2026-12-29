//! # halos-max77779
//!
//! MAX77779 interface PMIC over I²C. Each function owns one target.
//!
//! ## Layers
//!
//! [`ctrl`] owns identification, interrupt routing and SGPIO. [`gauge`]
//! handles fuel-gauge sampling, [`calibration`] loads caller-provided
//! models, [`charger`] controls the buck path, [`protection`] programs
//! the watchdog and current protection. [`droop`] configures battery
//! overloads, undervoltage and event counters. [`paths`] coordinates inputs,
//! source modes and remote switches. [`adapter`] connects the selector
//! and external pump path to the charging subsystem. [`inlim`]
//! regulates wireless current. [`termination`] qualifies DONE and
//! routes charger notifications. [`health`] adjusts calibration and
//! captures history. [`relax`] qualifies learning. [`record`] stores
//! learned parameters and [`journal`] tracks updates. [`scratch`] provides
//! scratch storage. [`vimon`] reads triggered voltage and current pairs.
//! [`wire`] defines the unit conversions. [`firmware`] borrows the
//! gauge, PMIC, charger and VIMON targets together for a vendor update.
//!
//! ## Who owns what
//!
//! The caller supplies the addresses, battery data, sense resistance,
//! external switches and charge policy. The bus and all targets of a
//! given PMIC must be serialized across a full operation.
//!
//! ## Concurrency contract
//!
//! Run on a worker. Mask the parent IRQ before reading pending causes.
//! Use [`irq`] to distribute nested charger causes. Service children first, acknowledge only the handled sources and
//! check for new events before unmasking. The TCPC is a separate client.
//! Configure SGPIO level sources with [`Controller::configure`]. Poll
//! [`Controller::pending`] after arming to catch a preexisting level.
//! Keep the CNHS cycle cell exclusive to one pack and use `Gauge::secure`
//! after an interrupted counter restore. Drain the selected peripherals before [`Controller::gpio_ack`] and
//! [`Controller::ack`]. Recheck from the same serialized worker.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | pmic_i2c_probe |
//! | handoff | `Controller::start` | pmic_init, pmic_irq_probe |
//! | reset | `Gauge::load` on POR | load_gauge_model |
//! | configure | `Controller::configure`, `Charger::configure` | sgpio, charger |
//! | configure | `Charger::detectors`, `Controller::counters` | intf_pmic_init |
//! | run | `Controller::take_droop`, `Controller::droop_ack` | max77779_get_irq, max77779_clr_irq |
//! | start | `Charger::enable` | charger mode callback |
//! | run | `Charger::interrupts`, `Controller::unmask` | max77779_chg_irq_handler, max77779_pmic_bus_sync_unlock |
//! | run | `termination::Completion::on_irq`, `full` | max77779_chgr_irq, max77779_is_full, max77779_get_status |
//! | run | `paths::Config::with_charge_disable_notification` | max77779_wcin_charge_disable_work |
//! | recover | `Charger::recharge`, `paths::Router::recharge` | max77779_enable_sw_recharge |
//! | start | `vimon::Monitor::start` | max77779_vimon_init |
//! | run | `vimon::Monitor::capture`, `arm` | max77779_vimon_irq and max77779_vimon_handle_data |
//! | stop | `vimon::Monitor::stop` | max77779_vimon_direct_stop |
//! | run | `Gauge::sample`, `Controller::pending` | get_property, irq_handler |
//! | restore | `record::Cycles::refresh`, `flush` | max77779_fg_update_cycle_count |
//! | run | `Gauge::history`, `Gauge::tune`, `relax::Worker::service` | maxfg_collect_history_data, max77779_fg_dynrelax |
//! | run | `adapter::Primary`, `inlim::Port::service` | max77779_set_insel, max77779_wcin_inlim_work |
//! | run | `paths::Router::set`, `paths::Router::stop` | max77779_set_usecase, gs201_force_standby |
//! | configure | `firmware::Updater::update` | max77779_fwl_prepare, max77779_fwl_write |
//! | save | `record::Slot::save`, `journal::Attempt::finish` | max77779_save_state_data, perform_firmware_update |
//! | recover | `firmware::Updater::recover` | max77779_fwl_cleanup |
//! | stop | `Charger::stop`, `Controller::stop` | buck-only operation, mask interrupts |
//! | recover | `Gauge::secure`, `Controller::start` | restore locks and reprobe |
//!
//! ## Wiring it into a kernel
//!
//! Probe the PMIC before using children. Keep the adapter powered
//! across each operation, including gauge model verification and lock
//! restoration. Service gauge interrupts from a single worker. Keep
//! charging inhibited until the pack and power contract have been
//! validated. The host owns shutdown and recovery on adapter failure.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "max77779";
pub mod adapter;
pub mod calibration;
pub mod charger;
pub mod ctrl;
pub mod droop;
pub mod error;
pub mod firmware;
pub mod gauge;
pub mod health;
pub mod inlim;
pub mod irq;
pub mod journal;
pub mod paths;
#[cfg(kani)]
mod proofs;
pub mod protection;
pub mod record;
pub mod relax;
pub mod scratch;
pub mod termination;
pub mod vimon;
pub mod wire;
pub use calibration::Model;
pub use charger::{Charger, Input, Limits};
pub use ctrl::{Config, Controller, Debounce, Detected, Direction, Pin, Source, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use gauge::{Gauge, Sample, Timeouts};
pub use scratch::Scratch;
pub use wire::Sense;
