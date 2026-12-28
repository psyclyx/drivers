//! CSIPHY 2.4.0, the receiver of SM8850 ("canoe").
//!
//! The lane tables, the register map and the start order differ from 1.2.5:
//! digital and analogue words share a lane bank, a reference generator must
//! settle first, and reset is released after the lanes are programmed.
//! [`crate::Input`], [`crate::State`], [`crate::Irq`] and the errors are
//! shared with the older revision.
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_csiphy_parse_dt_info |
//! | Start | [`Controller::start`] | CAM_START_DEV, first source |
//! | Second source | [`Controller::set_active`] | CAM_START_DEV, CAM_STOP_DEV while shared |
//! | Interrupt | [`crate::IrqHandle::take_irq`] | cam_csiphy_irq |
//! | Stop | [`Controller::stop`] | CAM_STOP_DEV, last source |

mod ctrl;
mod lanes;
pub mod regs;
pub mod wire;
pub use ctrl::Controller;
pub use wire::{Board, Config, Plan, Source, Timeouts, Tuning, cphy_settle, dphy_settle};
