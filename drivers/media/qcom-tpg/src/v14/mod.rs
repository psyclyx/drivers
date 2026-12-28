//! TPG 1.0.4, the generator beside each CSIPHY of SM8850.
//!
//! It sends up to four virtual channels with four data types each, applies
//! a new program at a frame boundary and interrupts for both that and the
//! end of a counted run. The decoder selects it by PHY number.
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | tpg_hw_configure_init_settings |
//! | Start | [`Controller::start`] | tpg_hw_v_1_4_init, configure_global_configs |
//! | Update | [`Controller::update`] | tpg_hw_apply, settings_update |
//! | Interrupt | [`IrqHandle::take_irq`] | tpg_hw_v_1_4_handle_irq |
//! | Stop | [`Controller::stop`] | tpg_hw_v_1_4_stop |

mod ctrl;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, Irq, IrqHandle};
pub use wire::{Channel, Config, Interleave, Plan, Timeouts};
