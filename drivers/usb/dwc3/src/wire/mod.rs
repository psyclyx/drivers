//! What crosses the bus or the register file as data: TRBs and the ring
//! index arithmetic, event buffer entries, endpoint command encodings,
//! the IP/revision and GHWPARAMS decode with the arithmetic Linux derives
//! from them, the threshold register layouts, isochronous frame numbers
//! and TX FIFO sizing. Pure, usable without the
//! driver (a trace decoder, a fuzzer, the model).

pub mod cmd;
pub mod event;
pub mod fifo;
pub mod hwparams;
pub mod isoc;
pub mod threshold;
pub mod trb;

pub use cmd::{CmdDone, CmdStatus, ConfigAction, EpCmd, EpConfig, EpType, SelTiming};
pub use event::{DepEvt, DevEvent, DevEvt, EpEvent, Event, LinkState};
pub use hwparams::{HsPhy, HwMode, HwParams, Ip, PowerOpt, RefClk, SsPhy, SspRate, Version};
pub use trb::{Trb, TrbCtrl, TrbSize, TrbStatus, TrbType};
