//! On-the-wire data, usable alone (a packet-capture reader, a fuzzer, the
//! model): the HWRM envelope and commands, buffer descriptors, completion
//! and notification entries, async events and doorbell values. Pure
//! encode/decode; no registers, no waiting.

pub mod bd;
pub mod bs;
pub mod cmd;
pub mod cmpl;
pub mod db;
pub mod event;
pub mod hwrm;

pub use cmd::Command;
pub use cmpl::{AggCmpl, AsyncCmpl, NqCn, RxCmpl, TxCmpl};
pub use db::{DbFormat, DbOp, DbRing, DbValue, Doorbell};
pub use event::AsyncEvent;
pub use hwrm::{HwrmErr, RespHeader};
