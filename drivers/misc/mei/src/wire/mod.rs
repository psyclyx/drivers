//! What crosses the circular buffers and configuration space, as pure
//! codecs usable without the driver (a trace decoder, a fuzzer, the
//! model):
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`hdr`] | `struct mei_msg_hdr`, slot arithmetic, the fragment split rule |
//! | [`hbm`] | host bus messages: [`hbm::Request`], [`hbm::Message`], [`hbm::Version`], [`hbm::Features`], [`hbm::ClientProperties`], [`hbm::Status`] |
//! | [`ext`] | extended headers (virtual tags) |
//! | [`addr`] | [`addr::AddrMap`]: sets of one-byte client addresses |
//! | [`uuid`] | [`uuid::Uuid`] (`uuid_le`) and the well-known client ids |
//! | [`fw_status`] | `HFS_1..3` fields and [`fw_status::FwStatus`] |

pub mod addr;
pub mod ext;
pub mod fw_status;
pub mod hbm;
pub mod hdr;
pub mod uuid;

pub use addr::AddrMap;
pub use fw_status::FwStatus;
pub use hbm::{ClientProperties, Features, Message, Request, Status, Version};
pub use hdr::MsgHdr;
pub use uuid::Uuid;
