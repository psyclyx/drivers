//! On-the-wire data: UPIUs, UFSHCI descriptors, UIC commands and the
//! descriptors a host reads with query requests. Pure encode/decode over
//! bytes, usable without the driver (a fuzzer, a trace decoder, a device
//! model).
//!
//! | Module | Contents | Byte order |
//! |--------|----------|------------|
//! | [`upiu`] | UPIU header, COMMAND, NOP OUT, QUERY REQUEST/RESPONSE, RESPONSE, TASK MANAGEMENT | big-endian |
//! | [`utrd`] | UTRD (= MCQ SQE), PRDT entry, MCQ CQE, UTMRD, OCS | little-endian |
//! | [`uic`] | UIC commands, UniPro attribute ids, power modes | registers |
//! | [`desc`] | query opcodes / IDNs / results; device, geometry, unit, interconnect and string descriptors | big-endian |

pub mod desc;
pub mod power;
pub mod uic;
pub mod upiu;
pub mod utrd;

pub use desc::{DeviceDesc, GeometryDesc, UnitDesc};
pub use uic::{PaLayerAttr, UicCommand};
pub use upiu::{Header, Query, Response, TaskRequest, TaskResponse};
pub use utrd::{CqEntry, DataDirection, RequestHeader, UcdLayout, Utrd};
