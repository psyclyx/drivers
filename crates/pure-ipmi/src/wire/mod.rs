//! On-the-wire data: IPMI messages as the system interface carries them.
//!
//! A request is `[netfn << 2 | lun, cmd, data...]`; a response is
//! `[netfn << 2 | lun, cmd, completion_code, data...]` with the response
//! netfn one more than the request's (IPMI 2.0 §6.2; Linux
//! `include/uapi/linux/ipmi_msgdefs.h`). Everything here is pure
//! encode/decode over bytes and usable alone: a BMC model, a fuzzer or a
//! tool reading a bus trace decodes with the same code the driver uses.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`msg`] | `Request`, `Response`, `CompletionCode`, the netfn and command numbers |
//! | [`device_id`] | the Get Device ID response (`ipmi_demangle_device_id`) and the Get BT Interface Capabilities response |

pub mod device_id;
pub mod msg;

pub use device_id::{AdditionalSupport, BtCapabilities, DeviceId};
pub use msg::{CompletionCode, IPMI_MAX_MSG_LENGTH, Request, Response, cmd, netfn};
