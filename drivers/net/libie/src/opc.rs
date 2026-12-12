//! The opcodes libie names (`enum libie_adminq_opc`): the generic commands
//! every Intel admin queue answers the same way. Each driver keeps its own
//! table for the rest (`enum i40e_admin_queue_opc`, `enum ice_adminq_opc`).

/// Get firmware and API versions (direct).
pub const GET_VER: u16 = 0x0001;
/// Send the driver version (indirect).
pub const DRIVER_VER: u16 = 0x0002;
/// Queue shutdown (direct).
pub const Q_SHUTDOWN: u16 = 0x0003;
/// Request resource ownership (direct).
pub const REQ_RES: u16 = 0x0008;
/// Release resource ownership (direct).
pub const RELEASE_RES: u16 = 0x0009;
/// List function capabilities (indirect).
pub const LIST_FUNC_CAPS: u16 = 0x000A;
/// List device capabilities (indirect).
pub const LIST_DEV_CAPS: u16 = 0x000B;
