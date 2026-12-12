//! Request and Release Resource (`0x0008`/`0x0009`, `struct
//! libie_aqc_req_res`; Linux `i40e_aq_request_resource()`,
//! `i40e_aq_release_resource()`, `ice_aq_req_res()`,
//! `ice_aq_release_res()`): firmware arbitrates the NVM, the change lock
//! and the global configuration lock between functions.
//!
//! ```text
//! params  0 res_id u16, 2 access u16, 4 timeout u32 (ms), 8 res_number u32,
//!        12 status u16 (global config lock only)
//! ```
//!
//! The acquire loops stay in the drivers: i40e retries `EBUSY` within a
//! fixed bound, ice waits out the owner's remaining time and knows the
//! global lock's "already done".

use crate::desc::{AqRc, Desc};
use crate::opc;

/// The NVM (`LIBIE_AQC_RES_ID_NVM`, `I40E_NVM_RESOURCE_ID`).
pub const NVM: u16 = 1;
/// A software-defined pin.
pub const SDP: u16 = 2;
/// The change lock.
pub const CHNG_LOCK: u16 = 3;
/// The global configuration lock (package download).
pub const GLBL_LOCK: u16 = 4;
/// Read access (`LIBIE_AQC_RES_ACCESS_READ`, `I40E_RESOURCE_READ`).
pub const READ: u16 = 1;
/// Write access (`LIBIE_AQC_RES_ACCESS_WRITE`, `I40E_RESOURCE_WRITE`).
pub const WRITE: u16 = 2;
/// `LIBIE_AQ_RES_GLBL_SUCCESS`: the lock is ours.
pub const GLBL_SUCCESS: u16 = 0;
/// `LIBIE_AQ_RES_GLBL_IN_PROG`: another function holds it.
pub const GLBL_IN_PROG: u16 = 1;
/// `LIBIE_AQ_RES_GLBL_DONE`: someone already did the work.
pub const GLBL_DONE: u16 = 2;

/// A Request Resource command for `res_id` with `access`, asking to hold
/// it `timeout_ms` (0: firmware's default), instance `number`.
#[inline]
#[must_use]
pub const fn request(res_id: u16, access: u16, timeout_ms: u32, number: u32) -> Desc {
    Desc::direct(opc::REQ_RES)
        .with_p16(0, res_id)
        .with_p16(2, access)
        .with_p32(4, timeout_ms)
        .with_p32(8, number)
}

/// A Release Resource command for instance `number` of `res_id`.
#[inline]
#[must_use]
pub const fn release(res_id: u16, number: u32) -> Desc {
    Desc::direct(opc::RELEASE_RES)
        .with_p16(0, res_id)
        .with_p32(8, number)
}

/// The `timeout` a Request Resource completion carries: ms the holder may
/// keep it, or on `EBUSY` how long the current owner still has.
#[inline]
#[must_use]
pub const fn timeout(d: &Desc) -> u32 {
    d.p32(4)
}

/// What a Request Resource completion says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grant {
    /// Ours, to be released within this many ms.
    Granted {
        /// The hold time firmware allows.
        timeout_ms: u32,
    },
    /// Held by another function, which has this many ms left.
    Busy {
        /// The time the current owner may still hold it.
        timeout_ms: u32,
    },
    /// Another function already did the work this lock guards
    /// (`-EALREADY`: global config lock only).
    AlreadyDone,
    /// Firmware refused with this code.
    Refused(AqRc),
}

/// Interpret a Request Resource completion for `res_id`
/// (`ice_aq_req_res()`): the global config lock answers in its `status`
/// field, everything else in the return code (`EBUSY` with the owner's
/// remaining time).
#[must_use]
pub const fn grant(res_id: u16, d: &Desc) -> Grant {
    let timeout_ms = timeout(d);
    if res_id == GLBL_LOCK {
        // linux: the status field decides even when retval is set
        return match d.p16(12) {
            GLBL_SUCCESS => Grant::Granted { timeout_ms },
            GLBL_IN_PROG => Grant::Busy { timeout_ms },
            GLBL_DONE => Grant::AlreadyDone,
            _ => Grant::Busy { timeout_ms: 0 },
        };
    }
    match d.rc() {
        AqRc::Ok => Grant::Granted { timeout_ms },
        AqRc::Ebusy => Grant::Busy { timeout_ms },
        rc => Grant::Refused(rc),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_matches_libie_aqc_req_res() {
        let d = request(NVM, READ, 3000, 7);
        assert_eq!(d.opcode, opc::REQ_RES);
        assert_eq!((d.p16(0), d.p16(2), d.p32(4), d.p32(8)), (1, 1, 3000, 7));
        let r = release(GLBL_LOCK, 2);
        assert_eq!((r.opcode, r.p16(0), r.p32(8)), (opc::RELEASE_RES, 4, 2));
    }

    #[test]
    fn grants() {
        let ok = Desc::direct(opc::REQ_RES).with_p32(4, 3000);
        assert_eq!(grant(NVM, &ok), Grant::Granted { timeout_ms: 3000 });
        let busy = Desc { retval: 12, ..ok };
        assert_eq!(grant(NVM, &busy), Grant::Busy { timeout_ms: 3000 });
        let eio = Desc { retval: 5, ..ok };
        assert_eq!(grant(NVM, &eio), Grant::Refused(AqRc::Eio));
        let done = ok.with_p16(12, GLBL_DONE);
        assert_eq!(grant(GLBL_LOCK, &done), Grant::AlreadyDone);
        let prog = Desc {
            retval: 5,
            ..ok.with_p16(12, GLBL_IN_PROG)
        };
        assert_eq!(grant(GLBL_LOCK, &prog), Grant::Busy { timeout_ms: 3000 });
    }
}
