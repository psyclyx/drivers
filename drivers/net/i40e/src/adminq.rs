//! The Admin Queue: [`libie::cq::ControlQueue`] over the `PF_ATQ*`/`PF_ARQ*`
//! registers ([`ADMINQ`](crate::regs::ADMINQ)), in this crate's error
//! vocabulary, with i40e's sizes and rules (Linux `i40e_adminq.c`,
//! `i40e_main.c` `i40e_init_adminq()`'s callers).
//!
//! The queue is the sync half of the command channel (`submit`/`poll`,
//! `next_event`, `stage`); [`Controller::admin`](crate::ctrl::Controller::admin)
//! is the `async` wrapper under `Timeouts::asq_cmd`.

use libie::cq::{Geometry, Response};

/// The Admin Queue in this crate's [`Error`](crate::Error).
pub type AdminQueue<D> = libie::cq::ControlQueue<D, crate::error::Vocab>;

/// `I40E_ADMINQ_DESC_ALIGNMENT`: rings and buffers are page aligned.
pub const ALIGN: u64 = 4096;
/// `I40E_AQ_LEN`: Linux's ring length.
pub const LINUX_LEN: u16 = 256;
/// `I40E_MAX_AQ_BUF_SIZE`: Linux's buffer size.
pub const LINUX_BUF_LEN: u16 = libie::desc::MAX_BUF_LEN;

/// The geometry of an Admin Queue of `len` descriptors per ring with
/// `buf_len`-byte buffers: page aligned, and a completion hands back the
/// whole buffer sent (`i40e_asq_send_command()` copies `buff_size`).
#[must_use]
pub const fn geometry(len: u16, buf_len: u16) -> Geometry {
    Geometry {
        sq_len: len,
        rq_len: len,
        sq_buf: buf_len,
        rq_buf: buf_len,
        align: ALIGN,
        response: Response::Sent,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_geometry() {
        let g = geometry(LINUX_LEN, LINUX_BUF_LEN);
        assert!(g.is_valid());
        assert_eq!(g.sq_bytes(), 256 * 32 + 4096);
        assert_eq!(g.rq_bytes(), 256 * (32 + 4096));
        assert!(!geometry(1, 64).is_valid() && !geometry(1024, 64).is_valid());
        assert!(!geometry(8, 0).is_valid() && !geometry(8, 4097).is_valid());
    }
}
