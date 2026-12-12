//! The control queues: [`libie::cq::ControlQueue`] in this crate's error
//! vocabulary, and the geometries `ice_set_ctrlq_len()` gives the admin
//! queue and the PF mailbox (Linux `ice_controlq.c`, `ice_main.c`).
//!
//! The admin queue (to firmware) and the mailbox (to VFs) are two
//! instances over different register sets ([`regs::ADMINQ`],
//! [`regs::MAILBOXQ`]). The queue is a value with the sync primitives only
//! (`submit`/`poll`, `receive`); [`Controller::command`] is the thin
//! wrapper that waits under `Timeouts::command`.
//!
//! [`regs::ADMINQ`]: crate::regs::ADMINQ
//! [`regs::MAILBOXQ`]: crate::regs::MAILBOXQ
//! [`Controller::command`]: crate::ctrl::Controller::command

use libie::cq::{Geometry, Response};

/// A control queue reporting in this crate's [`Error`](crate::Error).
pub type ControlQueue<D> = libie::cq::ControlQueue<D, crate::error::Vocab>;

/// Ring base alignment the driver requires. Linux allocates the rings
/// with `dma_alloc_coherent()` (page aligned); descriptors need 32.
pub const RING_ALIGN: u64 = 64;

/// `ice_set_ctrlq_len()` for the admin queue: `ICE_AQ_LEN` (192)
/// descriptors each way, 4 KiB buffers; a response is `datalen` bytes
/// (`ice_sq_send_cmd()`).
pub const ADMIN: Geometry = Geometry {
    sq_len: 192,
    rq_len: 192,
    sq_buf: 4096,
    rq_buf: 4096,
    align: RING_ALIGN,
    response: Response::Written,
};

/// `ice_set_ctrlq_len()` for the mailbox: `ICE_MBXSQ_LEN` (64) send,
/// `PF_MBX_ARQLEN_ARQLEN_M` (1023) receive, 4 KiB buffers.
pub const MAILBOX: Geometry = Geometry {
    sq_len: 64,
    rq_len: 1023,
    ..ADMIN
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_geometries() {
        assert!(ADMIN.is_valid() && MAILBOX.is_valid());
        assert_eq!(ADMIN.sq_bytes(), 192 * 32 + 4096);
        assert_eq!(MAILBOX.rq_bytes(), 1023 * (32 + 4096));
    }
}
