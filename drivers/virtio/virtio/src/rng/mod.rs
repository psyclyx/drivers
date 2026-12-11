//! virtio-rng (VIRTIO 1.2 §5.4; Linux `drivers/char/hw_random/virtio-rng.c`):
//! one queue of in-buffers the device fills with entropy. No features, no
//! configuration space.
//!
//! `request_entropy()` posts one buffer and kicks; `random_recv_done()`
//! takes it back with the used length; `copy_data()` clamps that length to
//! the buffer ("a malicious or buggy virtio-rng backend can drive either
//! past sizeof(vi->data)") and requests again when it runs dry. Linux keeps
//! exactly one request pending ("we always have a pending entropy request").

use hw::{Barrier, Diag, Segment, Sleep};

use crate::ctrl::Timeouts;
use crate::error::{Result, Wait};
use crate::features::Features;
use crate::pci::Kind;
use crate::ring::{AddError, Slot, Virtqueue, exec_on};

/// The one queue (`"input"`).
pub const QUEUE: u16 = 0;
/// Virtqueues a virtio-rng has.
pub const NUM_QUEUES: u16 = 1;
/// Bytes Linux asks for per request (`vi->data[SMP_CACHE_BYTES]`, at least
/// 32).
pub const LINUX_REQUEST_LEN: u32 = 64;

/// The features to ask for: none.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    Features::NONE
}

/// `request_entropy()` without the kick: post `seg` as one in-buffer. The
/// caller kicks.
#[inline]
pub fn request<B: Barrier + ?Sized, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &B,
    seg: Segment,
    token: T,
) -> Result<Slot, AddError> {
    vq.add(hal, &[], &[seg], token)
}

/// `copy_data()`'s clamp: the bytes a used entry really delivered into a
/// buffer of `buf_len`.
#[inline]
#[must_use]
pub const fn received(used_len: u32, buf_len: u32) -> u32 {
    if used_len < buf_len {
        used_len
    } else {
        buf_len
    }
}

/// Request entropy into `seg` and wait for it (`virtio_read(.., wait =
/// true)`): post, kick, poll for the used entry with `token` (bounded by
/// `Timeouts::request`). Returns the bytes delivered, clamped to the buffer.
/// The queue must carry nothing else.
pub async fn read<H, T, Q>(
    hal: &H,
    vq: &mut Q,
    seg: Segment,
    token: T,
    timeouts: &Timeouts,
) -> Result<u32>
where
    H: Sleep + Barrier + Diag + ?Sized,
    T: Copy + PartialEq,
    Q: Virtqueue<T>,
{
    request(vq, hal, seg, token)?;
    let used = exec_on(hal, vq, token, Wait::Request, timeouts.request).await?;
    Ok(received(used.len, seg.len))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamp_and_constants() {
        assert_eq!(received(10, 64), 10);
        assert_eq!(received(u32::MAX, 64), 64, "a lying device is clamped");
        assert_eq!(wanted(Kind::Modern), Features::NONE);
        assert_eq!((QUEUE, NUM_QUEUES), (0, 1));
    }
}
