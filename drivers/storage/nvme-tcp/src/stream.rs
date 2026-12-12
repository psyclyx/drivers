//! The byte stream a queue runs over: the caller's TCP connection (or TLS
//! session, or an in-memory pipe), behind a non-blocking trait.
//!
//! NVMe/TCP uses one connection per queue (admin and each I/O queue). The
//! crate never opens, binds or closes sockets: the caller connects to the
//! target (port 4420, or [`DISC_PORT`](crate::wire::pdu::DISC_PORT) for
//! discovery), sets `TCP_NODELAY` and no-linger as Linux
//! `nvme_tcp_alloc_queue()` does, and hands the connected stream to a
//! [`Queue`](crate::queue::Queue). A closed stream is the transport's
//! "device gone": every operation on its queue then fails with
//! `Error::Gone`.

/// Why a stream operation moved no bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamError {
    /// Nothing can move right now (`EAGAIN`): try again after the stream
    /// is readable or writable.
    WouldBlock,
    /// The connection is closed or reset; nothing will ever move again.
    Closed,
}

/// A connected, ordered, reliable byte stream that never blocks.
///
/// Both methods move as many bytes as they can without waiting and say
/// how many; a short count is normal. `Ok(0)` from [`read`](Self::read)
/// into a non-empty buffer means end of stream (treated as
/// [`StreamError::Closed`]); `Ok(0)` from [`write`](Self::write) of a
/// non-empty buffer is treated as [`StreamError::WouldBlock`].
pub trait Stream {
    /// Read up to `buf.len()` bytes.
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, StreamError>;
    /// Write up to `buf.len()` bytes.
    fn write(&mut self, buf: &[u8]) -> Result<usize, StreamError>;
}

impl<S: Stream + ?Sized> Stream for &mut S {
    #[inline]
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, StreamError> {
        (**self).read(buf)
    }
    #[inline]
    fn write(&mut self, buf: &[u8]) -> Result<usize, StreamError> {
        (**self).write(buf)
    }
}
