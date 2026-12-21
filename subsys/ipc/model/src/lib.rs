//! In-memory service endpoints with finite queues and overwrite simulation.
#![forbid(unsafe_code)]
mod boot;
pub use boot::Boot;
mod mapped;
pub use mapped::Mapped;
pub mod radio;
use hw::Kind;
use ipc::{Occupancy, Packet, Stream};
use std::collections::VecDeque;

/// Full duplex packet fixture.
pub struct Queue {
    /// Messages from the remote to the application processor.
    pub incoming: VecDeque<Vec<u8>>,
    /// Sent messages awaiting remote consumption.
    pub outgoing: VecDeque<Vec<u8>>,
    /// Upper bound on either packet length.
    pub mtu: usize,
    /// Number of outbound slots.
    pub depth: usize,
    /// Fail the next operation.
    pub fault: Option<Kind>,
}
impl Queue {
    /// No messages in either direction.
    pub fn new(depth: usize, mtu: usize) -> Self {
        Self {
            incoming: VecDeque::new(),
            outgoing: VecDeque::new(),
            mtu,
            depth,
            fault: None,
        }
    }
}
impl Packet for Queue {
    type Error = Kind;
    fn try_send(&mut self, b: &[u8]) -> Result<bool, Kind> {
        if let Some(f) = self.fault.take() {
            return Err(f);
        }
        if b.len() > self.mtu {
            return Err(Kind::Invalid);
        }
        if self.outgoing.len() >= self.depth {
            return Ok(false);
        }
        self.outgoing.push_back(b.to_vec());
        Ok(true)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, Kind> {
        if let Some(f) = self.fault.take() {
            return Err(f);
        }
        let Some(front) = self.incoming.front() else {
            return Ok(None);
        };
        let n = front.len();
        if n > self.mtu {
            return Err(Kind::Device);
        }
        b.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(front);
        self.incoming.pop_front();
        Ok(Some(n))
    }
}
/// Full duplex byte stream with an overwriting remote producer.
pub struct Ring {
    incoming: VecDeque<u8>,
    /// Bytes written by the application processor.
    pub outgoing: VecDeque<u8>,
    capacity: usize,
    lost: u32,
}
impl Ring {
    /// Separate input and output buffers of the given capacity.
    pub fn new(capacity: usize) -> Self {
        Self {
            incoming: VecDeque::new(),
            outgoing: VecDeque::new(),
            capacity,
            lost: 0,
        }
    }
    /// Produce input, discarding the oldest bytes if necessary.
    pub fn produce(&mut self, bytes: &[u8]) {
        for &v in bytes {
            self.incoming.push_back(v);
            if self.incoming.len() > self.capacity {
                self.lost = self.lost.saturating_add(1);
                self.incoming.pop_front();
            }
        }
    }
}
impl Stream for Ring {
    type Error = Kind;
    fn occupancy(&mut self) -> Result<Occupancy, Kind> {
        Ok(Occupancy {
            readable: self.incoming.len(),
            writable: self.capacity.saturating_sub(self.outgoing.len()),
            lost: self.lost,
        })
    }
    fn try_read(&mut self, b: &mut [u8]) -> Result<usize, Kind> {
        let n = b.len().min(self.incoming.len());
        for (dst, src) in b.iter_mut().zip(self.incoming.drain(..n)) {
            *dst = src;
        }
        if !b.is_empty() {
            self.lost = 0;
        }
        Ok(n)
    }
    fn try_write(&mut self, b: &[u8]) -> Result<usize, Kind> {
        let n = b.len().min(self.occupancy()?.writable);
        self.outgoing.extend(&b[..n]);
        Ok(n)
    }
}

/// Inject cancellation immediately before or after a firmware call.
/// Retain both the plugin and the same interruption counter across retry.
pub struct Interrupted<'a, R: ?Sized> {
    /// Endpoint to exercise.
    pub plugin: &'a mut R,
    /// Boundaries relative to this series of RPCs.
    pub interruption: &'a mut sim::Interruption,
}
impl<const N: usize, R: ipc::Rpc<N> + ?Sized> ipc::Rpc<N> for Interrupted<'_, R> {
    type Error = R::Error;
    async fn call<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: [u32; N],
    ) -> Result<[u32; N], Self::Error> {
        self.interruption
            .around_async(|| self.plugin.call(h, cmd))
            .await
    }
}

/// Immediate echo of a fixed-width firmware message, with no device state.
/// Useful for endpoints whose futures must be movable between executors.
#[derive(Debug, Clone, Copy)]
pub struct Loopback;
impl<const N: usize> ipc::Rpc<N> for Loopback {
    type Error = Kind;
    fn call<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        _: &H,
        words: [u32; N],
    ) -> impl core::future::Future<Output = Result<[u32; N], Kind>> {
        core::future::ready(Ok(words))
    }
}

/// Datagram fixture with peer-preserving queues and whole-message
/// backpressure. Use [`Self::post`] to enforce inbound bounds or
/// inject deliberately malformed traffic through the public queues.
pub struct Socket<A> {
    /// Peer and payload of each inbound datagram.
    pub incoming: VecDeque<(A, Vec<u8>)>,
    /// Destination and payload of each outbound datagram.
    pub outgoing: VecDeque<(A, Vec<u8>)>,
    /// Maximum number of messages per direction.
    pub depth: usize,
    /// Maximum payload length.
    pub mtu: usize,
    /// Fail the next transport operation.
    pub fault: Option<Kind>,
    /// Return false for this many otherwise valid send attempts.
    pub busy: usize,
    /// Host send and receive attempts.
    pub accesses: usize,
    gone_at: Option<usize>,
}
impl<A> Socket<A> {
    /// Create a connected fixture with two empty queues.
    pub fn new(depth: usize, mtu: usize) -> Self {
        Self {
            incoming: VecDeque::new(),
            outgoing: VecDeque::new(),
            depth,
            mtu,
            fault: None,
            busy: 0,
            accesses: 0,
            gone_at: None,
        }
    }
    /// Inject a peer datagram, preserving queue contents on backpressure.
    pub fn post(&mut self, peer: A, bytes: &[u8]) -> Result<bool, Kind> {
        if bytes.len() > self.mtu {
            return Err(Kind::Invalid);
        }
        if self.incoming.len() >= self.depth {
            return Ok(false);
        }
        self.incoming.push_back((peer, bytes.to_vec()));
        Ok(true)
    }
    /// Lose the endpoint starting at a one-based host access.
    pub fn vanish_at(&mut self, index: usize) {
        self.gone_at = Some(index);
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at.is_some_and(|i| i <= self.accesses) {
            return Err(Kind::Gone);
        }
        if let Some(k) = self.fault.take() {
            return Err(k);
        }
        Ok(())
    }
}
impl<A: Copy + Eq> ipc::Datagram for Socket<A> {
    type Address = A;
    type Error = Kind;
    fn try_send_to(&mut self, dest: A, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if bytes.len() > self.mtu {
            return Err(Kind::Invalid);
        }
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        if self.outgoing.len() >= self.depth {
            return Ok(false);
        }
        self.outgoing.push_back((dest, bytes.to_vec()));
        Ok(true)
    }
    fn try_recv_from(&mut self, dst: &mut [u8]) -> Result<Option<(A, usize)>, Kind> {
        self.access()?;
        let Some((peer, bytes)) = self.incoming.front() else {
            return Ok(None);
        };
        if bytes.len() > self.mtu {
            return Err(Kind::Device);
        }
        let n = bytes.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(bytes);
        let result = (*peer, n);
        self.incoming.pop_front();
        Ok(Some(result))
    }
}
