//! Bounded receive queue and single pending transmit.
//!
//! linux: gnss_io_device.c io_dev_recv_betp and misc_read.
//! Reserve a receive slot before touching SPI, including for writes.
use crate::{BLOCK, Controller, Error, Invalid, Irq, MAX_TX, Result, State, Tx, padded};
use gpio::Gpio;
use hw::{Diag, Instant, Sleep, error::BusError};
use ipc::{Binding, Occupancy, Packet, Stream};
use spi::Words;

/// Maximum number of receive slots, MAX_RXQ_DEPTH.
pub const MAX_DEPTH: usize = 1024;

/// Result of a successful worker pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pump {
    /// No level and no queued transmit.
    Idle,
    /// Read from the queue before trying again.
    Full,
    /// One application write completed with a padded SPI reply.
    Exchange {
        /// Original application length.
        sent: usize,
        /// Padded duplex reply size.
        received: usize,
    },
    /// One unsolicited receive burst was queued.
    Received(usize),
}

/// Allocation-free endpoint. One slot holds one receive burst or one
/// full-duplex reply. Stream reads span slots. A subsequent packet read
/// returns the remainder of the head slot after any partial stream read.
#[must_use]
pub struct Queue<'a> {
    boot: Binding,
    tx: &'a mut [u8],
    tx_len: usize,
    uncertain: bool,
    rx: &'a mut [u8],
    lengths: &'a mut [u16],
    stride: usize,
    head: usize,
    offset: usize,
    used: usize,
    readable: usize,
}
pub(crate) fn dimensions(tx: usize, rx: usize, slots: usize) -> Option<usize> {
    let need = padded(tx)?;
    if !(1..=MAX_DEPTH).contains(&slots) {
        return None;
    }
    let stride = rx / slots;
    (stride >= BLOCK && stride >= need).then_some(stride)
}
impl<'a> Queue<'a> {
    /// Divide `rx` into equal slots, one per entry in `lengths`. Each
    /// must fit a [`BLOCK`] and the largest padded write. The length
    /// of `tx` sets the send limit up to [`MAX_TX`].
    pub fn new(tx: &'a mut [u8], rx: &'a mut [u8], lengths: &'a mut [u16]) -> Result<Self> {
        let stride = dimensions(tx.len(), rx.len(), lengths.len()).ok_or(Invalid::Queue)?;
        Ok(Self {
            boot: Binding::new(),
            tx,
            tx_len: 0,
            uncertain: false,
            rx,
            lengths,
            stride,
            head: 0,
            offset: 0,
            used: 0,
            readable: 0,
        })
    }
    /// Bind before giving the queue to an IPC client. The first
    /// worker pass also binds an unbound queue. Reuse with a new
    /// controller instance requires an explicit [reset](Self::reset).
    pub fn bind<P>(&mut self, c: &Controller<P>) -> Result<()> {
        if c.state() != State::Running {
            return Err(Invalid::State.into());
        }
        if self.boot.bind(Some(c.generation())) {
            Ok(())
        } else {
            Err(Invalid::Stale.into())
        }
    }
    /// Controller generation attached to all data and pending writes.
    pub const fn generation(&self) -> Option<u64> {
        self.boot.generation()
    }
    /// Discard outstanding local writes and replies after idling the bus
    /// and reconciling interrupted SPI writes via [`Self::resolve_tx`].
    /// Bind again before issuing commands to a restarted receiver.
    pub fn reset(&mut self) -> Result<()> {
        if self.uncertain {
            return Err(Invalid::Uncertain.into());
        }
        self.tx_len = 0;
        self.head = 0;
        self.offset = 0;
        self.used = 0;
        self.readable = 0;
        self.boot.reset();
        Ok(())
    }
    /// Number of pending bursts and replies.
    pub const fn queued(&self) -> usize {
        self.used
    }
    /// Original bytes awaiting transmission or reconciliation.
    pub fn pending_tx(&self) -> &[u8] {
        &self.tx[..self.tx_len]
    }
    /// An interrupted write needs host confirmation before further SPI.
    pub const fn uncertain(&self) -> bool {
        self.uncertain
    }
    /// Resolve a possibly transmitted message. Retry only after confirming
    /// that replay is safe. Otherwise discard the pending write.
    pub fn resolve_tx(&mut self, retry: bool) -> Result<()> {
        if !self.uncertain {
            return Err(Invalid::State.into());
        }
        if !retry {
            self.tx_len = 0;
        }
        self.uncertain = false;
        Ok(())
    }
    /// Remaining length of the oldest reply or burst.
    pub fn next_len(&self) -> Option<usize> {
        (self.used != 0).then(|| usize::from(self.lengths[self.head]) - self.offset)
    }
    fn free_tx(&self) -> usize {
        if self.tx_len == 0 { self.tx.len() } else { 0 }
    }
    fn consume(&mut self, dst: &mut [u8], available: usize) -> usize {
        let n = available.min(dst.len());
        let from = self.head * self.stride + self.offset;
        dst[..n].copy_from_slice(&self.rx[from..from + n]);
        self.readable -= n;
        if n == available {
            self.offset = 0;
            self.head = (self.head + 1) % self.lengths.len();
            self.used -= 1;
        } else {
            self.offset += n;
        }
        n
    }
    /// Enter wake-only mode once all host work and the wake vote have
    /// drained. Keep the input IRQ armed as a wake source.
    pub fn suspend<
        P: Copy + Eq,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        c: &mut Controller<P>,
        g: &G,
        h: &H,
    ) -> Result<()> {
        if !self.boot.accepts(Some(c.generation())) {
            return Err(Invalid::Stale.into());
        }
        if self.used != 0 || self.tx_len != 0 || c.wake_active(h.now()) {
            return Err(Invalid::Pending.into());
        }
        c.suspend(g, h)
    }

    fn next_slot<P>(&mut self, c: &Controller<P>) -> Result<Option<usize>> {
        if self.uncertain {
            return Err(Invalid::Uncertain.into());
        }
        self.bind(c)?;
        Ok((self.used < self.lengths.len()).then(|| (self.head + self.used) % self.lengths.len()))
    }

    /// Reserve the next reply slot and assert AP2GNSS for a queued
    /// write. Allows the host to wait for the ready interrupt without
    /// holding the SPI bus or GPIO controller. Keep the interrupt and
    /// wake vote alive until completion or explicit cancellation.
    pub fn request<
        'b,
        P: Copy + Eq,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &'b mut self,
        c: &'b mut Controller<P>,
        g: &mut G,
        h: &H,
    ) -> Result<Request<'b, 'a, P>> {
        let index = self.next_slot(c)?.ok_or(Invalid::Full)?;
        if self.tx_len == 0 {
            return Err(Invalid::State.into());
        }
        c.request(g, h)?;
        Ok(Request(Pass {
            queue: self,
            controller: c,
            index,
        }))
    }

    /// Run one worker pass. A queued write takes priority. If the future
    /// is dropped, completed receive blocks remain readable. Recover the
    /// controller first, then check [`Self::uncertain`] before retrying.
    pub async fn pump<
        P: Copy + Eq,
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        c: &mut Controller<P>,
        s: &mut S,
        g: &mut G,
        h: &H,
    ) -> Result<Pump> {
        self.pump_while(c, s, g, h, |_| true).await
    }
    /// Run one worker pass with the same receive preemption points as
    /// [`Controller::receive_while`]. A queued transmit always wins.
    pub async fn pump_while<
        P: Copy + Eq,
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        c: &mut Controller<P>,
        s: &mut S,
        g: &mut G,
        h: &H,
        keep: impl FnMut(usize) -> bool,
    ) -> Result<Pump> {
        let Some(index) = self.next_slot(c)? else {
            return Ok(Pump::Full);
        };
        if self.tx_len != 0 {
            return self.request(c, g, h)?.finish(s, g, h).await;
        }
        let from = index * self.stride;
        let pass = Pass {
            queue: self,
            controller: c,
            index,
        };
        let rx = &mut pass.queue.rx[from..from + pass.queue.stride];
        let bytes = pass.controller.receive_while(s, g, h, rx, keep).await?;
        Ok(if bytes == 0 {
            Pump::Idle
        } else {
            Pump::Received(bytes)
        })
    }
}

/// Reserved reply and retained application write. Dropping this value
/// leaves the handshake armed. Use [`Controller::recover`] to release
/// AP2GNSS, idling SPI first if a transfer was interrupted.
#[must_use]
pub struct Request<'b, 'q, P>(Pass<'b, 'q, P>);
impl<P: Copy + Eq> Request<'_, '_, P> {
    /// Original ready deadline for scheduling the worker.
    pub const fn deadline(&self) -> Option<Instant> {
        self.0.controller.request_deadline()
    }
    /// Record the input interrupt. See [`Irq::at`].
    pub fn on_irq(&mut self, irq: Irq) {
        self.0.controller.on_irq(irq);
    }
    /// Abandon the pending handshake and retain the write. Returns true
    /// when the peer has data after releasing AP2GNSS.
    pub fn cancel<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        self.0.controller.recover(g, h)
    }
    /// Submit the reserved write once. A successful write publishes its
    /// duplex reply even if releasing AP2GNSS then fails.
    pub async fn finish<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        self,
        s: &mut S,
        g: &mut G,
        h: &H,
    ) -> Result<Pump> {
        let pass = self.0;
        let from = pass.index * pass.queue.stride;
        let sent = pass.queue.tx_len;
        let rx = &mut pass.queue.rx[from..from + pass.queue.stride];
        let received = pass
            .controller
            .finish(s, g, h, &pass.queue.tx[..sent], rx)
            .await?;
        Ok(Pump::Exchange { sent, received })
    }
}
/// Publish only completed messages, including on future cancellation.
/// No device access or borrowed resource release occurs in Drop.
struct Pass<'a, 'q, P> {
    queue: &'a mut Queue<'q>,
    controller: &'a mut Controller<P>,
    index: usize,
}
impl<P> Drop for Pass<'_, '_, P> {
    fn drop(&mut self) {
        let progress = self.controller.progress();
        if progress.bytes > 0 {
            debug_assert!(progress.bytes <= MAX_TX && progress.bytes <= self.queue.stride);
            self.queue.lengths[self.index] = progress.bytes as u16;
            self.queue.used += 1;
            self.queue.readable += progress.bytes;
        }
        match progress.tx {
            Tx::Idle | Tx::Requested => (),
            Tx::InFlight => self.queue.uncertain = true,
            Tx::Complete => self.queue.tx_len = 0,
        }
    }
}

impl Packet for Queue<'_> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.generation()
    }
    fn try_send(&mut self, b: &[u8]) -> Result<bool> {
        if b.is_empty() || b.len() > self.tx.len() {
            return Err(Invalid::Length(b.len()).into());
        }
        if self.tx_len > 0 {
            return Ok(false);
        }
        self.tx[..b.len()].copy_from_slice(b);
        self.tx_len = b.len();
        Ok(true)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>> {
        let Some(n) = self.next_len() else {
            return Ok(None);
        };
        if b.len() < n {
            return Err(Invalid::Buffer(n).into());
        }
        Ok(Some(self.consume(b, n)))
    }
}
impl Stream for Queue<'_> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.generation()
    }
    fn occupancy(&mut self) -> Result<Occupancy> {
        Ok(Occupancy {
            readable: self.readable,
            writable: self.free_tx(),
            lost: 0,
        })
    }
    fn try_write(&mut self, b: &[u8]) -> Result<usize> {
        let n = self.free_tx().min(b.len());
        if n != 0 {
            self.tx[..n].copy_from_slice(&b[..n]);
            self.tx_len = n;
        }
        Ok(n)
    }
    fn try_read(&mut self, b: &mut [u8]) -> Result<usize> {
        let mut read = 0;
        while read < b.len() {
            let Some(n) = self.next_len() else { break };
            read += self.consume(&mut b[read..], n);
        }
        Ok(read)
    }
}
