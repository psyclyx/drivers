//! Where inbound packets go: [`Demux`] routes each one, synchronously, to
//! the value that accounts for it (events to [`Control`], data to
//! [`Data`], the connection events to both), and hands it on decoded.
//! [`Link`] is what an `async` control-path wait borrows to keep that
//! routing going while it waits.
//!
//! Linux queues every received frame on `hdev->rx_q` and `hci_rx_work`
//! dispatches it; here the dispatch happens at the moment the transport
//! hands the packet over, so no packet is ever held anywhere: an event
//! updates the command channel and the credits, a data packet goes
//! straight back to the caller.

use hw::{Barrier, Clock, Instant};

use crate::ctrl::Control;
use crate::data::{Data, Inbound};
use crate::error::Result;
use crate::transport::{Packet, Transport};
use crate::wire::PacketType;
use crate::wire::event::Event;

/// The receive-side router over one controller's [`Control`] and
/// [`Data`]. Build it for one call; it holds nothing of its own.
#[derive(Debug)]
pub struct Demux<'a, const N: usize> {
    control: &'a mut Control,
    data: &'a mut Data<N>,
}

impl<'a, const N: usize> Demux<'a, N> {
    /// Route over `control` and `data`.
    #[inline]
    pub const fn new(control: &'a mut Control, data: &'a mut Data<N>) -> Self {
        Self { control, data }
    }

    /// Account for one inbound packet and return it decoded. An event
    /// updates the command channel (credits, the outstanding command's
    /// reply, inquiry state) and the data path's credits and connection
    /// table; a data packet updates only the data path. Every packet comes
    /// back to the caller, the reply to an outstanding command included
    /// (it is also kept for [`Control::take_reply`]). Never waits.
    #[inline]
    pub fn push<'p>(&mut self, now: Instant, p: Packet<'p>) -> Inbound<'p> {
        if p.kind != PacketType::Event {
            return self.data.on_data(p);
        }
        let Ok(ev) = Event::parse(p.bytes) else {
            self.control.on_malformed();
            return Inbound::Malformed {
                kind: p.kind,
                bytes: p.bytes,
            };
        };
        self.data.on_event(&ev);
        self.control.on_event(&ev, now);
        Inbound::Event(ev)
    }

    /// The receive half of a data-path loop: take the transport's next
    /// complete packet, if any, and [`push`](Self::push) it. The packet
    /// borrows the transport until its next call. Never waits.
    #[inline]
    pub fn poll<'x, H: Clock + Barrier, X: Transport>(
        &mut self,
        hal: &H,
        xport: &'x mut X,
    ) -> Result<Option<Inbound<'x>>> {
        let now = hal.now();
        match xport.recv(hal)? {
            Some(p) => Ok(Some(self.push(now, p))),
            None => Ok(None),
        }
    }
}

/// What an `async` [`Control`] method borrows while it waits: the
/// transport (to send its command and receive), the data path (so
/// credits and connections keep being accounted), and `deliver`, the
/// caller's handler for every packet the wait does not itself consume
/// (ACL/SCO/ISO data, unrelated events, Number Of Completed Packets). A
/// data packet that arrives during a 10 s inquiry reaches `deliver` the
/// moment the transport has it; nothing is buffered or dropped.
/// `deliver` gets the packet both as the transport's bytes (to copy, for
/// a caller that queues it to another context) and decoded, already
/// accounted for (credits returned, connections added).
///
/// For the duration of the wait the data path's *transmit* side is
/// borrowed too. A caller that must keep sending during a long procedure
/// runs the procedure's sync parts itself (see [`Control::submit`] and
/// the `*_start` methods) from the loop that owns the transport.
pub struct Link<'a, X, F, const N: usize> {
    /// The transport.
    pub xport: &'a mut X,
    /// The data path.
    pub data: &'a mut Data<N>,
    /// Where every packet a control-path wait does not consume goes.
    pub deliver: F,
}

impl<X, F, const N: usize> core::fmt::Debug for Link<'_, X, F, N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Link").finish_non_exhaustive()
    }
}

impl<'a, X: Transport, F: FnMut(Packet<'_>, Inbound<'_>), const N: usize> Link<'a, X, F, N> {
    /// Borrow `xport` and `data`; hand unconsumed packets to `deliver`.
    #[inline]
    pub const fn new(xport: &'a mut X, data: &'a mut Data<N>, deliver: F) -> Self {
        Self {
            xport,
            data,
            deliver,
        }
    }
}
