//! One channel's transfer ring (`struct mhi_chan`'s `tre_ring`), owned by
//! the client that uses the channel. The ring memory is the caller's
//! `DmaBuffer`; the core writes transfer elements into it through
//! [`Host::queue`](crate::Host::queue) and reclaims them through
//! [`Host::complete`](crate::Host::complete), which also own the
//! doorbell and the channel context (both live with the host).
//!
//! Linux keeps a parallel `buf_ring` of `struct mhi_buf_info` (the
//! client's cookie per element); here the element's index ([`Slot`]) is
//! the cookie, and the caller keeps whatever it needs per slot.

use hw::{DmaBuffer, Slot};

use crate::config::{ChannelConfig, Dir};
use crate::error::{Invalid, Result};
use crate::ring::{MhiRing, ring_align, ring_bytes};
use crate::wire::{ChState, ELEMENT_SIZE, Element, Tre};

/// One buffer the device finished with (`struct mhi_result`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Xfer {
    /// The element (the slot [`Host::queue`](crate::Host::queue) returned).
    pub slot: Slot,
    /// Bytes transferred (`bytes_xferd`: the event's length for the last
    /// element, the element's own length for chained ones, never more
    /// than was queued).
    pub len: u32,
    /// `MHI_EV_CC_OVERFLOW` (`transaction_status = -EOVERFLOW`).
    pub overflow: bool,
}

/// What a channel looks like as plain data ([`Channel::state`]): enough to
/// rebuild it in another context with [`Channel::from_parts`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelState {
    /// The read pointer.
    pub rp: u64,
    /// The write pointer.
    pub wp: u64,
    /// The host's view of the channel state.
    pub ch: ChState,
    /// The host generation the channel was started in.
    pub generation: u32,
    /// Burst-mode doorbell armed (`db_cfg.db_mode`).
    pub db_mode: bool,
}

/// A channel's transfer ring and host-side state.
#[derive(Debug)]
pub struct Channel<D> {
    pub(crate) buf: D,
    pub(crate) cfg: ChannelConfig,
    pub(crate) ring: MhiRing,
    pub(crate) ch: ChState,
    pub(crate) db_mode: bool,
    pub(crate) generation: u32,
}

impl<D: DmaBuffer> Channel<D> {
    /// A channel per `cfg` over `buf`, which must hold
    /// `cfg.num_elements * 16` bytes aligned to that length rounded up to
    /// a power of two (`mhi_alloc_aligned_ring()`). Touches nothing.
    pub fn new(buf: D, cfg: &ChannelConfig) -> Result<Self> {
        if cfg.num_elements < 2 {
            return Err(Invalid::NoElements { ring: cfg.num }.into());
        }
        let need = ring_bytes(cfg.num_elements);
        if buf.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: buf.len(),
            }
            .into());
        }
        let align = ring_align(cfg.num_elements);
        if !buf.bus_addr().is_aligned(align) {
            return Err(Invalid::Misaligned { align }.into());
        }
        let ring = MhiRing::new(buf.bus_addr().0, cfg.num_elements)
            .ok_or(Invalid::Misaligned { align })?;
        Ok(Self {
            buf,
            cfg: *cfg,
            ring,
            ch: ChState::DISABLED,
            db_mode: true,
            generation: 0,
        })
    }

    /// Rebuild a channel from its buffer, configuration and a
    /// [`state`](Self::state) snapshot; `None` if the pointers do not fit
    /// the ring. Touches no memory.
    pub fn from_parts(buf: D, cfg: &ChannelConfig, s: ChannelState) -> Result<Option<Self>> {
        let mut c = Self::new(buf, cfg)?;
        if !c.ring.restore(s.rp, s.wp) {
            return Ok(None);
        }
        c.ch = s.ch;
        c.generation = s.generation;
        c.db_mode = s.db_mode;
        Ok(Some(c))
    }

    /// The indices and flags, as plain data.
    #[must_use]
    pub const fn state(&self) -> ChannelState {
        ChannelState {
            rp: self.ring.rp(),
            wp: self.ring.wp(),
            ch: self.ch,
            generation: self.generation,
            db_mode: self.db_mode,
        }
    }

    /// The channel number.
    #[must_use]
    pub const fn num(&self) -> u32 {
        self.cfg.num
    }
    /// Its direction.
    #[must_use]
    pub const fn dir(&self) -> Dir {
        self.cfg.dir
    }
    /// Its configuration.
    #[must_use]
    pub const fn config(&self) -> &ChannelConfig {
        &self.cfg
    }
    /// The host's view of its state (`mhi_chan->ch_state`).
    #[must_use]
    pub const fn ch_state(&self) -> ChState {
        self.ch
    }
    /// The ring arithmetic.
    #[must_use]
    pub const fn ring(&self) -> &MhiRing {
        &self.ring
    }
    /// `mhi_queue_is_full()`.
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.ring.is_full()
    }
    /// Elements that can still be queued (`mhi_get_free_desc_count()`).
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.avail()
    }
    /// Elements queued and not yet completed.
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.used()
    }
    /// The ring buffer.
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// Give the ring buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Read back the element at `addr` (ours, so `sync_for_cpu` first).
    pub(crate) fn read_tre(&self, addr: u64) -> Tre {
        let off = self.ring.offset_of(addr);
        self.buf.sync_for_cpu(off, ELEMENT_SIZE);
        let mut b = [0; ELEMENT_SIZE];
        self.buf.read_bytes(off, &mut b);
        Tre::decode(Element::from_bytes(&b))
    }

    /// Write `tre` at the write pointer and publish it; returns its slot.
    pub(crate) fn push(&mut self, tre: Tre) -> Slot {
        let wp = self.ring.wp();
        let off = self.ring.offset_of(wp);
        self.buf.write_bytes(off, &tre.encode().to_bytes());
        self.buf.sync_for_device(off, ELEMENT_SIZE);
        self.ring.add();
        Slot(self.ring.index_of(wp))
    }
}
