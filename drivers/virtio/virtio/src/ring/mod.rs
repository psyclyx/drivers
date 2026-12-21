//! Virtqueues (VIRTIO 1.2 §2.6 split, §2.7 packed; Linux
//! `drivers/virtio/virtio_ring.c`).
//!
//! A virtqueue is the one data structure every virtio device shares: the
//! driver makes buffers available, the device marks them used. Two layouts
//! exist, [`split::SplitQueue`] (descriptor table + available ring + used
//! ring) and [`packed::PackedQueue`] (one descriptor ring with wrap-counter
//! flags), behind one [`Virtqueue`] trait with the same synchronous data
//! path: [`add`](Virtqueue::add) a chain of out/in [`Segment`]s with a
//! caller token, [`kick`](Virtqueue::kick) (notify the device unless it
//! asked not to be), [`poll_used`](Virtqueue::poll_used) (take one used
//! chain back), and the interrupt-suppression controls
//! (`enable_callbacks*`/`disable_callbacks`, Linux
//! `virtqueue_enable_cb*`/`virtqueue_disable_cb`).
//!
//! What Linux keeps in `struct vring_virtqueue` the caller owns here as one
//! value per queue: the ring memory is a [`DmaBuffer`](hw::DmaBuffer) the caller hands in
//! ([`layout`] says how big and how aligned), the per-descriptor state
//! (`desc_state`/`desc_extra`, Linux `kmalloc`s them) is a const-generic
//! table inside the queue value, and the notification register is a
//! [`NotifyReg`] the transport minted. Payload never passes through: a
//! buffer is a [`Segment`] (bus address and length), the token the caller
//! gets back is whatever it put in.
//!
//! ## Why a virtqueue is not a `hw::DescRing`
//!
//! `DescRing` is a host-produced ring whose tail is published with one
//! 32-bit store to a doorbell register and whose entries are consumed in
//! order. A virtqueue publishes its producer index as a 16-bit word *in
//! memory* (`avail->idx`, or the packed descriptor's flags) and only then,
//! conditionally on the device's event suppression, stores a notification;
//! its descriptors are a free list, not a FIFO, because the device returns
//! chains in any order. The index arithmetic that is shared (`need_event`,
//! the wrap counters) is here as pure functions with Kani proofs instead.
//!
//! ## Memory ordering
//!
//! The queue issues every barrier `virtio_ring.c` does, as
//! [`Fence`]s: `virtio_wmb()` before publishing the
//! available index or the head descriptor's flags ([`Fence::DmaWrite`]),
//! `virtio_rmb()` after seeing a used entry and before reading it
//! ([`Fence::DmaRead`]), `virtio_mb()` between exposing the index and
//! reading the device's event suppression ([`Fence::Full`]). With
//! `VIRTIO_F_ORDER_PLATFORM` negotiated the queue uses `Full` for all three,
//! as Linux drops `weak_barriers`. `DmaBuffer::sync_for_device`/`sync_for_cpu`
//! bracket every access to the ring memory.

pub mod layout;
pub mod packed;
pub mod split;
pub mod wire;

use hw::Hal;
use hw::{Barrier, Bound, BusAddr, Fence, Mmio, Segment, wait};

use crate::error::{Error, Fault, Invalid, Wait};
use crate::features::Features;

/// The id of a chain as the device will report it: the index of its head
/// descriptor in the descriptor table (split) or the buffer id the driver
/// chose for it (packed). The caller does not need it (the token comes
/// back), but a device model or a trace reader does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Slot(pub u16);

/// One chain the device has finished with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Used<T> {
    /// The caller's token from [`Virtqueue::add`].
    pub token: T,
    /// Bytes the device wrote into the chain's in-buffers (`len` of the
    /// used element; a device may lie, so a consumer clamps it to what it
    /// posted).
    pub len: u32,
    /// The chain id.
    pub slot: Slot,
}

/// Why [`Virtqueue::add`] refused a chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AddError {
    /// Not enough free descriptors (`-ENOSPC`); kick, reclaim with
    /// [`Virtqueue::poll_used`] and retry.
    Full {
        /// Descriptors the chain needs.
        need: u16,
        /// Descriptors free.
        free: u16,
    },
    /// The chain is not usable.
    Invalid(Invalid),
    /// The queue is broken (`-EIO`); see [`Virtqueue::fault`].
    Broken(BadRing),
}

impl From<Invalid> for AddError {
    fn from(i: Invalid) -> Self {
        AddError::Invalid(i)
    }
}

/// How the device broke the queue (Linux `BAD_RING()`; the queue stops
/// working until [`Virtqueue::reset`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BadRing {
    /// A used entry names a descriptor beyond the ring ("id %u out of range").
    IdOutOfRange(u16),
    /// A used entry names a descriptor that is not the head of a chain the
    /// driver made available ("id %u is not a head!").
    NotAHead(u16),
}

impl core::fmt::Display for BadRing {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::IdOutOfRange(id) => write!(f, "used id {id} out of range"),
            Self::NotAHead(id) => write!(f, "used id {id} is not a head"),
        }
    }
}

/// A chain a synchronous helper could not add is a control-path error:
/// a full queue means the caller's queue carries other requests
/// ([`Invalid::QueueFull`]), a broken one is [`Fault::QueueBroken`].
impl From<AddError> for Error {
    fn from(e: AddError) -> Self {
        match e {
            AddError::Full { need, free } => Invalid::QueueFull { need, free }.into(),
            AddError::Invalid(i) => i.into(),
            AddError::Broken(b) => Fault::QueueBroken(b).into(),
        }
    }
}

/// Kick `vq` and wait under `bound` for the used entry carrying `token`:
/// the command channel every synchronous virtio helper shares (virtio-net
/// `virtnet_send_command_reply()`, virtio-console `__send_control_msg()`,
/// virtio-scsi `virtscsi_tmf()`, virtio-gpu `virtio_gpu_init()`'s
/// `GET_DISPLAY_INFO`, ...). The caller has added the chain; `what` labels
/// the wait. A device fault on the queue ends the wait at once as
/// [`Fault::QueueBroken`]; a used entry with another token is consumed and
/// dropped, so the queue must carry nothing else.
pub async fn exec_on<H, T, Q>(
    hal: &H,
    vq: &mut Q,
    token: T,
    what: Wait,
    bound: Bound,
) -> Result<Used<T>, Error>
where
    H: Hal + ?Sized,
    T: Copy + PartialEq,
    Q: Virtqueue<T>,
{
    vq.kick(hal);
    wait::until(hal, what, bound, || {
        if let Some(b) = vq.fault() {
            return Some(Err(Fault::QueueBroken(b).into()));
        }
        match vq.poll_used(hal) {
            Some(u) if u.token == token => Some(Ok(u)),
            _ => None,
        }
    })
    .await?
}

/// The three bus addresses a transport programs for a queue
/// (`queue_desc`, `queue_driver`/avail, `queue_device`/used; VIRTIO 1.2
/// §4.1.4.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueAddrs {
    /// Descriptor table (split) or descriptor ring (packed).
    pub desc: BusAddr,
    /// Available ring (split) or driver event suppression (packed).
    pub driver: BusAddr,
    /// Used ring (split) or device event suppression (packed).
    pub device: BusAddr,
}

/// The negotiated features a queue cares about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueOptions {
    /// `VIRTIO_RING_F_EVENT_IDX`: suppress through `used_event`/
    /// `avail_event` (split) or `VRING_PACKED_EVENT_FLAG_DESC` (packed).
    pub event_idx: bool,
    /// `VIRTIO_RING_F_INDIRECT_DESC`: chains of more than one segment go
    /// through an indirect table when the queue has a pool.
    pub indirect: bool,
    /// `VIRTIO_F_ORDER_PLATFORM`: use full barriers (`weak_barriers = false`).
    pub order_platform: bool,
    /// `VIRTIO_F_NOTIFICATION_DATA`: notify with a 32-bit `(next << 16) |
    /// index` instead of a 16-bit index.
    pub notification_data: bool,
    /// `VIRTIO_F_RING_PACKED`: the ring is packed. A [`split::SplitQueue`]
    /// refuses these options and a [`packed::PackedQueue`] requires them,
    /// so a queue of the wrong layout cannot be built for the negotiation.
    pub packed: bool,
    /// The caller wants interrupts for this queue (`callback != NULL`); a
    /// polled queue starts with interrupts suppressed.
    pub interrupts: bool,
}

impl QueueOptions {
    /// From the negotiated feature set, with interrupts wanted.
    #[must_use]
    pub const fn from_features(f: Features) -> Self {
        Self {
            event_idx: f.contains(Features::RING_EVENT_IDX),
            indirect: f.contains(Features::RING_INDIRECT_DESC),
            order_platform: f.contains(Features::ORDER_PLATFORM),
            notification_data: f.contains(Features::NOTIFICATION_DATA),
            packed: f.contains(Features::RING_PACKED),
            interrupts: true,
        }
    }
    /// The same options for a queue the caller will poll.
    #[must_use]
    pub const fn polled(self) -> Self {
        Self {
            interrupts: false,
            ..self
        }
    }
}

/// How a notification is stored (`vp_notify()`, `vp_notify_with_data()`,
/// `vm_notify()`, `vm_notify_with_data()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NotifyMode {
    /// One 16-bit store of the queue index (PCI: `iowrite16(vq->index)`).
    Index16,
    /// One 32-bit store of the queue index (virtio-mmio: `writel(vq->index)`;
    /// the register is 32 bits wide and QEMU rejects narrower accesses).
    Index32,
    /// One 32-bit store of `vring_notification_data()`
    /// (`VIRTIO_F_NOTIFICATION_DATA`).
    Data32,
}

/// The register a queue is kicked through: the transport's notify
/// location for this queue (`vq->priv` in Linux, `vp_notify()`).
#[derive(Debug, Clone, Copy)]
pub struct NotifyReg<M> {
    mmio: M,
    offset: usize,
    index: u16,
    mode: NotifyMode,
}

/// How a transport publishes a notification. PCI and MMIO use a
/// single register store. A message transport can instead consume
/// [`Virtqueue::kick_prepare`] and submit the notification on its worker.
pub trait NotifyTarget {
    /// Publish the selected notification format.
    fn publish(&self, offset: usize, mode: NotifyMode, index: u16, data: u32);
}

impl<M: Mmio> NotifyTarget for M {
    #[inline(always)]
    fn publish(&self, offset: usize, mode: NotifyMode, index: u16, data: u32) {
        match mode {
            NotifyMode::Index16 => self.write16(offset, index),
            NotifyMode::Index32 => self.write32(offset, u32::from(index)),
            NotifyMode::Data32 => self.write32(offset, data),
        }
    }
}

impl<M: NotifyTarget> NotifyReg<M> {
    /// Queue `index` is notified by a store at `offset` into `mmio`: a
    /// 16-bit index store, or a 32-bit data store with `with_data` (the PCI
    /// transports).
    #[must_use]
    pub const fn new(mmio: M, offset: usize, index: u16, with_data: bool) -> Self {
        Self::with_mode(
            mmio,
            offset,
            index,
            if with_data {
                NotifyMode::Data32
            } else {
                NotifyMode::Index16
            },
        )
    }
    /// Queue `index` is notified by a store of `mode` at `offset` into
    /// `mmio`.
    #[must_use]
    pub const fn with_mode(mmio: M, offset: usize, index: u16, mode: NotifyMode) -> Self {
        Self {
            mmio,
            offset,
            index,
            mode,
        }
    }
    /// The queue index.
    #[inline(always)]
    #[must_use]
    pub const fn index(&self) -> u16 {
        self.index
    }
    /// The byte offset of the notify register.
    #[inline(always)]
    #[must_use]
    pub const fn offset(&self) -> usize {
        self.offset
    }
    /// How the store is made.
    #[inline(always)]
    #[must_use]
    pub const fn mode(&self) -> NotifyMode {
        self.mode
    }
    /// Notify: one store of the queue index (`vp_notify()` / `vm_notify()`),
    /// or one 32-bit store of `data` with `VIRTIO_F_NOTIFICATION_DATA`
    /// (`vp_notify_with_data()`).
    #[inline(always)]
    pub fn notify(&self, data: u32) {
        self.mmio.publish(self.offset, self.mode, self.index, data);
    }
    /// The register region.
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
}

/// `vring_need_event()`: having moved an index from `old` to `new_idx`,
/// does the other side's `event_idx` fall in the range just covered?
/// `(u16)(new_idx - event_idx - 1) < (u16)(new_idx - old)`.
#[inline(always)]
#[must_use]
pub const fn need_event(event_idx: u16, new_idx: u16, old: u16) -> bool {
    new_idx.wrapping_sub(event_idx).wrapping_sub(1) < new_idx.wrapping_sub(old)
}

/// `vring_notification_data()`: `(next << 16) | index`, where `next` is the
/// next available index (split) or the next available index with the wrap
/// counter in bit 15 (packed).
#[inline(always)]
#[must_use]
pub const fn notification_data(next: u16, index: u16) -> u32 {
    (next as u32) << 16 | index as u32
}

/// The barrier a queue issues for Linux `virtio_wmb()`/`virtio_rmb()`/
/// `virtio_mb()`: the weak DMA barrier normally, a full one with
/// `VIRTIO_F_ORDER_PLATFORM`.
#[inline(always)]
pub(crate) fn fence<B: Barrier + ?Sized>(hal: &B, weak: bool, f: Fence) {
    hal.fence(if weak { f } else { Fence::Full });
}

/// One virtqueue, either layout. `T` is the caller's token type, handed
/// back by [`poll_used`](Self::poll_used) when the device is done with a
/// chain (Linux's `void *data`).
pub trait Virtqueue<T: Copy> {
    /// The queue index on the device.
    fn index(&self) -> u16;
    /// Ring size in descriptors (`virtqueue_get_vring_size()`).
    fn size(&self) -> u16;
    /// Descriptors not in flight (`vq->num_free`).
    fn free(&self) -> u16;
    /// The addresses to program into the transport.
    fn addrs(&self) -> QueueAddrs;
    /// Is the queue broken (a device fault stopped it)?
    fn fault(&self) -> Option<BadRing>;

    /// Make a chain available: `out` buffers the device reads, then `inp`
    /// buffers it writes (`virtqueue_add_sgs()`). Publishes the available
    /// index (fence first) but does not notify: follow with
    /// [`kick`](Self::kick) once per batch.
    fn add<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        out: &[Segment],
        inp: &[Segment],
        token: T,
    ) -> Result<Slot, AddError>;

    /// Does the device want to be told about what [`add`](Self::add)
    /// published since the last kick (`virtqueue_kick_prepare()`)? Issues
    /// the full barrier Linux does before reading the device's event
    /// suppression.
    fn kick_prepare<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool;
    /// Store to the notify register (`virtqueue_notify()`).
    fn notify(&self);
    /// `kick_prepare` then `notify` (`virtqueue_kick()`). Returns whether
    /// the device was notified.
    #[inline]
    fn kick<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        if self.kick_prepare(hal) {
            self.notify();
            true
        } else {
            false
        }
    }

    /// Is a used chain waiting (`more_used()`)? One load and a compare.
    fn has_used(&self) -> bool;
    /// Take the next used chain (`virtqueue_get_buf()`): fences after the
    /// check, reads the used element, frees its descriptors, and with
    /// `EVENT_IDX` and interrupts enabled publishes `used_event`. `None`
    /// when nothing is used or the queue is broken.
    fn poll_used<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Used<T>>;

    /// Ask the device not to interrupt (`virtqueue_disable_cb()`). A hint.
    fn disable_callbacks(&mut self);
    /// Re-enable interrupts and return an opaque position to pass to
    /// [`poll`](Self::poll) (`virtqueue_enable_cb_prepare()`).
    fn enable_callbacks_prepare(&mut self) -> u16;
    /// Have used chains appeared since `opaque` (`virtqueue_poll()`)?
    /// Issues the full barrier Linux does first.
    fn poll<B: Barrier + ?Sized>(&self, hal: &B, opaque: u16) -> bool;
    /// `enable_callbacks_prepare` + `poll` (`virtqueue_enable_cb()`):
    /// `true` if interrupts are on and nothing is pending; `false` means
    /// "there is more to do, poll again before sleeping".
    #[inline]
    fn enable_callbacks<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        let o = self.enable_callbacks_prepare();
        !self.poll(hal, o)
    }
    /// Re-enable interrupts only after about three quarters of the
    /// in-flight chains are used (`virtqueue_enable_cb_delayed()`); same
    /// return as [`enable_callbacks`](Self::enable_callbacks).
    fn enable_callbacks_delayed<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool;
    /// The caller's interrupt handler arrived for this queue
    /// (`vring_interrupt()`): remembers that the device has fired (so a
    /// following `disable_callbacks` need not write) and reports whether
    /// anything is used.
    fn on_interrupt(&mut self) -> bool;

    /// Back to the initial state after a device or queue reset
    /// (`virtqueue_reset()`): zero the ring memory, drop every token.
    fn reset(&mut self);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn need_event_is_the_header_expression() {
        // Linux's own comment: "if we have just incremented index from old
        // to new_idx, should we trigger an event?" The event index must be
        // in [old, new_idx).
        assert!(need_event(5, 6, 5));
        assert!(need_event(5, 10, 3));
        assert!(!need_event(5, 5, 3));
        assert!(!need_event(10, 10, 3));
        assert!(!need_event(2, 10, 3));
        // Wrap.
        assert!(need_event(0xffff, 1, 0xfffe));
        assert!(!need_event(1, 1, 0xfffe));
        assert_eq!(notification_data(0x8003, 2), 0x8003_0002);
    }

    #[test]
    fn options_from_features() {
        let f = Features::RING_EVENT_IDX | Features::ORDER_PLATFORM;
        let o = QueueOptions::from_features(f);
        assert!(
            o.event_idx
                && o.order_platform
                && !o.indirect
                && !o.notification_data
                && !o.packed
                && o.interrupts
        );
        assert!(QueueOptions::from_features(Features::RING_PACKED).packed);
        assert!(!o.polled().interrupts);
    }
}
