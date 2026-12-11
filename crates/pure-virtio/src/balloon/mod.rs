//! virtio-balloon (VIRTIO 1.2 §5.5; Linux `drivers/virtio/virtio_balloon.c`):
//! the inflate and deflate queues carrying page frame arrays
//! (`fill_balloon()`, `leak_balloon()`, `tell_host()`), the `num_pages`
//! target and `actual` (`towards_target()`, `update_balloon_size()`), the
//! statistics queue (`init_vqs()`'s priming, `stats_handle_request()`).
//! Free page hinting and reporting are not implemented.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | config offsets, `virtio_balloon_stat`, PFN arrays, `pages_per_page`, `towards_target` |
//! | here | [`BalloonDevice`], [`tell_host`], [`stats`] |
//!
//! The pages themselves are the caller's (Linux's `balloon_page_alloc()`
//! and the compaction hooks): the driver sees bus addresses, turns them into
//! balloon PFNs and tells the device. `num_pages` here is the count of
//! balloon (4 KiB) pages the device has been told about.

pub mod wire;

use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, Segment, flags};

use crate::balloon::wire::{PFN_SHIFT, config, encode_pfns, towards_target};
use crate::ctrl::{Controller, Timeouts};
use crate::error::{Error, Invalid, Wait};
use crate::features::Features;
use crate::pci::{Kind, Transport};
use crate::ring::{AddError, Virtqueue};

flags! {
    /// `VIRTIO_BALLOON_F_*` as a set.
    pub struct BalloonFeatures(u64) {
        /// Tell the host before reusing a deflated page.
        MUST_TELL_HOST = 0, "VIRTIO_BALLOON_F_MUST_TELL_HOST";
        /// Statistics queue.
        STATS_VQ = 1, "VIRTIO_BALLOON_F_STATS_VQ";
        /// Deflate on OOM.
        DEFLATE_ON_OOM = 2, "VIRTIO_BALLOON_F_DEFLATE_ON_OOM";
        /// Free page hinting queue.
        FREE_PAGE_HINT = 3, "VIRTIO_BALLOON_F_FREE_PAGE_HINT";
        /// Page poisoning value in the configuration.
        PAGE_POISON = 4, "VIRTIO_BALLOON_F_PAGE_POISON";
        /// Free page reporting queue.
        REPORTING = 5, "VIRTIO_BALLOON_F_REPORTING";
    }
}

impl From<BalloonFeatures> for Features {
    fn from(f: BalloonFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for BalloonFeatures {
    fn from(f: Features) -> Self {
        BalloonFeatures(f.device().0)
    }
}

impl BalloonFeatures {
    /// `features[]` of `virtio_balloon.c`.
    pub const LINUX: Self = Self(
        Self::MUST_TELL_HOST.0
            | Self::STATS_VQ.0
            | Self::DEFLATE_ON_OOM.0
            | Self::FREE_PAGE_HINT.0
            | Self::PAGE_POISON.0
            | Self::REPORTING.0,
    );
    /// What this crate implements: inflate/deflate policy bits and the
    /// statistics queue.
    pub const SUPPORTED: Self =
        Self(Self::MUST_TELL_HOST.0 | Self::STATS_VQ.0 | Self::DEFLATE_ON_OOM.0);
}

/// The features to ask for.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    BalloonFeatures::SUPPORTED.into()
}

/// The inflate queue (`VIRTIO_BALLOON_VQ_INFLATE`).
pub const INFLATE_QUEUE: u16 = 0;
/// The deflate queue (`VIRTIO_BALLOON_VQ_DEFLATE`).
pub const DEFLATE_QUEUE: u16 = 1;
/// The statistics queue (`VIRTIO_BALLOON_VQ_STATS`), with `STATS_VQ`.
pub const STATS_QUEUE: u16 = 2;

/// The pure state of a virtio-balloon after `virtballoon_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BalloonDevice {
    features: BalloonFeatures,
    page_shift: u32,
    num_pages: u32,
}

impl BalloonDevice {
    /// Attach for a guest with `2^page_shift`-byte pages (`PAGE_SHIFT`,
    /// at least 12). Nothing is read: the balloon's configuration is a
    /// moving target, read on demand ([`target`](Self::target)).
    pub fn probe<X: Transport>(ctrl: &Controller<X>, page_shift: u32) -> Result<Self, Error> {
        if !(PFN_SHIFT..=30).contains(&page_shift) {
            return Err(Invalid::Length(page_shift).into());
        }
        Ok(Self {
            features: BalloonFeatures::from(ctrl.features()),
            page_shift,
            num_pages: 0,
        })
    }
    /// The negotiated device-type features.
    #[must_use]
    pub const fn features(&self) -> BalloonFeatures {
        self.features
    }
    /// The guest page shift.
    #[must_use]
    pub const fn page_shift(&self) -> u32 {
        self.page_shift
    }
    /// `vb->num_pages`: balloon pages told to the device.
    #[must_use]
    pub const fn num_pages(&self) -> u32 {
        self.num_pages
    }
    /// The statistics queue, with `STATS_VQ`.
    #[must_use]
    pub const fn stats_queue(&self) -> Option<u16> {
        if self.features.contains(BalloonFeatures::STATS_VQ) {
            Some(STATS_QUEUE)
        } else {
            None
        }
    }
    /// Virtqueues this driver sets up: inflate, deflate, and stats with
    /// `STATS_VQ` (`init_vqs()`; the hinting and reporting queues follow
    /// those on a device that has them and are left alone).
    #[must_use]
    pub const fn num_queues(&self) -> u16 {
        if self.stats_queue().is_some() { 3 } else { 2 }
    }
    /// `virtio_balloon_config.num_pages`: what the host wants.
    pub fn target<X: Transport>(&self, ctrl: &Controller<X>) -> Result<u32, Error> {
        ctrl.read_config(|x| x.config_read32(config::NUM_PAGES))
    }
    /// `towards_target()`: balloon pages to add (positive) or remove
    /// (negative), the target rounded up to a guest page.
    pub fn towards_target<X: Transport>(&self, ctrl: &Controller<X>) -> Result<i64, Error> {
        Ok(towards_target(
            self.target(ctrl)?,
            self.num_pages,
            self.page_shift,
        ))
    }
    /// `update_balloon_size()`: write `actual = num_pages`.
    pub fn update_actual<X: Transport>(&self, ctrl: &Controller<X>) {
        ctrl.transport()
            .config_write32(config::ACTUAL, self.num_pages);
    }
    /// `actual` as the device has it.
    pub fn actual<X: Transport>(&self, ctrl: &Controller<X>) -> Result<u32, Error> {
        ctrl.read_config(|x| x.config_read32(config::ACTUAL))
    }
    /// `fill_balloon()`'s accounting after a successful `tell_host` on the
    /// inflate queue of `n` PFNs.
    pub fn inflated(&mut self, n: u32) {
        self.num_pages = self.num_pages.saturating_add(n);
    }
    /// `leak_balloon()`'s accounting after a successful `tell_host` on the
    /// deflate queue of `n` PFNs ("We can't release more pages than
    /// taken").
    pub fn deflated(&mut self, n: u32) {
        self.num_pages = self.num_pages.saturating_sub(n);
    }
    /// `fill_balloon()`: tell the device `pfns` on the inflate queue and
    /// count them.
    pub async fn inflate<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        &mut self,
        hal: &H,
        vq: &mut Q,
        buf: &mut D,
        pfns: &[u32],
        token: T,
        timeouts: &Timeouts,
    ) -> Result<(), Error> {
        tell_host(hal, vq, buf, pfns, token, timeouts).await?;
        self.inflated(pfns.len() as u32);
        Ok(())
    }
    /// `leak_balloon()`: tell the device `pfns` on the deflate queue and
    /// uncount them. With `MUST_TELL_HOST` the pages may be reused only
    /// after this returns.
    pub async fn deflate<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        &mut self,
        hal: &H,
        vq: &mut Q,
        buf: &mut D,
        pfns: &[u32],
        token: T,
        timeouts: &Timeouts,
    ) -> Result<(), Error> {
        tell_host(hal, vq, buf, pfns, token, timeouts).await?;
        self.deflated(pfns.len() as u32);
        Ok(())
    }
}

/// Bytes the PFN buffer of [`tell_host`] needs for a full array
/// (`sizeof(vb->pfns)`).
pub const PFN_BUF_LEN: usize = wire::ARRAY_PFNS_MAX * 4;

/// `tell_host()`: encode `pfns` at the start of `buf` (the driver's
/// `vb->pfns[]`, a buffer of its own), add them as one out-buffer, kick, and
/// wait for the device to take them (bounded by `Timeouts::request`; Linux
/// waits unbounded on `vb->acked`). The queue must carry nothing else.
pub async fn tell_host<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
    hal: &H,
    vq: &mut Q,
    buf: &mut D,
    pfns: &[u32],
    token: T,
    timeouts: &Timeouts,
) -> Result<(), Error> {
    let need = pfns.len() * 4;
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        }
        .into());
    }
    let mut bytes = [0u8; PFN_BUF_LEN];
    let n = encode_pfns(pfns, &mut bytes)?;
    buf.write_bytes(0, &bytes[..n]);
    buf.sync_for_device(0, n);
    let seg = Segment::new(buf.bus_addr(), n as u32);
    match vq.add(hal, &[seg], &[], token) {
        Ok(_) => {}
        Err(AddError::Full { .. }) => return Err(Error::QueueUnavailable { index: vq.index() }),
        Err(AddError::Invalid(i)) => return Err(i.into()),
        Err(AddError::Broken(f)) => return Err(f.into()),
    }
    vq.kick(hal);
    let r = wait_for(hal, timeouts.request, timeouts.request_poll, || {
        if let Some(f) = vq.fault() {
            return Some(Err(Error::QueueBroken(f)));
        }
        match vq.poll_used(hal) {
            Some(u) if u.token == token => Some(Ok(())),
            _ => None,
        }
    })
    .await;
    match r {
        Ok(Ok(())) => Ok(()),
        Ok(Err(e)) => Err(e),
        Err(t) => Err(Error::timed_out(Wait::Request, t)),
    }
}

/// The statistics queue: "the driver initializes the virtqueue with a
/// single buffer. From that point forward, all conversations consist of a
/// hypervisor request (the buffer is used) which directs us to refill the
/// virtqueue with a fresh stats buffer" (`stats_request()`).
pub mod stats {
    use pure_hw::{DmaBuffer, Hal, Segment};

    use crate::balloon::wire::{STAT_LEN, Stat, encode_stats};
    use crate::error::Invalid;
    use crate::ring::{AddError, Slot, Virtqueue};

    /// Bytes a buffer for every defined statistic needs.
    pub const LEN: usize = super::wire::S_NR as usize * STAT_LEN;

    /// Encode `stats` at `offset` into `buf`, sync, and add them as one
    /// out-buffer (`init_vqs()` priming and `stats_handle_request()`
    /// refilling alike). The caller kicks.
    pub fn post<H: Hal, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
        vq: &mut Q,
        hal: &H,
        buf: &mut D,
        offset: usize,
        stats: &[Stat],
        token: T,
    ) -> Result<Slot, AddError> {
        if stats.is_empty() {
            return Err(Invalid::EmptyChain.into());
        }
        let need = stats.len() * STAT_LEN;
        if buf.len() < offset + need {
            return Err(Invalid::BufferTooSmall {
                need: offset + need,
                have: buf.len(),
            }
            .into());
        }
        let mut bytes = [0u8; LEN];
        if need > LEN {
            return Err(Invalid::Length(stats.len() as u32).into());
        }
        encode_stats(stats, &mut bytes[..need])?;
        buf.write_bytes(offset, &bytes[..need]);
        buf.sync_for_device(offset, need);
        vq.add(
            hal,
            &[Segment::new(buf.bus_addr_at(offset), need as u32)],
            &[],
            token,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accounting_and_tables() {
        let mut d = BalloonDevice {
            features: BalloonFeatures::STATS_VQ,
            page_shift: 12,
            num_pages: 0,
        };
        d.inflated(16);
        d.deflated(4);
        assert_eq!(d.num_pages(), 12);
        d.deflated(100);
        assert_eq!(d.num_pages(), 0, "cannot release more than taken");
        assert_eq!(d.stats_queue(), Some(2));
        assert_eq!(d.num_queues(), 3);
        let n = BalloonDevice {
            features: BalloonFeatures::NONE,
            page_shift: 16,
            num_pages: 0,
        };
        assert_eq!(n.stats_queue(), None);
        assert_eq!(n.num_queues(), 2);
        assert!(BalloonFeatures::LINUX.contains(BalloonFeatures::REPORTING));
        assert!(!BalloonFeatures::SUPPORTED.contains(BalloonFeatures::REPORTING));
        assert_eq!(wanted(Kind::Modern), Features(BalloonFeatures::SUPPORTED.0));
        assert_eq!(stats::LEN, 160);
    }
}
