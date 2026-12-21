//! The legacy single-doorbell data path: the UTP Transfer Request List
//! (UFSHCI §5.3, §7.2; Linux `ufshcd_send_command()` without MCQ,
//! `ufshcd_poll()`, `__ufshcd_transfer_req_compl()`, `ufshcd_clear_cmd()`,
//! `ufshcd_utrl_clear()`).
//!
//! A [`TransferList`] is the UTRL (one 32-byte UTRD per tag, 1 KiB
//! aligned), a [`UcdPool`] with one command descriptor per tag, the tag
//! masks, and a register handle for `UTRLDBR`/`UTRLCLR`. Everything here
//! is synchronous, `#[inline]`, never waits and never formats, except
//! [`Queue::clear`] and the explicit key management operations.
//!
//! ## Completion
//!
//! The controller clears a tag's `UTRLDBR` bit when the request is done
//! and has written the OCS into the UTRD and the response UPIU into the
//! UCD. A completion scan is one `UTRLDBR` read masked with what was
//! issued (`ufshcd_poll()`), a [`Fence::DmaRead`], then per tag one OCS
//! byte and 16 bytes of response UPIU.
//!
//! ## Memory ordering
//!
//! [`issue_upiu`](TransferList::issue_upiu) publishes the UCD and the UTRD
//! with `sync_for_device`, issues [`Fence::DmaWrite`], then writes the
//! doorbell (Linux: `writel()` ordering).

mod ice;
mod kdn;
use hw::tags::{Drain, TagSet};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Fence, Mmio, Segment, Sleep, wait};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, IssueError, Unsupported, Wait};
use crate::queue::{Completion, DevCmdSlot, Queue, Tag, Tags};
use crate::quirks::Quirks;
use crate::regs::{REG_UTP_TRANSFER_REQ_DOOR_BELL, REG_UTP_TRANSFER_REQ_LIST_CLEAR};
use crate::ucd::UcdPool;
use crate::wire::upiu::{self, RequestUpiu, SENSE_LEN_OFFSET, SENSE_OFFSET, SENSE_SIZE};
use crate::wire::utrd::{DataDirection, LIST_ALIGN, OCS_OFFSET, UTRD_SIZE, ocs};

/// What a transfer list needs from its controller, from
/// [`Controller::list_config`](crate::ctrl::Controller::list_config).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ListConfig {
    /// Tags (`CAP.NUTRS + 1`, at most 32).
    pub nutrs: u8,
    /// PRDT entries per command descriptor.
    pub prdt_entries: u16,
    /// `CAP.64AS`.
    pub s64: bool,
    /// Controller quirks (`PRDT_BYTE_GRAN`, `BROKEN_REQ_LIST_CLR`,
    /// `BROKEN_OCS_FATAL_ERROR`).
    pub quirks: Quirks,
    /// Set the UTRD interrupt bit (`lrbp->intr_cmd`: true unless
    /// interrupt aggregation is in use).
    pub interrupt: bool,
}

impl ListConfig {
    /// Bytes of UTRL memory (1 KiB aligned).
    #[inline]
    #[must_use]
    pub const fn utrl_bytes(&self) -> usize {
        self.nutrs as usize * UTRD_SIZE
    }
    /// Bytes of command descriptor memory (128-byte aligned).
    #[inline]
    #[must_use]
    pub const fn ucd_bytes(&self) -> usize {
        self.nutrs as usize * crate::ucd::size_for(self.prdt_entries, self.quirks)
    }
}

/// The UTP Transfer Request List.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct TransferList<M, D> {
    mmio: M,
    utrl: D,
    ucds: UcdPool<D>,
    cfg: ListConfig,
    ice: Option<qcom_ice::Profile>,
    slots: qcom_ice::keys::Slots,
    kdn: Option<kdn::Slots>,
    /// Data-path tags handed out and not yet released (tag 0, the
    /// device-management tag, is not usable here).
    tags: TagSet<u32>,
    /// Of the reserved tags, those whose doorbell bit was written and
    /// whose completion has not been consumed.
    issued: u32,
    /// Task management uses the cached LUN while the UCD belongs to DMA.
    luns: [u8; 32],
    /// The device-management request is on tag 0.
    dev_issued: bool,
    running: bool,
}

/// `TransferList` checks shared with the MCQ queues: a 32-bit-only
/// controller cannot reach memory above 4 GiB.
pub(crate) fn check_reach<D: DmaBuffer>(buf: &D, s64: bool) -> Result<(), Error> {
    let last = buf.len().saturating_sub(1) as u64;
    let limit = if s64 { u64::MAX } else { u64::from(u32::MAX) };
    if buf.bus_addr().0.checked_add(last).is_none_or(|a| a > limit) {
        return Err(Unsupported::AddressWidth.into());
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer> TransferList<M, D> {
    /// Assemble a list over caller memory: `utrl` of
    /// [`ListConfig::utrl_bytes`] (1 KiB aligned) and `ucds` of
    /// [`ListConfig::ucd_bytes`] (128-byte aligned). Writes nothing; the
    /// controller programs `UTRLBA` in
    /// [`make_operational`](crate::ctrl::Controller::make_operational).
    pub fn new(cfg: ListConfig, mmio: M, utrl: D, ucds: D) -> Result<Self, Error> {
        if cfg.nutrs == 0 || cfg.nutrs > 32 {
            return Err(Invalid::Depth {
                depth: u32::from(cfg.nutrs),
                max: 32,
            }
            .into());
        }
        if utrl.len() < cfg.utrl_bytes() {
            return Err(Invalid::BufferTooSmall {
                need: cfg.utrl_bytes(),
                have: utrl.len(),
            }
            .into());
        }
        if !utrl.bus_addr().is_aligned(LIST_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: LIST_ALIGN }.into());
        }
        check_reach(&utrl, cfg.s64)?;
        check_reach(&ucds, cfg.s64)?;
        let ucds = UcdPool::with_quirks(
            ucds,
            u32::from(cfg.nutrs),
            cfg.prdt_entries,
            cfg.quirks,
            cfg.s64,
        )?;
        let all: TagSet<u32> = TagSet::with_count(u32::from(cfg.nutrs));
        Ok(Self {
            mmio,
            utrl,
            ucds,
            cfg,
            ice: None,
            slots: qcom_ice::keys::Slots::external(),
            kdn: None,
            tags: TagSet::with_usable(all.usable() & !1),
            issued: 0,
            luns: [0; 32],
            dev_issued: false,
            running: false,
        })
    }

    /// The configuration.
    #[inline(always)]
    #[must_use]
    pub const fn config(&self) -> &ListConfig {
        &self.cfg
    }
    /// Bus address of the UTRL (what `UTRLBA`/`UTRLBAU` take).
    #[inline]
    #[must_use]
    pub fn utrl_addr(&self) -> BusAddr {
        self.utrl.bus_addr()
    }
    /// The command descriptors.
    #[inline]
    #[must_use]
    pub fn ucds(&self) -> &UcdPool<D> {
        &self.ucds
    }
    /// Has the controller been told to run this list (`UTRLRSR`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }
    pub(crate) fn install_profile(
        &mut self,
        host: Quirks,
        ice: Option<qcom_ice::Profile>,
    ) -> Result<(), Error> {
        for flag in [Quirks::EXYNOS, Quirks::FMP_PRDT, Quirks::PRDT_BYTE_GRAN] {
            if host.contains(flag) != self.cfg.quirks.contains(flag) {
                return Err(Invalid::DescriptorMode.into());
            }
        }
        self.slots.reset();
        self.ice = ice;
        Ok(())
    }

    pub(crate) fn set_running(&mut self, on: bool) {
        if !on {
            self.slots.reset();
        }
        self.running = on;
    }
    /// Tags issued and not yet consumed, as a mask.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.issued
    }
    /// Nothing reserved?
    #[inline(always)]
    #[must_use]
    pub fn is_idle(&self) -> bool {
        self.tags.is_empty()
    }
    /// The register region.
    #[inline(always)]
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
    /// The UTRL buffer (models and tests).
    pub fn utrl(&self) -> &D {
        &self.utrl
    }
    /// The UTRL and command descriptor buffers, mutably: a benchmark's or
    /// test's stand-in for the controller writes OCS and responses
    /// through these.
    pub fn buffers_mut(&mut self) -> (&mut D, &mut UcdPool<D>) {
        (&mut self.utrl, &mut self.ucds)
    }
    /// The UTRL and command descriptor memory back (after the controller
    /// was stopped).
    pub fn into_buffers(self) -> (D, D) {
        (self.utrl, self.ucds.into_buffer())
    }

    /// Issue a SCSI command to `lun` on `tag` (`ufshcd_queuecommand()`:
    /// `ufshcd_comp_scsi_upiu()`, `ufshcd_map_sg()`, `ufshcd_send_command()`).
    /// `priority` sets `UPIU_CMD_FLAGS_CP` (Linux: `IOPRIO_CLASS_RT`).
    #[inline]
    pub fn issue<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &scsi::Command,
        priority: bool,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let dir = DataDirection::from_scsi(cmd.direction);
        let mut flags = dir.upiu_flags();
        if priority {
            flags |= upiu::flags::CP;
        }
        let u = upiu::command(lun, tag.0, flags, cmd.data_len, cmd.cdb.as_bytes());
        self.issue_upiu(b, tag, &u, &[], dir, segments)
    }

    #[inline]
    fn submission(&self, tag: Tag) -> Result<u32, IssueError> {
        if tag.0 >= self.cfg.nutrs {
            return Err(IssueError::TagOutOfRange);
        }
        let bit = 1u32 << tag.0;
        if !self.tags.is_reserved(tag.0) {
            return Err(IssueError::NotReserved);
        }
        if self.issued & bit != 0 {
            return Err(IssueError::TagBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        if self.kdn_pending().is_some() {
            return Err(IssueError::Crypto);
        }
        Ok(bit)
    }

    /// Issue a SCSI transfer through Exynos FMP. Each segment represents
    /// one 4 KiB data unit. The provider owns the keyslot and prevents
    /// eviction until every outstanding transfer using it has completed.
    /// [`Self::update_kdn`] opts into managed slot validation.
    /// Encrypted requests on other descriptor formats are rejected.
    #[inline]
    pub fn issue_kdn<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &scsi::Command,
        segments: &[Segment],
        context: crate::exynos::fmp::Context,
    ) -> Result<(), IssueError> {
        let bit = self.submission(tag)?;
        let dir = DataDirection::from_scsi(cmd.direction);
        if dir == DataDirection::None
            || self
                .kdn
                .as_ref()
                .is_some_and(|slots| !slots.allows(context.slot))
            || segments.is_empty()
            || segments.len().checked_mul(4096) != Some(cmd.data_len as usize)
        {
            return Err(IssueError::Crypto);
        }
        let u = upiu::command(
            lun,
            tag.0,
            dir.upiu_flags(),
            cmd.data_len,
            cmd.cdb.as_bytes(),
        );
        let i = u32::from(tag.0);
        let prdt = self
            .ucds
            .prepare_with_crypto(i, &u, &[], segments, Some(context))?;
        let utrd = self.ucds.utrd(i, dir, self.cfg.interrupt, prdt);
        self.luns[i as usize] = lun;
        self.issued |= bit;
        self.publish(b, tag.0, &utrd);
        Ok(())
    }

    /// Encrypted I/O through the separately attached Qualcomm ICE.
    /// The slot must be provisioned for this data unit and remain live
    /// through completion. All segments together must describe exactly
    /// the requested transfer. A rejected request never rings a doorbell.
    ///
    /// linux: `ufshcd_crypto_qti_prep_lrbp_crypto()`, `ufshcd_prepare_req_desc_hdr()`.
    #[inline]
    pub fn issue_ice<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &scsi::Command,
        segments: &[Segment],
        context: qcom_ice::Context,
    ) -> Result<(), IssueError> {
        let bit = self.submission(tag)?;
        let profile = self.ice.as_ref().ok_or(IssueError::Crypto)?;
        self.slots
            .check_io(profile, context, cmd.data_len, u64::MAX)
            .map_err(|_| IssueError::Crypto)?;
        let dir = DataDirection::from_scsi(cmd.direction);
        if dir == DataDirection::None
            || segments.iter().try_fold(0u32, |n, s| n.checked_add(s.len)) != Some(cmd.data_len)
        {
            return Err(IssueError::Crypto);
        }
        let request = upiu::command(
            lun,
            tag.0,
            dir.upiu_flags(),
            cmd.data_len,
            cmd.cdb.as_bytes(),
        );
        let i = u32::from(tag.0);
        let prdt = self.ucds.prepare(i, &request, &[], segments)?;
        let header = crate::wire::utrd::RequestHeader {
            enable_crypto: true,
            cci: context.slot,
            dunl: context.dun as u32,
            dunu: (context.dun >> 32) as u32,
            ..crate::wire::utrd::RequestHeader::for_issue(dir, self.cfg.interrupt)
        };
        let descriptor = self.ucds.with_header(i, header, prdt);
        self.luns[i as usize] = lun;
        self.issued |= bit;
        self.publish(b, tag.0, &descriptor);
        Ok(())
    }

    /// Tags whose doorbell bit the controller has cleared: one `UTRLDBR`
    /// read masked with what was issued. Does not consume them.
    #[inline(always)]
    #[must_use]
    pub fn done_mask(&self) -> u32 {
        if self.issued == 0 {
            return 0;
        }
        self.issued & !self.mmio.read(REG_UTP_TRANSFER_REQ_DOOR_BELL)
    }

    /// Is anything done? One 32-bit load and a compare.
    #[inline(always)]
    #[must_use]
    pub fn has_completions(&self) -> bool {
        self.done_mask() != 0
    }

    /// Drain completions: one `UTRLDBR` read, a fence, then each finished
    /// tag with its OCS and response header; each yielded tag is
    /// released.
    #[inline]
    pub fn completions<B: Barrier + ?Sized>(&mut self, b: &B) -> Completions<'_, M, D> {
        let done = self.done_mask();
        if done != 0 {
            b.fence(Fence::DmaRead);
        }
        Completions {
            list: self,
            done: Drain::of(done),
        }
    }

    #[inline(always)]
    fn ocs(&self, i: u32) -> u8 {
        let off = i as usize * UTRD_SIZE + OCS_OFFSET;
        self.utrl.sync_for_cpu(off, 1);
        self.utrl.read_u8(off) & ocs::MASK
    }

    #[inline(always)]
    fn read_completion(&self, i: u32) -> Completion {
        let (header, residual) = self.ucds.response(i);
        Completion {
            tag: Tag(i as u8),
            ocs: self.ocs(i),
            header,
            residual,
        }
    }

    /// The sense data of `tag`'s response (`ufshcd_copy_sense_data()`):
    /// the bytes and how many Linux would copy. Valid until the tag is
    /// issued again.
    #[must_use]
    pub fn sense(&self, tag: Tag) -> ([u8; SENSE_SIZE], usize) {
        read_sense(&self.ucds, u32::from(tag.0))
    }

    #[inline(always)]
    fn forget(&mut self, bit: u32) {
        self.issued &= !bit;
        self.tags.release_mask(bit);
    }

    /// Write UTRD `tag` and ring its doorbell bit.
    #[inline(always)]
    fn publish<B: Barrier + ?Sized>(&mut self, b: &B, tag: u8, utrd: &[u8; UTRD_SIZE]) {
        let off = tag as usize * UTRD_SIZE;
        self.utrl.write_bytes(off, utrd);
        self.utrl.sync_for_device(off, UTRD_SIZE);
        // ufshcd_send_command(): writel(1 << tag, REG_UTP_TRANSFER_REQ_DOOR_BELL).
        b.fence(Fence::DmaWrite);
        self.mmio.write(REG_UTP_TRANSFER_REQ_DOOR_BELL, 1u32 << tag);
    }
}

pub(crate) fn read_sense<D: DmaBuffer>(ucds: &UcdPool<D>, i: u32) -> ([u8; SENSE_SIZE], usize) {
    let mut h = [0u8; upiu::HEADER_SIZE];
    ucds.read_response(i, 0, &mut h);
    let dsl = u16::from_be_bytes([h[10], h[11]]);
    let mut l = [0u8; 2];
    ucds.read_response(i, SENSE_LEN_OFFSET, &mut l);
    let len = if dsl == 0 {
        0
    } else {
        usize::from(u16::from_be_bytes(l)).min(SENSE_SIZE)
    };
    let mut s = [0u8; SENSE_SIZE];
    ucds.read_response(i, SENSE_OFFSET, &mut s);
    (s, len)
}

impl<M: Mmio, D: DmaBuffer> Queue for TransferList<M, D> {
    #[inline]
    fn tags(&self) -> core::ops::Range<u16> {
        0..u16::from(self.cfg.nutrs)
    }

    #[inline(always)]
    fn dev_tag(&self) -> Tag {
        Tag(0)
    }

    #[inline(always)]
    fn reserve(&mut self) -> Option<Tag> {
        self.tags.reserve().map(Tag)
    }

    #[inline(always)]
    fn release(&mut self, tag: Tag) {
        if tag.0 != 0 && tag.0 < 32 {
            self.forget(1 << tag.0);
        }
    }

    #[inline]
    fn issue_upiu<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let bit = self.submission(tag)?;
        if self.cfg.quirks.contains(Quirks::EXYNOS) && upiu[0] != upiu::trans::COMMAND {
            return Err(IssueError::Nexus);
        }
        let i = u32::from(tag.0);
        let prdt = self.ucds.prepare(i, upiu, data, segments)?;
        let utrd = self.ucds.utrd(i, dir, self.cfg.interrupt, prdt);
        self.luns[i as usize] = upiu[2];
        self.issued |= bit;
        self.publish(b, tag.0, &utrd);
        Ok(())
    }

    #[inline]
    fn take<B: Barrier + ?Sized>(&mut self, b: &B, tag: Tag) -> Option<Completion> {
        if tag.0 >= 32 {
            return None;
        }
        let bit = 1u32 << tag.0;
        if self.done_mask() & bit == 0 {
            return None;
        }
        b.fence(Fence::DmaRead);
        let c = self.read_completion(u32::from(tag.0));
        self.forget(bit);
        Some(c)
    }

    #[inline]
    fn lun(&self, tag: Tag) -> u8 {
        self.luns.get(usize::from(tag.0)).copied().unwrap_or(0)
    }

    #[inline]
    fn outstanding(&self) -> Tags {
        Tags {
            base: 0,
            mask: u64::from(self.issued),
        }
    }

    async fn clear<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> Result<(), Error> {
        if tag.0 >= 32 {
            return Ok(());
        }
        let mask = 1u32 << tag.0;
        // ufshcd_utrl_clear(): write 0 at the slot (1 with BROKEN_REQ_LIST_CLR).
        let v = if self.cfg.quirks.contains(Quirks::BROKEN_REQ_LIST_CLR) {
            mask
        } else {
            !mask
        };
        self.mmio.write(REG_UTP_TRANSFER_REQ_LIST_CLEAR, v);
        // "wait for h/w to clear corresponding bit in door-bell. max. wait is 1 sec."
        let mmio = &self.mmio;
        let r = wait::until(
            hal,
            Wait::ClearTransfer { tag: tag.0 },
            timeouts.clear_cmd,
            || {
                let d = mmio.read(REG_UTP_TRANSFER_REQ_DOOR_BELL);
                if d == u32::MAX {
                    return Some(Err(Error::Gone));
                }
                (d & mask == 0).then_some(Ok(()))
            },
        )
        .await;
        r??;
        self.issued &= !mask;
        if tag.0 == 0 {
            self.dev_issued = false;
        }
        Ok(())
    }

    #[inline]
    fn abort_all(&mut self) -> Tags {
        let m = self.issued;
        self.forget(m);
        self.dev_issued = false;
        Tags {
            base: 0,
            mask: u64::from(m),
        }
    }

    fn submit_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
        upiu: &RequestUpiu,
        data: &[u8],
    ) -> Result<Tag, IssueError> {
        if self.dev_issued {
            return Err(IssueError::TagBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        let utrd = slot.prepare(Tag(0), upiu, data, self.cfg.interrupt)?;
        self.dev_issued = true;
        self.publish(b, 0, &utrd);
        Ok(Tag(0))
    }

    fn take_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
    ) -> Option<Completion> {
        if !self.dev_issued || self.mmio.read(REG_UTP_TRANSFER_REQ_DOOR_BELL) & 1 != 0 {
            return None;
        }
        b.fence(Fence::DmaRead);
        self.dev_issued = false;
        slot.finish(self.ocs(0))
    }
}

/// Iterator over finished tags; see [`TransferList::completions`].
pub struct Completions<'a, M, D> {
    list: &'a mut TransferList<M, D>,
    done: Drain<u32>,
}

impl<M: Mmio, D: DmaBuffer> Iterator for Completions<'_, M, D> {
    type Item = Completion;
    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let i = self.done.next()?;
        let c = self.list.read_completion(u32::from(i));
        self.list.forget(1 << i);
        Some(c)
    }
}
