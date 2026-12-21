//! Bounded ancillary SCSI commands on a caller-selected queue. The
//! data path keeps its usual split issue/completion API. These methods
//! borrow one queue across a control operation and claim a regular SCSI
//! tag per command, leaving completions for other tags available.
//!
//! [`Slot`] retains the DMA allocation. If a wait times out or the caller
//! drops a future, inspect [`Slot::pending`] and finish the command or
//! use [`Controller::abort_task`] and the regular error handler. Keep the
//! queue and DMA live through recovery. Then call [`Slot::retire`] with
//! the same queue before allowing that tag to be reused. A vanished
//! controller requires external DMA isolation before reclamation.

use crate::{
    Completion, Controller, Error, Fault, HwQueue, Invalid, IssueError, LinkState, Queue, Quirks,
    Result, State, Tag, TransferList, Wait,
    wire::{
        upiu::{self, wlun},
        utrd::{self, PrdtError},
    },
};
use hw::{Barrier, Bound, BusAddr, DmaBuffer, DmaBytes, Hal, Mmio, Segment, wait};
use scsi::{Command, Direction, Lun, Sense, SenseKey};

mod disk;
mod secure;
mod transfer;
pub use disk::Disk;
pub use secure::Regions;
pub use transfer::{Data, Transfer};

/// Legacy lists and individual MCQ hardware queues can run SCSI commands.
/// Use a data-capable queue with at least one tag beyond the reserved tag.
pub trait ScsiQueue: Queue {
    /// Number of PRDT entries per command, and 64-bit DMA support.
    fn limits(&self) -> (u16, bool);
    /// Copy and decode the autosense bytes before the tag can be reused.
    fn autosense(&self, tag: Tag) -> Option<Sense>;
    /// Submit a command using an already reserved data tag.
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &Command,
        payload: &[Segment],
    ) -> core::result::Result<(), IssueError>;
}

macro_rules! queue {
    ($name:ident) => {
        impl<M: Mmio, D: DmaBuffer> ScsiQueue for $name<M, D> {
            fn limits(&self) -> (u16, bool) {
                (self.config().prdt_entries, self.config().s64)
            }
            fn autosense(&self, tag: Tag) -> Option<Sense> {
                let (b, len) = self.sense(tag);
                Sense::normalize(&b[..len])
            }
            fn submit<B: Barrier + ?Sized>(
                &mut self,
                b: &B,
                tag: Tag,
                lun: u8,
                cmd: &Command,
                payload: &[Segment],
            ) -> core::result::Result<(), IssueError> {
                self.issue(b, tag, lun, cmd, false, payload)
            }
        }
    };
}
queue!(TransferList);
queue!(HwQueue);

/// UFS device power conditions sent to the device well-known LU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Power {
    /// Fully active.
    Active = 1,
    /// Device sleep.
    Sleep = 2,
    /// Power down before deasserting the appropriate supplies.
    PowerDown = 3,
    /// Deep sleep on devices supporting this condition. Requires a
    /// device reset on resume.
    DeepSleep = 4,
}

/// A completed command, including failed commands that supplied sense.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Raw UFS response including the exception-event flag.
    pub completion: Completion,
    /// Decoded sense, if available.
    pub sense: Option<Sense>,
}

impl Report {
    fn check(self, quirks: Quirks, lun: u8, tag: Tag, bytes: u32) -> Result<u32> {
        let c = self.completion;
        let h = c.header;
        if c.ocs & utrd::ocs::MASK != utrd::ocs::SUCCESS
            && !(quirks.contains(Quirks::BROKEN_OCS_FATAL_ERROR)
                && (h.status != 0 || h.response != 0))
        {
            return Err(Fault::Ocs { ocs: c.ocs }.into());
        }
        if c.tag != tag
            || h.task_tag != tag.0
            || h.lun != lun
            || h.transaction_code != upiu::trans::RESPONSE
            || h.response != 0
        {
            return Err(Fault::ServiceResponse.into());
        }
        if !c.outcome(quirks).is_good() {
            let (key, asc, ascq) = self
                .sense
                .map_or((0xff, 0xff, 0xff), |s| (s.sense_key.raw(), s.asc, s.ascq));
            return Err(Fault::Scsi {
                status: h.status,
                key,
                asc,
                ascq,
            }
            .into());
        }
        if h.flags & upiu::flags::OVERFLOW != 0 || c.residual > bytes {
            return Err(Fault::ServiceResponse.into());
        }
        Ok(bytes - c.residual)
    }
    fn reset_attention(self) -> bool {
        self.completion.header.status == scsi::Status::CheckCondition.raw()
            && self
                .sense
                .is_some_and(|s| s.sense_key == SenseKey::UnitAttention && s.asc == 0x29)
    }
}

// Largest legacy RPMB batch is 255 frames. Exynos splits at 4096 bytes.
const MAX_SEGMENTS: usize = 32;

fn chunk_size(quirks: Quirks) -> u32 {
    if quirks.contains(Quirks::EXYNOS) {
        crate::exynos::fmp::DATA_UNIT
    } else {
        utrd::PRDT_DATA_BYTE_COUNT_MAX
    }
}

fn segments(
    quirks: Quirks,
    (entries, s64): (u16, bool),
    base: BusAddr,
    bytes: u32,
    out: &mut [Segment; MAX_SEGMENTS],
) -> core::result::Result<usize, IssueError> {
    let chunk = chunk_size(quirks);
    let n = bytes.div_ceil(chunk) as usize;
    if n > usize::from(entries) || n > out.len() {
        return Err(IssueError::TooManySegments);
    }
    let mut remaining = bytes;
    for s in &mut out[..n] {
        let len = remaining.min(chunk);
        let addr = base
            .0
            .checked_add(u64::from(bytes - remaining))
            .ok_or(IssueError::Segment(PrdtError::Overflow(base.0)))?;
        utrd::prdt_entry(BusAddr(addr), len, s64).map_err(IssueError::Segment)?;
        *s = Segment::new(BusAddr(addr), len);
        remaining -= len;
    }
    Ok(n)
}

/// Exclusive DMA staging for synchronous maintenance. Unlike a
/// [`crate::DevCmdSlot`], this uses the SCSI command data path.
pub struct Slot<D> {
    buffer: D,
    pending: Option<Tag>,
    last: Option<Report>,
    confirmed: usize,
}

impl<D: DmaBuffer> Slot<D> {
    /// Retain a caller-owned DMA allocation. Its required length depends
    /// on the command and is checked before writing the first descriptor.
    pub const fn new(buffer: D) -> Self {
        Self {
            buffer,
            pending: None,
            last: None,
            confirmed: 0,
        }
    }
    /// An issued command awaiting completion or recovery.
    #[must_use]
    pub const fn pending(&self) -> Option<Tag> {
        self.pending
    }
    /// The most recent consumed completion. A timeout has none.
    #[must_use]
    pub const fn last(&self) -> Option<Report> {
        self.last
    }
    /// After outside completion, abort or reset, acknowledge that this
    /// queue no longer references the staging area. Use the issuing
    /// queue and do not reuse the tag before calling this method.
    pub fn retire(&mut self, q: &impl Queue) -> Result<()> {
        if let Some(tag) = self.pending {
            if !q.tags().contains(&u16::from(tag.0)) || q.outstanding().contains(tag) {
                return Err(IssueError::TagBusy.into());
            }
            self.pending = None;
        }
        Ok(())
    }
    /// Recover storage after the final transfer or successful recovery.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.pending.is_some() {
            Err(self)
        } else {
            Ok(self.buffer)
        }
    }

    fn check(&self, c: &Controller<impl Mmio, impl Sized>, need: usize) -> Result<()> {
        if self.pending.is_some() {
            return Err(IssueError::TagBusy.into());
        }
        if c.state() != State::Operational || c.link() != LinkState::Active {
            return Err(Invalid::LinkState.into());
        }
        if self.buffer.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: self.buffer.len(),
            }
            .into());
        }
        if c.hcs_gone() {
            return Err(Error::Gone);
        }
        Ok(())
    }
    fn start<M: Mmio, P, Q: ScsiQueue, B: Barrier + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &B,
        q: &mut Q,
        lun: u8,
        cmd: &Command,
    ) -> Result<Tag> {
        let len = cmd.data_len as usize;
        self.check(c, len)?;
        let mut payload = [Segment::default(); MAX_SEGMENTS];
        let n = segments(
            c.quirks(),
            q.limits(),
            self.buffer.bus_addr(),
            cmd.data_len,
            &mut payload,
        )?;
        let tag = q.reserve().ok_or(Fault::Busy)?;
        if len > 0 {
            self.buffer.sync_for_device(0, len);
        }
        if let Err(e) = q.submit(h, tag, lun, cmd, &payload[..n]) {
            q.release(tag);
            return Err(if c.hcs_gone() { Error::Gone } else { e.into() });
        }
        self.pending = Some(tag);
        self.last = None;
        Ok(tag)
    }
    async fn run<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        lun: u8,
        cmd: Command,
        attention_retries: u8,
    ) -> Result<u32> {
        let bound = Bound::new(c.timeouts().io, c.timeouts().query.poll);
        let mut left = attention_retries;
        loop {
            let tag = self.start(c, h, q, lun, &cmd)?;
            let label = Wait::Service {
                opcode: cmd.cdb.opcode(),
                tag: tag.0,
            };
            let done = wait::until(h, label, bound, || {
                if c.hcs_gone() {
                    return Some(Err(Error::Gone));
                }
                q.take(h, tag).map(Ok)
            })
            .await??;
            self.pending = None;
            if cmd.direction == Direction::In && cmd.data_len > 0 {
                self.buffer.sync_for_cpu(0, cmd.data_len as usize);
            }
            let report = Report {
                completion: done,
                sense: if done.header.status == scsi::Status::CheckCondition.raw() {
                    q.autosense(tag)
                } else {
                    None
                },
            };
            self.last = Some(report);
            let result = report.check(c.quirks(), lun, tag, cmd.data_len);
            if left > 0
                && matches!(result, Err(Error::Device(Fault::Scsi { .. })))
                && report.reset_attention()
            {
                left -= 1;
                continue;
            }
            return result;
        }
    }

    /// REPORT LUNS through the report-luns W-LUN. The output uses SCSI
    /// addressing. Normal LUs have values below 128. The caller can
    /// distinguish a short transfer from a larger-than-expected directory.
    pub async fn report_luns<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        entries: &mut [Lun],
    ) -> Result<usize> {
        let count = entries.len().clamp(1, 256);
        let alloc = 8 + count * 8;
        let received = self
            .run(
                c,
                h,
                q,
                wlun::REPORT_LUNS,
                Command::report_luns(alloc as u32),
                0,
            )
            .await?;
        scsi::lun::report(&DmaBytes(&self.buffer), received as usize, entries)
            .map_err(|e| Fault::LunReport(e).into())
    }
    /// SYNCHRONIZE CACHE for a normal logical unit.
    pub async fn flush<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        lun: u8,
    ) -> Result<()> {
        if lun & wlun::WLUN_ID != 0 {
            return Err(Invalid::Unit(lun).into());
        }
        self.run(c, h, q, lun, Command::synchronize_cache10(0, 0), 0)
            .await?;
        Ok(())
    }
    /// Linux `ufshcd_set_dev_pwr_mode`. Drain every queue and flush
    /// relevant LUs before changing device power. Keep the link active
    /// through completion. On systems using MCQ, the caller excludes
    /// concurrent work on the other queues.
    pub async fn set_power<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        mode: Power,
    ) -> Result<()> {
        if !q.outstanding().is_empty() {
            return Err(Fault::Busy.into());
        }
        let command =
            Command::start_stop_power(mode as u8).ok_or(Invalid::Unit(wlun::UFS_DEVICE))?;
        self.run(c, h, q, wlun::UFS_DEVICE, command, 2).await?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
        #[test]
        fn service_sg_covers_exact_buffer_without_aliasing(base in prop_oneof![any::<u64>(),0u64..=u64::from(u32::MAX),u64::MAX-132_000..=u64::MAX], entries in 0u16..40, size in 0u32..140_000,s64 in any::<bool>(),exynos in any::<bool>()){
            let chunk=if exynos{4096}else{262_144};
            let q=if exynos{Quirks::EXYNOS}else{Quirks::NONE};
            let mut out=[Segment::default();MAX_SEGMENTS];
            let result=segments(q,(entries,s64),BusAddr(base),size,&mut out);
            let n=size.div_ceil(chunk) as usize;
            let end=u128::from(base)+u128::from(size);
            let ok=size==0 || (base%4==0 && size%4==0 && end<=1u128<<if s64{64}else{32} && n<=32.min(entries as usize));
            prop_assert_eq!(result.is_ok(),ok);
            if let Ok(used)=result{
                prop_assert_eq!(used,n);
                let mut cursor=u128::from(base);
                for entry in &out[..n]{
                    prop_assert_eq!(u128::from(entry.addr.0),cursor);
                    prop_assert!((1..=chunk).contains(&entry.len));
                    cursor+=u128::from(entry.len);
                }
                prop_assert_eq!(cursor,end);
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn service_reply_belongs_to_command() {
    let expected = Tag(kani::any());
    let lun: u8 = kani::any();
    let n: u32 = kani::any();
    let ocs: u8 = kani::any();
    let tag = Tag(kani::any());
    let h = upiu::Header {
        transaction_code: kani::any(),
        flags: kani::any(),
        lun: kani::any(),
        task_tag: kani::any(),
        response: kani::any(),
        status: kani::any(),
        ..upiu::Header::default()
    };
    let residual: u32 = kani::any();
    let report = Report {
        completion: Completion {
            tag,
            header: h,
            ocs,
            residual,
        },
        sense: None,
    };
    let q = if kani::any() {
        Quirks::BROKEN_OCS_FATAL_ERROR
    } else {
        Quirks::NONE
    };
    let result = report.check(q, lun, expected, n);
    let good = tag == expected
        && h.task_tag == tag.0
        && h.lun == lun
        && h.transaction_code == 0x21
        && h.response == 0
        && h.status == 0
        && ocs & 0xf == 0
        && h.flags & 0x40 == 0
        && residual <= n;
    assert_eq!(result.is_ok(), good);
    if let Ok(moved) = result {
        assert_eq!(moved + residual, n);
    }
}
