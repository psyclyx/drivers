//! CQHCI data path. Hardware owns a submitted tag until TCN or queue
//! recovery. A completion and an error together enter recovery before any
//! of the possibly affected tags can be reused.

use super::{Flags, Queue, Resources, State, ice, ice_error, read, regs as r};
use crate::regs as hc;
use crate::wire::cqhci::{DIRECT, Task};
use crate::wire::{Direction, adma, cmd::opcode, ext_csd};
use crate::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio, Segment, wait};

/// One queued data request. The caller manages payload cache maintenance.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// Data slot below [`Queue::depth`].
    pub tag: u8,
    /// User area address in sectors.
    pub lba: u32,
    /// Number of 512-byte sectors.
    pub blocks: u16,
    /// Transfer direction.
    pub dir: Direction,
    /// Caller-owned DMA segments.
    pub segments: &'a [Segment],
    /// Optional priority, ordering or write semantics.
    pub flags: Flags,
    /// Caller-provisioned keyslot and first data unit.
    pub crypto: Option<ice::Context>,
}

impl<'a> Request<'a> {
    /// A plain block transfer.
    #[must_use]
    pub const fn new(
        tag: u8,
        lba: u32,
        blocks: u16,
        dir: Direction,
        segments: &'a [Segment],
    ) -> Self {
        Self {
            tag,
            lba,
            blocks,
            dir,
            segments,
            flags: Flags::NONE,
            crypto: None,
        }
    }
}

/// Acknowledged interrupt snapshot. CQTERRI identifies the failed tag
/// when either valid bit is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// SDHCI interrupt status.
    pub host: u32,
    /// CQIS status.
    pub status: u32,
    /// CQTERRI on a queue or SDHCI fault.
    pub info: u32,
    /// CQT CN notification mask.
    pub completed: u32,
    /// CQCRDCT if the direct command completed.
    pub response: Option<u32>,
}

impl Irq {
    /// Command task index, when CQTERRI.C_VALID is set.
    pub const fn command_tag(self) -> Option<u8> {
        if self.info & (1 << 15) != 0 {
            Some(((self.info >> 8) & 31) as u8)
        } else {
            None
        }
    }
    /// Data task index, when CQTERRI.D_VALID is set.
    pub const fn data_tag(self) -> Option<u8> {
        if self.info & (1 << 31) != 0 {
            Some(((self.info >> 24) & 31) as u8)
        } else {
            None
        }
    }
}

/// The interrupt context owns both register handles during queue mode.
#[derive(Debug, Clone)]
pub struct IrqHandle<M, Q> {
    host: M,
    queue: Q,
}
impl<M: Mmio, Q: Mmio> IrqHandle<M, Q> {
    /// Read and acknowledge both interrupt sources. Deliver each snapshot
    /// once, in order. Use polling instead while awaiting [`Queue::wait`].
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.host, &self.queue)
    }
}

fn take<M: Mmio, Q: Mmio>(host: &M, q: &Q) -> Result<Irq> {
    let st = host.read(hc::INT_STATUS);
    if st.is_all_ones() {
        return Err(Error::Gone);
    }
    let status = read(q, r::IS)?;
    let info = if status & r::ERRORS != 0 || st.0 & r::HOST_ERRORS != 0 {
        q.read(r::TERRI)
    } else {
        0
    };
    if st.0 & r::HOST_IRQS != 0 {
        host.write(hc::INT_STATUS, hc::IntStatus(st.0 & r::HOST_IRQS));
    }
    if status != 0 {
        q.write(r::IS, status);
    }
    let completed = if status & r::TCC != 0 {
        q.read(r::TCN)
    } else {
        0
    };
    let response = if completed & (1 << DIRECT) != 0 {
        Some(q.read(r::CRDCT))
    } else {
        None
    };
    // An all-ones TCN is legal if tags 0 through 31 completed together.
    if completed == u32::MAX || response == Some(u32::MAX) || info == u32::MAX {
        read(q, r::IS)?;
    }
    if completed != 0 {
        q.write(r::TCN, completed);
    }
    Ok(Irq {
        host: st.0,
        status,
        info,
        completed,
        response,
    })
}

/// One or more task completions. Zero tags means no work completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Retired tags, including the direct command in bit 31.
    pub tags: u32,
    /// Response for a retired direct command.
    pub response: Option<u32>,
}

impl<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> Queue<M, D, R, Q> {
    pub(super) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::QueueState.into()),
        }
    }

    fn free(&self, tag: u8) -> Result<()> {
        self.running()?;
        if tag >= 32 {
            return Err(Invalid::QueueTag(tag).into());
        }
        if self.active & (1 << tag) != 0 {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    fn publish<B: Barrier + ?Sized>(&mut self, h: &B, tag: u8, task: Task, read: bool) {
        let off = self.layout.task_offset(tag);
        let m = &mut self.parts.table;
        m.write_u32_le(off, task.control);
        m.write_u32_le(off + 4, task.argument);
        if self.layout.task() == 16 {
            m.write_u64_le(off + 8, task.crypto);
        }
        m.sync_for_device(off, self.layout.task());
        let bit = 1 << tag;
        self.active |= bit;
        if read {
            self.reads |= bit;
        }
        h.fence(Fence::DmaWrite);
        self.parts.mmio.write(r::TDBR, bit);
    }

    /// Linux `cqhci_request`. Validate the entire request before publishing
    /// the task or changing software ownership of its tag.
    #[inline]
    pub fn issue<B: Barrier + ?Sized>(&mut self, h: &B, req: &Request<'_>) -> Result<()> {
        self.free(req.tag)?;
        if req.tag >= self.depth {
            return Err(Invalid::QueueTag(req.tag).into());
        }
        if !self.parts.host.card_present() {
            return Err(Fault::NoCard.into());
        }
        let read = req.dir == Direction::Read;
        if !req.flags.without(Flags::VALID).is_empty()
            || (read && req.flags.intersects(Flags::WRITE))
        {
            return Err(Invalid::QueueFlags.into());
        }
        if !read && self.parts.host.read_only() {
            return Err(Unsupported::ReadOnly.into());
        }
        crate::card::io::rw_shape(
            &self.parts.card,
            req.dir,
            u64::from(req.lba),
            req.blocks,
            true,
        )?;
        let bytes = u32::from(req.blocks) * 512;
        if bytes > hc::MAX_REQ_SIZE {
            return Err(Invalid::BlockGeometry {
                blksz: 512,
                blocks: req.blocks,
            }
            .into());
        }
        if req.segments.len() > hc::MAX_SEGS {
            return Err(Invalid::TooManySegments {
                count: req.segments.len(),
                max: hc::MAX_SEGS,
            }
            .into());
        }
        let have = req.segments.iter().map(|s| u64::from(s.len)).sum::<u64>();
        if have != u64::from(bytes) {
            return Err(Invalid::SegmentsMismatch {
                need: u64::from(bytes),
                have,
            }
            .into());
        }
        if let Some(context) = req.crypto {
            let profile = self.profile.as_ref().ok_or(Unsupported::Crypto)?;
            self.slots
                .check_io(profile, context, bytes, u64::from(u32::MAX))
                .map_err(ice_error)?;
        }
        let task = Task::data(req.lba, req.blocks, req.dir, req.flags, req.crypto);
        let rules = adma::AdmaRules {
            no_endattr_in_nopdesc: true,
            ..self.parts.host.adma_rules()
        };
        adma::build_at(
            &mut self.parts.table,
            self.layout.data_offset(req.tag),
            self.layout.transfers(),
            self.layout.adma(),
            req.segments,
            rules,
        )?;
        self.publish(h, req.tag, task, read);
        Ok(())
    }

    /// Queue an ordered eMMC cache flush as a direct CMD6 with R1b.
    #[inline]
    pub fn flush<B: Barrier + ?Sized>(&mut self, h: &B) -> Result<()> {
        self.free(DIRECT)?;
        if !self.parts.card.cache_on {
            return Err(Unsupported::Cache.into());
        }
        let arg = ext_csd::switch_arg(
            ext_csd::CMD_SET_NORMAL,
            ext_csd::field::FLUSH_CACHE as u8,
            1,
        );
        self.publish(h, DIRECT, Task::direct(opcode::SWITCH, arg, true), false);
        Ok(())
    }

    /// Queue CMD13 after preceding data tasks.
    #[inline]
    pub fn status<B: Barrier + ?Sized>(&mut self, h: &B) -> Result<()> {
        self.free(DIRECT)?;
        let arg = u32::from(self.parts.card.rca) << 16;
        self.publish(
            h,
            DIRECT,
            Task::direct(opcode::SEND_STATUS, arg, false),
            false,
        );
        Ok(())
    }

    /// Use this in place of the legacy SDHCI handler while running.
    #[inline]
    pub fn irq_handle(&self) -> IrqHandle<M, Q>
    where
        M: Clone,
        Q: Clone,
    {
        IrqHandle {
            host: self.parts.host.regs.clone(),
            queue: self.parts.mmio.clone(),
        }
    }

    /// Apply a snapshot and retire completed tags. A queue fault freezes
    /// all outstanding tags until [`Self::recover`] returns their mask.
    #[inline]
    pub fn on_irq<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        snapshot: Result<Irq>,
    ) -> Result<Completion> {
        self.running()?;
        let result = snapshot.and_then(|irq| {
            // RETUNE, CMD CRC/end/index and DAT CRC/end. Service after
            // recovery retires affected tags and CQ mode is disabled.
            if irq.host & ((1 << 12) | (7 << 17) | (3 << 21)) != 0 {
                self.parts.host.request_retune();
            }
            if irq.host & r::HOST_ERRORS != 0
                || irq.status & r::ERRORS != 0
                || irq.completed & !self.active != 0
            {
                return Err(Fault::Queue {
                    host: irq.host,
                    status: irq.status,
                    info: irq.info,
                }
                .into());
            }
            if irq.completed & (1 << DIRECT) != 0 {
                // cqhci_finish_mrq on SDCC v5 retriggers SEND_STATUS.
                let q = &self.parts.mmio;
                let v = read(q, r::VENDOR_CFG1)?;
                q.write(r::VENDOR_CFG1, v | r::SEND_STATUS_TRIGGER);
            }
            if irq.completed & self.reads != 0 {
                h.fence(Fence::DmaRead);
            }
            self.active &= !irq.completed;
            self.reads &= !irq.completed;
            Ok(Completion {
                tags: irq.completed,
                response: irq.response,
            })
        });
        self.fail(result)
    }

    /// Poll both interrupt banks once.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, h: &B) -> Result<Completion> {
        self.running()?;
        let snapshot = take(&self.parts.host.regs, &self.parts.mmio);
        self.on_irq(h, snapshot)
    }

    /// Wait for the next completion under the task watchdog. A timeout
    /// retains every active tag and requires recovery.
    pub async fn wait<H: Hal>(&mut self, h: &H) -> Result<Completion> {
        self.running()?;
        if self.active == 0 {
            return Err(Invalid::QueueState.into());
        }
        let label = Wait::QueueTask {
            pending: self.active,
        };
        let result = crate::error::flatten(
            wait::until(h, label, self.cfg.timeouts.task, || match self.poll(h) {
                Ok(done) if done.tags == 0 => None,
                result => Some(result),
            })
            .await,
        );
        self.fail(result)
    }
}
