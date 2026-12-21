//! Serialized eMMC partition access. Linux `mmc_blk_part_switch`,
//! `mmc_blk_part_switch_pre/post`, `mmc_route_rpmb_frames` and
//! `__mmc_blk_ioctl_cmd`. Each operation starts and ends in the user
//! area with CQHCI off. No partition creation or boot configuration.
//!
//! A lost acknowledgement can leave the selected area ambiguous. The
//! controller blocks normal card I/O while [`Controller::partition_pending`]
//! is true. After cancellation or failed restoration, quiesce DMA, power
//! cycle and re-identify before reusing the host. Raw command users must
//! enforce this guard themselves. Do not replay an ambiguous write.

use super::{Card, io, mmc, ops};
use crate::{
    Completion, Controller, Data, Error, Fault, HostCaps, Invalid, Request, Result, Unsupported,
    platform::{Host, Platform},
    wire::{
        Direction,
        cmd::{Command, RespType, opcode},
        ext_csd::{Partition, PartitionArea, field, part_config},
    },
};
use hw::{DmaBuffer, Hal, Mmio, Segment};
use rpmb::{Frame, Geometry, Phase, Plan, SIZE, Step};

/// A partition that accepts ordinary sector I/O.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    /// Read-only boot area, index 0 or 1.
    Boot(u8),
    /// Existing general-purpose area, index 0 through 3.
    General(u8),
}

/// An operation in a non-user partition. The caller maps and synchronizes
/// the payload and retains it through completion and any DMA recovery.
#[derive(Clone, Copy, Debug)]
pub struct Transfer<'a> {
    /// Selected area.
    pub area: Area,
    /// Direction of the command.
    pub direction: Direction,
    /// First 512-byte sector relative to this partition.
    pub lba: u64,
    /// Number of sectors.
    pub blocks: u16,
    /// Mapped payload segments.
    pub segments: &'a [Segment],
}

impl Card {
    /// A partition enumerated from the accessible EXT_CSD entries.
    #[must_use]
    pub fn partition(&self, area: PartitionArea, index: u8) -> Option<&Partition> {
        if !self.is_mmc() {
            return None;
        }
        self.ext_csd
            .as_ref()?
            .parts
            .iter()
            .flatten()
            .find(|p| p.area == area && p.index == index)
    }
    /// Legacy RPMB geometry when the card has a partition and the host
    /// supports CMD23. Bit 4 of WR_REL_PARAM selects the enhanced mode.
    #[must_use]
    pub fn rpmb_geometry(&self) -> Option<Geometry> {
        self.partition(PartitionArea::Rpmb, 0)?;
        let ext = self.ext_csd.as_ref()?;
        Some(Geometry::emmc(ext.rpmb_mult, ext.rel_param & (1 << 4) != 0))
    }
}

impl<M: Mmio, D: DmaBuffer, P: Host> Controller<M, D, P> {
    /// True after issuing a non-user partition selection until restoration.
    #[must_use]
    pub const fn partition_pending(&self) -> bool {
        self.partition_pending
    }
}

#[derive(Clone, Copy)]
struct Selector {
    access: u8,
    user: u8,
    timeout: u32,
}
impl Selector {
    fn new(card: &Card, part: &Partition) -> Result<Self> {
        let e = card.ext_csd.as_ref().ok_or(Unsupported::Partition)?;
        Ok(Self {
            access: Self::compose(e.part_config, part)?,
            user: e.part_config,
            timeout: e.part_time_ms,
        })
    }
    fn compose(user: u8, part: &Partition) -> Result<u8> {
        let cfg = match (part.area, part.index) {
            (PartitionArea::Boot, i @ 0..=1) => part_config::ACC_BOOT0 + i,
            (PartitionArea::GeneralPurpose, i @ 0..=3) => part_config::ACC_GP0 + i,
            (PartitionArea::Rpmb, 0) => part_config::ACC_RPMB,
            _ => return Err(Unsupported::Partition.into()),
        };
        if user & part_config::ACC_MASK != 0 || cfg != part.part_cfg {
            return Err(Invalid::PartitionState.into());
        }
        Ok(user | cfg)
    }
    async fn run<M: Mmio, D: DmaBuffer, H: Hal, P: Platform<H>, T>(
        self,
        c: &mut Controller<M, D, P>,
        h: &H,
        card: &Card,
        op: impl AsyncFnOnce(&mut Controller<M, D, P>) -> Result<T>,
    ) -> Result<T> {
        // The partition access field shares a byte with the boot settings.
        // Preserve every non-access bit. Latch before the first CMD6 so
        // cancellation cannot make the target look like the user area.
        c.partition_pending = true;
        let selection = mmc::switch(
            c,
            h,
            card,
            field::PART_CONFIG,
            self.access,
            self.timeout,
            None,
        )
        .await;
        let result = match selection {
            Ok(()) => op(c).await,
            Err(e) => Err(e),
        };
        if c.is_dead() || matches!(result, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        mmc::switch(
            c,
            h,
            card,
            field::PART_CONFIG,
            self.user,
            self.timeout,
            None,
        )
        .await?;
        c.partition_pending = false;
        result
    }
}

fn check_status(done: Completion) -> Result<Completion> {
    for response in [done.sbc_resp, Some(done.resp), done.stop_resp]
        .into_iter()
        .flatten()
    {
        let status = response.card_status();
        if status.errors() != 0 {
            return Err(Fault::CardStatus(status).into());
        }
    }
    Ok(done)
}

pub(crate) struct Prepared<'a> {
    selector: Selector,
    request: Request<'a>,
    writing: bool,
}

pub(crate) fn prepare<'a, M: Mmio, D: DmaBuffer>(
    c: &Controller<M, D, impl Host>,
    card: &Card,
    t: &Transfer<'a>,
) -> Result<Prepared<'a>> {
    c.idle_card(card)?;
    let (area, index) = match t.area {
        Area::Boot(i) => (PartitionArea::Boot, i),
        Area::General(i) => (PartitionArea::GeneralPurpose, i),
    };
    let part = card.partition(area, index).ok_or(Unsupported::Partition)?;
    let selector = Selector::new(card, part)?;
    let mut target = *card;
    target.sectors = part.size / 512;
    target.readonly |= part.force_ro || area == PartitionArea::Boot;
    let request = io::rw_request(c, &target, t.direction, t.lba, t.blocks, t.segments)?;
    if let Some(data) = request.data.as_ref() {
        c.check_data(data)?;
    }
    Ok(Prepared {
        selector,
        request,
        writing: t.direction == Direction::Write,
    })
}

impl Prepared<'_> {
    pub(crate) async fn run<M: Mmio, D: DmaBuffer, H: Hal>(
        self,
        c: &mut Controller<M, D, impl Platform<H>>,
        h: &H,
        card: &Card,
    ) -> Result<Completion> {
        self.selector
            .run(c, h, card, async |host| {
                let done = check_status(host.request(h, &self.request).await?)?;
                if self.writing {
                    io::busy_detect(host, h, card).await?;
                    mmc::flush_cache(host, h, card).await?;
                }
                Ok(done)
            })
            .await
    }
}

/// Read a boot area or transfer sectors in a general-purpose area.
/// A successful write includes the cache flush and return to user mode.
pub async fn transfer<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &Card,
    t: &Transfer<'_>,
) -> Result<Completion> {
    prepare(c, card, t)?.run(c, h, card).await
}

/// A checked RPMB exchange. Validate all DMA spans before the first CMD6.
pub(crate) struct Exchange {
    selector: Selector,
    plan: Plan,
}

fn rpmb_request<'a>(card: &Card, step: Step, seg: &'a [Segment], hz: u32) -> Request<'a> {
    let (op, dir) = if step.phase == Phase::Response {
        (opcode::READ_MULTIPLE_BLOCK, Direction::Read)
    } else {
        (opcode::WRITE_MULTIPLE_BLOCK, Direction::Write)
    };
    let (timeout_ns, timeout_clks) = ops::data_timeout(card, dir, hz);
    // Even a single frame needs CMD23 followed by CMD18/CMD25.
    Request {
        cmd: Command::new(op, 0, RespType::R1),
        data: Some(Data {
            blksz: io::SECTOR,
            blocks: step.count,
            dir,
            segments: seg,
            timeout_ns,
            timeout_clks,
        }),
        sbc: Some(u32::from(step.count) | (u32::from(step.reliable) << 31)),
        stop: false,
    }
}
fn segment(scratch: &impl DmaBuffer, step: Step) -> Segment {
    Segment::new(scratch.bus_addr(), u32::from(step.count) * 512)
}

impl Exchange {
    pub(crate) fn prepare<M: Mmio, D: DmaBuffer>(
        c: &Controller<M, D, impl Host>,
        card: &Card,
        scratch: &impl DmaBuffer,
        request: &[Frame],
        responses: usize,
    ) -> Result<Self> {
        c.idle_card(card)?;
        if !c.info().host_caps.contains(HostCaps::CMD23) {
            return Err(Unsupported::Partition.into());
        }
        let part = card
            .partition(PartitionArea::Rpmb, 0)
            .ok_or(Unsupported::Partition)?;
        let selector = Selector::new(card, part)?;
        let geometry = card.rpmb_geometry().ok_or(Unsupported::Partition)?;
        let plan = Plan::new(geometry, request, responses).map_err(Invalid::Rpmb)?;
        let need = plan.scratch();
        if scratch.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: scratch.len(),
            }
            .into());
        }
        for step in plan.steps() {
            let seg = [segment(scratch, step)];
            if let Some(data) = rpmb_request(card, step, &seg, c.ios().clock).data {
                c.check_data(&data)?;
            }
        }
        Ok(Self { selector, plan })
    }

    pub(crate) async fn run<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
        self,
        c: &mut Controller<M, D, impl Platform<H>>,
        h: &H,
        card: &Card,
        scratch: &mut S,
        request: &[Frame],
        response: &mut [Frame],
    ) -> Result<Plan> {
        self.selector
            .run(c, h, card, async |host| {
                for step in self.plan.steps() {
                    let seg = [segment(scratch, step)];
                    let len = seg[0].len as usize;
                    match step.phase {
                        Phase::Request => {
                            for (i, frame) in request.iter().enumerate() {
                                scratch.write_bytes(i * SIZE, &frame.0);
                            }
                        }
                        Phase::Result => scratch.write_bytes(0, &Frame::RESULT.0),
                        Phase::Response => {}
                    }
                    scratch.sync_for_device(0, len);
                    let req = rpmb_request(card, step, &seg, host.ios().clock);
                    check_status(host.request(h, &req).await?)?;
                    // Linux __mmc_blk_ioctl_cmd polls CMD13 for all RPMB I/O.
                    io::busy_detect(host, h, card).await?;
                    if step.phase == Phase::Response {
                        scratch.sync_for_cpu(0, len);
                        for (i, frame) in response.iter_mut().enumerate() {
                            scratch.read_bytes(i * SIZE, &mut frame.0);
                        }
                    }
                }
                Ok(self.plan)
            })
            .await
    }
}

/// Route an RPMB exchange under exclusive card ownership. Provide an
/// already signed write or a fresh counter/read challenge. Scratch must
/// hold the larger of the two frame arrays. No implicit write retries.
/// On transport success call [`Plan::verify`] with the response and an
/// authenticating provider before trusting any result. The caller owns
/// nonce generation, MACs and erasure of sensitive DMA scratch.
pub async fn route<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &Card,
    scratch: &mut S,
    request: &[Frame],
    response: &mut [Frame],
) -> Result<Plan> {
    Exchange::prepare(c, card, scratch, request, response.len())?
        .run(c, h, card, scratch, request, response)
        .await
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn partition_preserves_boot_policy() {
        let area = match kani::any::<u8>() {
            0 => PartitionArea::Boot,
            1 => PartitionArea::GeneralPurpose,
            _ => PartitionArea::Rpmb,
        };
        let p = Partition {
            area,
            index: kani::any(),
            part_cfg: kani::any(),
            size: 0,
            force_ro: false,
        };
        let user: u8 = kani::any();
        if let Ok(v) = Selector::compose(user, &p) {
            assert_eq!(v & 0xf8, user);
            assert_eq!(v & 7, p.part_cfg);
            assert_ne!(p.part_cfg, 0);
            match area {
                PartitionArea::Boot => assert!(p.part_cfg <= 2),
                PartitionArea::GeneralPurpose => assert!(p.part_cfg >= 4),
                PartitionArea::Rpmb => assert_eq!(p.part_cfg, 3),
            }
        }
    }
    #[kani::proof]
    fn rpmb_multi_block_commands() {
        let card = Card::blank(crate::card::CardKind::Mmc, 0);
        let phase = match kani::any::<u8>() {
            0 => Phase::Response,
            1 => Phase::Request,
            _ => Phase::Result,
        };
        let step = Step {
            phase,
            count: kani::any(),
            reliable: kani::any(),
        };
        let req = rpmb_request(&card, step, &[], 50_000_000);
        assert_eq!(
            req.cmd.opcode,
            if phase == Phase::Response { 18 } else { 25 }
        );
        assert_eq!(req.cmd.arg, 0);
        let sbc = req.sbc.unwrap();
        assert_eq!(sbc & 0x7fff_ffff, u32::from(step.count));
        assert_eq!(sbc >> 31, u32::from(step.reliable));
        let data = req.data.unwrap();
        assert_eq!(data.blksz, 512);
        assert_eq!(data.dir == Direction::Read, phase == Phase::Response);
    }
}
