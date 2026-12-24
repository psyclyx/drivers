//! Block reads and writes: `mmc_blk_rw_rq_prep`'s request shape (CMD17/18
//! or CMD24/25, CMD23 where the card and host allow it, CMD12 otherwise)
//! and `card_busy_detect`'s wait after a write.
//!
//! [`rw_request`] is pure and synchronous: a data-path caller builds the
//! request and drives it with [`Controller::issue`] / [`Controller::on_irq`]
//! (fed by the interrupt handler's [`IrqHandle::take_irq`](crate::IrqHandle::take_irq)), then confirms a write with
//! [`busy_detect`]. [`read`](fn@read) and [`write`](fn@write) are the control-path wrappers
//! that do all of it.

use hw::Hal;
use hw::{DmaBuffer, Mmio, Segment};

use crate::card::{Card, ops};
use crate::ctrl::Controller;
use crate::error::{Error, Fault, Invalid, Result, Unsupported};
use crate::io::{Completion, Data, Request};
use crate::platform::Platform;
use crate::wire::Direction;
use crate::wire::cmd::{Command, RespType, opcode};

/// The sector size every request here uses.
pub const SECTOR: u16 = 512;

/// Validate the inclusive first and last sector addresses. This also
/// rejects an operation crossing the representable end of an SDUC or
/// byte-addressed medium even when the first sector fits.
pub(super) const fn validate_interval(card: &Card, start: u64, end: u64) -> Result<()> {
    let last = if card.blockaddr {
        u32::MAX
    } else {
        u32::MAX >> 9
    };
    if start >= end || end > card.sectors || end - 1 > last as u64 {
        return Err(Error::Invalid(Invalid::Address));
    }
    Ok(())
}

/// The shape of a block request, before the payload is attached: what
/// `mmc_blk_rw_rq_prep` decides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RwShape {
    /// The command (CMD17/18/24/25 with the data address).
    pub cmd: Command,
    /// CMD23's argument, if the transfer is pre-defined.
    pub sbc: Option<u32>,
    /// The transfer is open ended and needs CMD12.
    pub stop: bool,
}

/// `mmc_blk_rw_rq_prep` for `blocks` sectors at `lba`: single or multiple
/// block opcode, the card's address unit, and CMD23 when
/// `card.can_cmd23(host_cmd23)` (else CMD12 for a multi-block transfer).
/// `Err(Invalid(Address))` past the end of the card or when `lba` does not
/// fit a byte-addressed card's argument, `Err(Invalid(BlockGeometry))`
/// for zero blocks, `Err(Unsupported(ReadOnly))` for a write to a
/// read-only card.
#[inline]
pub const fn rw_shape(
    card: &Card,
    dir: Direction,
    lba: u64,
    blocks: u16,
    host_cmd23: bool,
) -> core::result::Result<RwShape, Error> {
    if blocks == 0 {
        return Err(Error::Invalid(Invalid::BlockGeometry {
            blksz: SECTOR,
            blocks,
        }));
    }
    let end = lba.saturating_add(blocks as u64);
    if let Err(e) = validate_interval(card, lba, end) {
        return Err(e);
    }
    let arg = card.data_arg(lba as u32);
    let write = matches!(dir, Direction::Write);
    if write && card.readonly {
        return Err(Error::Unsupported(Unsupported::ReadOnly));
    }
    let multi = blocks > 1;
    let op = match (write, multi) {
        (false, false) => opcode::READ_SINGLE_BLOCK,
        (false, true) => opcode::READ_MULTIPLE_BLOCK,
        (true, false) => opcode::WRITE_BLOCK,
        (true, true) => opcode::WRITE_MULTIPLE_BLOCK,
    };
    let cmd23 = multi && card.can_cmd23(host_cmd23);
    Ok(RwShape {
        cmd: Command::new(op, arg, RespType::R1),
        sbc: if cmd23 { Some(blocks as u32) } else { None },
        stop: multi && !cmd23,
    })
}

/// [`rw_shape`] with the payload: the [`Request`] for
/// [`Controller::issue`]. `segments` must add up to `blocks * 512` bytes.
#[inline]
pub fn rw_request<'a, M: Mmio, D: DmaBuffer>(
    ctrl: &Controller<M, D, impl crate::platform::Host>,
    card: &Card,
    dir: Direction,
    lba: u64,
    blocks: u16,
    segments: &'a [Segment],
) -> Result<Request<'a>> {
    ctrl.require_active()?;
    if ctrl.partition_pending() {
        return Err(Invalid::PartitionState.into());
    }
    if dir == Direction::Write && ctrl.platform().read_only() == Some(true) {
        return Err(Unsupported::ReadOnly.into());
    }
    let host_cmd23 = ctrl
        .info()
        .host_caps
        .contains(crate::quirks::HostCaps::CMD23);
    let s = rw_shape(card, dir, lba, blocks, host_cmd23)?;
    let (timeout_ns, timeout_clks) = ops::data_timeout(card, dir, ctrl.ios().clock);
    Ok(Request {
        cmd: s.cmd,
        data: Some(Data {
            blksz: SECTOR,
            blocks,
            dir,
            segments,
            timeout_ns,
            timeout_clks,
        }),
        sbc: s.sbc,
        stop: s.stop,
    })
}

/// `card_busy_detect(card, MMC_BLK_TIMEOUT_MS, ..)`: after a write, poll
/// CMD13 until the card leaves programming.
pub async fn busy_detect<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
) -> Result<()> {
    let bound = ctrl.timeouts().blk_busy;
    ops::poll_for_busy(ctrl, hal, card.rca, bound).await?;
    Ok(())
}

/// Read `blocks` sectors at `lba` into `segments`.
pub async fn read<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    lba: u64,
    blocks: u16,
    segments: &[Segment],
) -> Result<Completion> {
    let req = rw_request(ctrl, card, Direction::Read, lba, blocks, segments)?;
    ctrl.request(hal, &req).await
}

/// Write `blocks` sectors at `lba` from `segments`, then wait for the
/// card to finish programming.
pub async fn write<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    lba: u64,
    blocks: u16,
    segments: &[Segment],
) -> Result<Completion> {
    let req = rw_request(ctrl, card, Direction::Write, lba, blocks, segments)?;
    let c = ctrl.request(hal, &req).await?;
    // An answer clears what it reports, so the status below would not show
    // it again (`CMD_ERRORS` in `mmc_blk_rq_error`).
    for resp in [Some(c.resp), c.stop_resp].into_iter().flatten() {
        let status = resp.card_status();
        if status.errors() != 0 {
            return Err(Fault::CardStatus(status).into());
        }
    }
    busy_detect(ctrl, hal, card).await?;
    Ok(c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::card::CardKind;

    #[test]
    fn shapes() {
        let mut c = Card::blank(CardKind::Sd, 0);
        c.sectors = 1000;
        let s = rw_shape(&c, Direction::Read, 3, 1, true).unwrap();
        assert_eq!(
            (s.cmd.opcode, s.cmd.arg, s.sbc, s.stop),
            (17, 3 << 9, None, false)
        );
        let s = rw_shape(&c, Direction::Write, 3, 4, true).unwrap();
        assert_eq!((s.cmd.opcode, s.sbc, s.stop), (25, None, true));
        c.blockaddr = true;
        c.scr = Some(crate::wire::Scr {
            cmds: crate::wire::scr::SCR_CMD23,
            ..crate::wire::Scr::default()
        });
        let s = rw_shape(&c, Direction::Read, 999, 1, true).unwrap();
        assert_eq!(s.cmd.arg, 999);
        let s = rw_shape(&c, Direction::Read, 0, 8, true).unwrap();
        assert_eq!((s.cmd.opcode, s.sbc, s.stop), (18, Some(8), false));
        assert_eq!(
            rw_shape(&c, Direction::Read, 999, 2, true),
            Err(Error::Invalid(Invalid::Address))
        );
        assert!(rw_shape(&c, Direction::Read, 0, 0, true).is_err());
        c.readonly = true;
        assert_eq!(
            rw_shape(&c, Direction::Write, 0, 1, true),
            Err(Error::Unsupported(Unsupported::ReadOnly))
        );
    }
}
