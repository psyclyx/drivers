//! Frames whose clock and bandwidth     lines.checked_sub(VOTE.div_ceil(line) + 3).ok_or(bad)otes change in hardware.
//! linux: sde_hw_ctl.c sde_hw_ctl_cesta_flush and
//! sde_hw_hyp_ctl_cesta_reserve, sde_encoder_phys_vid.c
//! _sde_encoder_phys_vid_setup_panic_ctrl.
use crate::{
    Error, Invalid, Result, Unsupported, Wait, read,
    regs::{
        CTL_CESTA_FLUSH, CTL_CESTA_FLUSH_COMPLETE, HYP, HYP_CTL_CESTA_RESERVE,
        INTF0_RSCC_PANIC_CTRL, INTF0_RSCC_PANIC_EXT_VFP_START, INTF0_RSCC_PANIC_LEVEL,
    },
};
use fb::Mode;
use hw::{Bound, Diag, Mmio, Sleep, Window, time::us, wait};
pub use rpmh::crm::Flush;

/// Hardware clients. Number 0 belongs to firmware.
const CLIENTS: core::ops::Range<u8> = 1..9;
/// linux: CESTA_OVERRIDE_FLUSH_MAX_WAIT_CNT polls of 50 us.
const TAKE: Bound = Bound::new(us(1000), us(50));
/// Time a vote may take. linux: DEFAULT_BW_UPVOTE_THRESHOLD_NS.
const VOTE: u32 = 600_000;

/// Let one control path talk to its client, then hand over the frame.
pub(crate) async fn hand_over(
    h: &(impl Sleep + Diag),
    m: &impl Mmio,
    ctl: &Window<&impl Mmio>,
    index: usize,
    flush: &Flush,
) -> Result<()> {
    if !CLIENTS.contains(&flush.client) {
        return Err(Error::Invalid(Invalid::Config));
    }
    let client = 1 << flush.client;
    // linux keeps eight bits, so client 8 has no bit.
    m.write(HYP_CTL_CESTA_RESERVE.at(index, HYP), client & 0xff);
    ctl.write(CTL_CESTA_FLUSH.at(flush.client.into(), 4), flush.word);
    // Both must arrive before the update of the path.
    if !flush.wait {
        return read(ctl, CTL_CESTA_FLUSH_COMPLETE).map(|_| ());
    }
    wait::until(h, Wait::Votes, TAKE, || {
        match read(ctl, CTL_CESTA_FLUSH_COMPLETE) {
            Ok(v) if v & client != 0 => None,
            r => Some(r.map(|_| ())),
        }
    })
    .await?
}

/// Lines from the start of a frame after which votes may change.
pub(crate) fn panic_level(mode: &Mode) -> Result<u32> {
    let lines = u32::from(mode.vtotal);
    let pixels = u64::from(mode.htotal) * u64::from(lines);
    let bad = Error::Unsupported(Unsupported::Mode);
    // linux: drm_mode_vrefresh rounds to whole frames per second.
    let rate = (u64::from(mode.clock_khz) * 1000 + pixels / 2)
        .checked_div(pixels)
        .unwrap_or(0) as u32;
    let per_second = rate.checked_mul(lines).ok_or(bad)?;
    if per_second == 0 {
        return Err(bad);
    }
    let line = 1_000_000_000_u32.div_ceil(per_second);
    // The rest is margin for a change of the refresh rate, which counts
    // three lines without early fetch.
    lines
        .checked_sub(VOTE.div_ceil(line) + 3)
        .filter(|v| *v > mode.vdisplay.into())
        .ok_or(bad)
}
/// Tell the client of INTF0 when its votes may change.
pub(crate) fn panic(m: &impl Mmio, level: u32) {
    m.write(INTF0_RSCC_PANIC_CTRL, 1);
    m.write(INTF0_RSCC_PANIC_LEVEL, level);
    // The front porch never stretches.
    m.write(INTF0_RSCC_PANIC_EXT_VFP_START, u32::MAX);
}
