use crate::{
    Log, Mode, Vote,
    regs::{DDR_ENTRY, VX_LOG},
    stats::{CLIENTS, MODES, vote},
};
/// The answers and every line of a log lie in their windows, whatever the
/// firmware says.
#[kani::proof]
fn windows() {
    let modes: usize = kani::any();
    kani::assume(modes <= MODES);
    assert!(DDR_ENTRY.at(4 * modes + CLIENTS - 1, 4).offset + 4 <= 0x400);
    let log = Log {
        mode: match kani::any::<u8>() % 3 {
            0 => Mode::Aoss,
            1 => Mode::Cxpc,
            _ => Mode::Ddr,
        },
        lines: kani::any(),
        interval: 0,
        shift: 0,
        flush: 0,
    };
    let i: usize = kani::any();
    kani::assume(i < log.room());
    let stride = log.mode.stride();
    assert!(VX_LOG.at(i * stride + stride - 1, 4).offset + 4 <= 0x400);
}
/// A vote keeps both halves, and only the two marks are not votes.
#[kani::proof]
fn votes() {
    let v: u32 = kani::any();
    match vote(v) {
        Vote::Absent => assert_eq!(v, 0xdead_dead),
        Vote::Unknown => assert_eq!(v, 0xffff_dead),
        Vote::Bandwidth { average, peak } => {
            assert_eq!(v & 0x0fff_ffff, u32::from(average) << 14 | u32::from(peak));
        }
    }
}
