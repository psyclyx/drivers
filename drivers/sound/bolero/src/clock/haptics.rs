//! Clocks of the second speaker macro. linux: lpass-cdc-wsa2-macro.c
//! lpass_cdc_wsa2_macro_mclk_enable and wsa2_swrm_clock.
use crate::{
    Error, Result,
    regs::{
        WSA2_CLK_RST_CTRL_FS_CNT_CONTROL as FRAME, WSA2_CLK_RST_CTRL_MCLK_CONTROL as MASTER,
        WSA2_CLK_RST_CTRL_SWR_CONTROL as HOST, WSA2_TOP_FREQ_MCLK as FREQUENCY,
    },
};
use hw::{Mmio, Reg};
type Step = (Reg<u32>, u32, u32);
const ON: [Step; 5] = [
    // 9.6 MHz.
    (FREQUENCY, 1, 1),
    (MASTER, 1, 1),
    (FRAME, 2, 2),
    (FRAME, 2, 0),
    (FRAME, 1, 1),
];
const OFF: [Step; 3] = [(HOST, 1, 0), (FRAME, 1, 0), (MASTER, 1, 0)];
fn steps<M: Mmio>(io: &M, list: &[Step]) -> Result<()> {
    for &(reg, mask, value) in list {
        let old = io.read(reg);
        if old == u32::MAX {
            return Err(Error::Gone);
        }
        let new = old & !mask | value;
        if new != old {
            io.write(reg, new);
        }
    }
    Ok(())
}
pub(super) fn link<M: Mmio>(io: &M, on: bool, reset: bool) -> Result<()> {
    if !on {
        return steps(io, &OFF);
    }
    steps(io, &ON)?;
    if reset {
        steps(io, &[(HOST, 2, 2), (HOST, 1, 1), (HOST, 2, 0)])?;
    }
    steps(io, &[(HOST, 1, 1), (HOST, 0x1c, 0x0c)])
}
