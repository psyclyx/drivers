//! Bus interface shared by all display paths.
//! linux: sde_vbif.c.
use crate::{
    Error, Result, Wait,
    pipe::{Pipes, Usage},
    read,
    regs::{
        PIPE, SSPP_CLK_CTRL, UBWC_CTRL_2, UBWC_DEC_HW_VERSION, UBWC_PREDICTION_MODE, UBWC_STATIC,
        VBIF_IN_RD_LIM_CONF0, VBIF_IN_WR_LIM_CONF0, VBIF_OUT_AXI_AINNERSHARED,
        VBIF_OUT_AXI_AMEMTYPE_CONF0, VBIF_OUT_AXI_ASHARED, VBIF_XIN_CLR_ERR, VBIF_XIN_HALT_CTRL0,
        VBIF_XIN_HALT_CTRL1, VBIF_XIN_PND_ERR, VBIF_XIN_SRC_ERR, VBIF_XINL_QOS_LVL_REMAP,
        VBIF_XINL_QOS_RP_REMAP,
    },
    update,
};
use hw::{Bound, Diag, Mmio, Sleep, wait};

/// Bus client of WB2. linux: qcom,sde-wb-xin-id.
pub(crate) const WRITER: u32 = 6;

/// Stop new requests and wait until the outstanding ones have finished.
pub(crate) async fn halt(
    h: &(impl Sleep + Diag),
    v: &impl Mmio,
    clients: u32,
    limit: Bound,
) -> Result<()> {
    update(v, VBIF_XIN_HALT_CTRL0, clients, clients)?;
    let mask = clients << 16;
    wait::until(h, Wait::Halt, limit, || {
        match read(v, VBIF_XIN_HALT_CTRL1) {
            Ok(v) if v & mask != mask => None,
            Ok(_) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        }
    })
    .await?
}
/// Force the clocks of pipes on or off.
pub(crate) fn clocks(m: &impl Mmio, pipes: Pipes, on: bool) -> Result<()> {
    for p in pipes.iter() {
        update(m, SSPP_CLK_CTRL.at(p as usize, PIPE), 1, u32::from(on))?;
    }
    Ok(())
}
/// Memory type and priority of a client.
/// linux: sde_vbif_init_memtypes and sde_vbif_set_qos_remap.
fn client(v: &impl Mmio, xin: u32, usage: Usage) -> Result<()> {
    let (word, shift) = ((xin / 8) as usize, (xin % 8) * 4);
    update(
        v,
        VBIF_OUT_AXI_AMEMTYPE_CONF0.at(word, 4),
        7 << shift,
        3 << shift,
    )?;
    // linux: qcom,sde-vbif-qos-rt-remap and qcom,sde-vbif-qos-nrt-remap.
    let levels = match usage {
        Usage::Portrait | Usage::Landscape => [4u32, 4, 5, 5, 5, 5, 5, 6],
        Usage::Offline => [3; 8],
    };
    for (level, priority) in levels.into_iter().enumerate() {
        for r in [VBIF_XINL_QOS_RP_REMAP, VBIF_XINL_QOS_LVL_REMAP] {
            update(v, r.at(level * 2 + word, 4), 7 << shift, priority << shift)?;
        }
    }
    Ok(())
}
/// Set up the clients of pipes and optionally of the writer. A new request
/// limit needs halted clients. linux: sde_vbif_set_ot_limit.
pub(crate) async fn setup(
    h: &(impl Sleep + Diag),
    v: &impl Mmio,
    pipes: Pipes,
    usage: Usage,
    writer: bool,
    limit: Bound,
) -> Result<()> {
    let mut clients = pipes.clients();
    for p in pipes.iter() {
        let xin = p.client();
        client(v, xin, usage)?;
        let shift = (xin % 4) * 8;
        update(
            v,
            VBIF_IN_RD_LIM_CONF0.at((xin / 4) as usize, 4),
            0xff << shift,
            0x28 << shift,
        )?;
    }
    if writer {
        clients |= 1 << WRITER;
        client(v, WRITER, usage)?;
        let shift = (WRITER % 4) * 8;
        update(
            v,
            VBIF_IN_WR_LIM_CONF0.at((WRITER / 4) as usize, 4),
            0xff << shift,
            0x20 << shift,
        )?;
    }
    update(v, VBIF_OUT_AXI_ASHARED, clients, 0)?;
    update(v, VBIF_OUT_AXI_AINNERSHARED, clients, 0)?;
    halt(h, v, clients, limit).await?;
    v.write(VBIF_XIN_CLR_ERR, clients);
    update(v, VBIF_XIN_HALT_CTRL0, clients, 0)
}
/// Report and clear errors of these clients.
pub(crate) fn errors(v: &impl Mmio, clients: u32) -> Result<()> {
    let errors = (read(v, VBIF_XIN_PND_ERR)? | read(v, VBIF_XIN_SRC_ERR)?) & clients;
    if errors != 0 {
        v.write(VBIF_XIN_CLR_ERR, errors);
        return Err(Error::Device(crate::Fault::Bus(errors)));
    }
    Ok(())
}
/// Memory layout for all UBWC decoders. Every path writes the same values.
/// linux: sde_hw_setup_ubwc_static.
pub(crate) fn layout(m: &impl Mmio, bank: u8) -> Result<()> {
    // Swizzle levels two and three, static bank spread and macro tiles.
    m.write(
        UBWC_STATIC,
        6 | (1 << 3) | (u32::from(bank) << 4) | (1 << 12),
    );
    if read(m, UBWC_DEC_HW_VERSION)? >> 28 == 6 {
        m.write(UBWC_CTRL_2, 5);
        m.write(UBWC_PREDICTION_MODE, 1);
    }
    Ok(())
}
