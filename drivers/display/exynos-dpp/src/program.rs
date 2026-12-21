//! Shadow register programming, cal_9865/dpp_reg.c.
use crate::{
    Frame, Layout, Path, Plan, Registers, Result,
    coeff::R2Y,
    layout::{ONE, filter},
    regs::{
        DPP_COM_CSC_COEF0, DPP_COM_CSC_CON, DPP_COM_IMG_SIZE, DPP_COM_IO_CON, DPP_COM_SCL_CTRL,
        DPP_COM_SCL_H_RATIO, DPP_COM_SCL_HPOSITION, DPP_COM_SCL_SCALED_IMG_SIZE,
        DPP_COM_SCL_V_RATIO, DPP_COM_SCL_VPOSITION, DPP_COM_SUB_CON, DPP_H_COEF, DPP_V_COEF,
        IDMA_AFBC_EN, IDMA_BLOCK_EN, IDMA_SBWC_EN, IDMA_SFR_UPDATE_FORCE, LSI_COMM_IO_CON,
        LSI_COMM_SIZE, RCD_BLOCK_VALUE, RDMA_AFBC_PARAM, RDMA_BASEADDR_P0, RDMA_BLOCK_OFFSET,
        RDMA_BLOCK_SIZE, RDMA_DEADLOCK_CTRL, RDMA_ENABLE, RDMA_IMG_SIZE, RDMA_IN_CTRL_0,
        RDMA_RECOVERY_CTRL, RDMA_SBWC_PARAM, RDMA_SRC_HEIGHT, RDMA_SRC_OFFSET, RDMA_SRC_STRIDE_0,
        RDMA_SRC_WIDTH, SRAMC_L_COM_DST_POSITION_REG, SRAMC_L_COM_MODE_REG,
    },
    update,
};
use exynos_color::{HORIZONTAL, VERTICAL, tap};
use hw::{Mmio, Reg};
use scanout::{Layer, Matrix, Range, Rect};

#[inline]
fn origin(r: Rect) -> u32 {
    r.x1.cast_unsigned() | (r.y1.cast_unsigned() << 16)
}
#[inline]
fn size(r: Rect) -> u32 {
    r.width() | (r.height() << 16)
}

fn coefficients(m: &impl Mmio, base: Reg<u32>, bank: u8, taps: &[[i16; 9]]) {
    let start = base.at(usize::from(bank), 0x1000);
    for (i, samples) in taps.iter().enumerate() {
        for (j, coefficient) in samples.iter().enumerate() {
            m.write(start.at(9 * i + j, 4), tap(*coefficient));
        }
    }
}

// Four users may share a coefficient bank. The caller arbitrates
// concurrent ratios. Always load both sets when enabling scaling.
fn scaler(dpp: &impl Mmio, coef: &impl Mmio, bank: u8, p: &Plan, dst: Rect) {
    let enable = p.horizontal != ONE || p.vertical != ONE;
    if enable {
        dpp.write(DPP_COM_SCL_H_RATIO, p.horizontal);
        dpp.write(DPP_COM_SCL_V_RATIO, p.vertical);
        coefficients(coef, DPP_H_COEF, bank, &HORIZONTAL[filter(p.horizontal)]);
        coefficients(coef, DPP_V_COEF, bank, &VERTICAL[filter(p.vertical)]);
    }
    dpp.write(DPP_COM_SCL_CTRL, (u32::from(bank) << 4) | u32::from(enable));
    dpp.write(DPP_COM_SCL_HPOSITION, 0);
    dpp.write(DPP_COM_SCL_VPOSITION, 0);
    dpp.write(DPP_COM_SCL_SCALED_IMG_SIZE, size(dst));
}
fn convert(m: &impl Mmio, layer: &Layer, writeback: bool) {
    let index = match layer.matrix {
        Matrix::Bt601 => 0,
        Matrix::Bt709 => 1,
        Matrix::Bt2020 => 2,
        Matrix::DciP3 => 3,
    };
    let full = layer.range == Range::Full;
    m.write(
        DPP_COM_CSC_CON,
        (index << 2) | (u32::from(full) << 1) | u32::from(writeback),
    );
    if writeback {
        let row = &R2Y[index as usize * 2 + usize::from(full)];
        for (i, value) in exynos_color::pairs(row).enumerate() {
            m.write(DPP_COM_CSC_COEF0.at(i, 4), value);
        }
        m.write(DPP_COM_SUB_CON, 0);
    }
}
impl<M: Mmio> Registers<M> {
    pub(crate) fn program(
        &self,
        frame: &Frame<'_>,
        plan: &Plan,
        bank: Option<u8>,
        recovery: u32,
    ) -> Result<()> {
        let layer = frame.layer;
        let dma = &self.dma;
        let corner = matches!(self.path, Path::Corner);
        let writeback = matches!(self.path, Path::Writeback(_));
        if let Path::Read {
            dpp,
            sram,
            coef,
            common,
            hdr,
        } = &self.path
        {
            sram.write(
                SRAMC_L_COM_DST_POSITION_REG,
                layer.dst.y1.cast_unsigned() | ((layer.dst.y2.cast_unsigned() - 1) << 16),
            );
            sram.write(SRAMC_L_COM_MODE_REG, plan.sram);
            scaler(dpp, coef, bank.unwrap_or(0), plan, layer.dst);
            common.write(LSI_COMM_IO_CON, plan.io & 0x47);
            common.write(LSI_COMM_SIZE, size(layer.dst));
            frame
                .hdr
                .copied()
                .unwrap_or_default()
                .program(hdr, matches!(plan.format.dma, 32 | 33));
        }
        if let Some(dpp) = self.core() {
            if layer.image.format.yuv() {
                convert(dpp, layer, writeback);
            }
            let (w, h) = layer.transform.size(layer.src);
            dpp.write(DPP_COM_IMG_SIZE, w | (h << 16));
            dpp.write(DPP_COM_IO_CON, plan.io);
        }
        dma.write(RDMA_SRC_OFFSET, origin(layer.src));
        dma.write(RDMA_SRC_WIDTH, plan.width);
        dma.write(RDMA_SRC_HEIGHT, layer.image.height);
        dma.write(RDMA_IMG_SIZE, size(layer.src));
        if let Some(block) = frame.block {
            dma.write(RDMA_BLOCK_OFFSET, origin(block));
            dma.write(RDMA_BLOCK_SIZE, size(block));
            if corner {
                dma.write(RCD_BLOCK_VALUE, 0xff00_0000);
            }
        }
        if !corner {
            for (i, stride) in plan.stride.iter().enumerate() {
                dma.write(RDMA_SRC_STRIDE_0.at(i, 4), *stride);
            }
            if let Layout::Sbwc(sb) = frame.layout {
                dma.write(RDMA_SBWC_PARAM, u32::from(sb.block) * 0x110);
            }
            if let Layout::Afbc(shape) = frame.layout {
                dma.write(RDMA_AFBC_PARAM, shape as u32);
            }
            if !writeback {
                let compressed = plan.control & (IDMA_SBWC_EN | IDMA_AFBC_EN) != 0;
                dma.write(RDMA_RECOVERY_CTRL, (recovery << 1) | u32::from(compressed));
            }
        }
        update(
            dma,
            RDMA_IN_CTRL_0,
            if corner {
                IDMA_BLOCK_EN
            } else if writeback {
                0x7f04
            } else {
                0x7f7d
            },
            plan.control,
        )?;
        dma.write(
            RDMA_DEADLOCK_CTRL,
            (recovery.saturating_mul(51).min(0x7fff_ffff) << 1) | 1,
        );
        for (i, addr) in plan.address[..if corner { 1 } else { 4 }]
            .iter()
            .enumerate()
        {
            dma.write(RDMA_BASEADDR_P0.at(i, 4), *addr);
        }
        if corner {
            update(
                dma,
                RDMA_ENABLE,
                IDMA_SFR_UPDATE_FORCE,
                IDMA_SFR_UPDATE_FORCE,
            )?;
        }
        Ok(())
    }
}
