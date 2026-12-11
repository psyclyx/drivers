//! The ME (HECI) register map of BAR0, with the names of Linux
//! `drivers/misc/mei/hw-me-regs.h`, and the firmware status registers the
//! ME exposes in PCI configuration space.
//!
//! The interface is two 32-bit circular buffers seen through one window
//! register each: the host writes its buffer one slot (dword) at a time
//! through [`H_CB_WW`] and the ME reads its own through [`ME_CB_RW`]; the
//! read and write pointers and the depth of each buffer are fields of the
//! two control/status registers [`H_CSR`] (host side, read/write) and
//! [`ME_CSR_HA`] (the ME's, read-only for the host).

use hw::bitfield;

hw::regs! {
    /// The MEI registers in BAR0 (`hw-me-regs.h`, "MEI registers").
    ///
    /// Nothing here publishes host memory: without the DMA ring (not
    /// implemented) every byte crosses the circular-buffer windows, so
    /// every row but the doorbell-carrying `H_CSR` is `unordered`.
    pub map MEI {
        /// `H_CB_WW`: Host Circular Buffer Write Window. Each write appends
        /// one slot to the host buffer and advances `H_CSR.H_CBWP`.
        H_CB_WW: u32 = 0x00, unordered;
        /// `H_CSR`: Host Control Status. `H_IS` and `H_D0I3C_IS` are
        /// write-one-to-clear; `H_IG` interrupts the ME.
        H_CSR: Hcsr = 0x04;
        /// `ME_CB_RW`: ME Circular Buffer Read Window (read-only). Each read
        /// takes one slot of the ME buffer and advances `ME_CBRP_HRA`.
        ME_CB_RW: u32 = 0x08, unordered;
        /// `ME_CSR_HA`: ME Control Status, host access (read-only).
        ME_CSR_HA: MeCsr = 0x0c, unordered;
        /// `H_HPG_CSR`: host power-gating (PGI) control.
        H_HPG_CSR: HpgCsr = 0x10, unordered;
        /// `ME_TRC`: the TRC control shadow (boards with `hw_trc_supported`).
        ME_TRC: u32 = 0x30, unordered;
        /// `H_D0I3C`: D0i3 control.
        H_D0I3C: D0i3c = 0x800, unordered;
    }
}

bitfield! {
    /// `H_CSR` (`hw-me-regs.h` "register bits of H_CSR").
    pub struct Hcsr(u32) {
        /// `H_IE`: host interrupt enable.
        H_IE: [0],
        /// `H_IS`: host interrupt status (write one to clear).
        H_IS: [1],
        /// `H_IG`: host interrupt generate: tells the ME the host wrote or
        /// read its buffer.
        H_IG: [2],
        /// `H_RDY`: the host is ready.
        H_RDY: [3],
        /// `H_RST`: host reset of the link.
        H_RST: [4],
        /// `H_D0I3C_IE`: D0i3 interrupt enable.
        H_D0I3C_IE: [5],
        /// `H_D0I3C_IS`: D0i3 interrupt status (write one to clear).
        H_D0I3C_IS: [6],
        /// `H_CBRP`: host circular buffer read pointer (the ME's progress).
        H_CBRP: [8..16],
        /// `H_CBWP`: host circular buffer write pointer.
        H_CBWP: [16..24],
        /// `H_CBD`: host circular buffer depth in slots.
        H_CBD: [24..32],
    }
}

/// `H_CSR_IE_MASK`: both interrupt enables.
pub const H_CSR_IE_MASK: u32 = (1 << 0) | (1 << 5);
/// `H_CSR_IS_MASK`: both interrupt statuses (write one to clear).
pub const H_CSR_IS_MASK: u32 = (1 << 1) | (1 << 6);

bitfield! {
    /// `ME_CSR_HA` (`hw-me-regs.h` "register bits of ME_CSR_HA").
    pub struct MeCsr(u32) {
        /// `ME_IE_HRA`: the ME's interrupt enable.
        ME_IE_HRA: [0],
        /// `ME_IS_HRA`: the ME's interrupt status.
        ME_IS_HRA: [1],
        /// `ME_IG_HRA`: the ME's interrupt generate.
        ME_IG_HRA: [2],
        /// `ME_RDY_HRA`: the ME is ready.
        ME_RDY_HRA: [3],
        /// `ME_RST_HRA`: the ME is in reset.
        ME_RST_HRA: [4],
        /// `ME_PGIC_HRA`: the ME supports power-gating isolation.
        ME_PGIC_HRA: [6],
        /// `ME_CBRP_HRA`: ME circular buffer read pointer (the host's progress).
        ME_CBRP_HRA: [8..16],
        /// `ME_CBWP_HRA`: ME circular buffer write pointer.
        ME_CBWP_HRA: [16..24],
        /// `ME_CBD_HRA`: ME circular buffer depth in slots.
        ME_CBD_HRA: [24..32],
    }
}

bitfield! {
    /// `H_HPG_CSR` (`hw-me-regs.h` "H_HPG_CSR register bits").
    pub struct HpgCsr(u32) {
        /// `H_HPG_CSR_PGIHEXR`: power-gating isolation exit request.
        PGIHEXR: [0],
        /// `H_HPG_CSR_PGI`: power-gating isolation.
        PGI: [1],
    }
}

bitfield! {
    /// `H_D0I3C` (`hw-me-regs.h` "H_D0I3C register bits").
    pub struct D0i3c(u32) {
        /// `H_D0I3C_CIP`: a D0i3 change is in progress.
        CIP: [0],
        /// `H_D0I3C_IR`: interrupt when the change completes.
        IR: [1],
        /// `H_D0I3C_I3`: D0i3 requested / in effect.
        I3: [2],
        /// `H_D0I3C_RR`: restore required.
        RR: [3],
    }
}

/// Host firmware status registers in PCI configuration space
/// (`hw-me-regs.h` "Host Firmware Status Registers in PCI Config Space").
pub mod cfg {
    /// `PCI_CFG_HFS_1`.
    pub const PCI_CFG_HFS_1: u16 = 0x40;
    /// `PCI_CFG_HFS_2`.
    pub const PCI_CFG_HFS_2: u16 = 0x48;
    /// `PCI_CFG_HFS_3`.
    pub const PCI_CFG_HFS_3: u16 = 0x60;
    /// `PCI_CFG_HFS_4`.
    pub const PCI_CFG_HFS_4: u16 = 0x64;
    /// `PCI_CFG_HFS_5`.
    pub const PCI_CFG_HFS_5: u16 = 0x68;
    /// `PCI_CFG_HFS_6`.
    pub const PCI_CFG_HFS_6: u16 = 0x6c;
    /// `PCI_CFG_HFS_1_D0I3_MSK`: the firmware supports D0i3.
    pub const PCI_CFG_HFS_1_D0I3_MSK: u32 = 0x8000_0000;
    /// `PCI_CFG_HFS_1_OPMODE_MSK`: operation mode (SPS <= 4.0).
    pub const PCI_CFG_HFS_1_OPMODE_MSK: u32 = 0x000f_0000;
    /// `PCI_CFG_HFS_1_OPMODE_SPS`: SPS SKU (SPS <= 4.0).
    pub const PCI_CFG_HFS_1_OPMODE_SPS: u32 = 0x000f_0000;
    /// `PCI_CFG_HFS_2_D3_BLOCK`: firmware asks the host not to power-gate.
    pub const PCI_CFG_HFS_2_D3_BLOCK: u32 = 1 << 7;
    /// `PCI_CFG_HFS_2_PM_EVENT_MASK`.
    pub const PCI_CFG_HFS_2_PM_EVENT_MASK: u32 = 0x0f00_0000;
    /// `PCI_CFG_HFS_3_EXT_SKU_MSK`: IOE detection bits.
    pub const PCI_CFG_HFS_3_EXT_SKU_MSK: u32 = 0xf;
    /// `PCI_CFG_HFS_3_EXT_SKU_IOE`.
    pub const PCI_CFG_HFS_3_EXT_SKU_IOE: u32 = 0x1;
    /// `PCI_CFG_HFS_3_FW_SKU_MSK`.
    pub const PCI_CFG_HFS_3_FW_SKU_MSK: u32 = 0x70;
    /// `PCI_CFG_HFS_3_FW_SKU_IGN`.
    pub const PCI_CFG_HFS_3_FW_SKU_IGN: u32 = 0x00;
    /// `PCI_CFG_HFS_3_FW_SKU_SPS`.
    pub const PCI_CFG_HFS_3_FW_SKU_SPS: u32 = 0x60;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Field positions against the `#define`s of `hw-me-regs.h`.
    #[test]
    fn fields_match_linux_masks() {
        let m = |f: hw::bits::Field<u32>| (((1u64 << f.width) - 1) << f.shift) as u32;
        assert_eq!(m(Hcsr::H_CBD), 0xFF00_0000);
        assert_eq!(m(Hcsr::H_CBWP), 0x00FF_0000);
        assert_eq!(m(Hcsr::H_CBRP), 0x0000_FF00);
        assert_eq!(m(Hcsr::H_RST), 0x10);
        assert_eq!(m(Hcsr::H_RDY), 0x08);
        assert_eq!(m(Hcsr::H_IG), 0x04);
        assert_eq!(m(Hcsr::H_IS), 0x02);
        assert_eq!(m(Hcsr::H_IE), 0x01);
        assert_eq!(m(Hcsr::H_D0I3C_IE), 0x20);
        assert_eq!(m(Hcsr::H_D0I3C_IS), 0x40);
        assert_eq!(m(Hcsr::H_IE) | m(Hcsr::H_D0I3C_IE), H_CSR_IE_MASK);
        assert_eq!(m(Hcsr::H_IS) | m(Hcsr::H_D0I3C_IS), H_CSR_IS_MASK);
        assert_eq!(m(MeCsr::ME_CBD_HRA), 0xFF00_0000);
        assert_eq!(m(MeCsr::ME_PGIC_HRA), 0x40);
        assert_eq!(m(MeCsr::ME_RST_HRA), 0x10);
        assert_eq!(m(MeCsr::ME_RDY_HRA), 0x08);
        assert_eq!(m(D0i3c::CIP), 1);
        assert_eq!(m(D0i3c::IR), 2);
        assert_eq!(m(D0i3c::I3), 4);
        assert_eq!(m(D0i3c::RR), 8);
        assert_eq!(H_D0I3C.offset, 0x800);
        assert_eq!(ME_CSR_HA.offset, 0xc);
    }
}
