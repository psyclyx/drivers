//! Registers. linux: drivers/irqchip/qcom-pdc.c, drivers/soc/qcom/pcie-pdc.c.
hw::regs! {
    /// One client region of the PDC.
    pub map PDC {
        /// Enable bits, 32 pins each, before version 3.2.
        IRQ_ENABLE_BANK: u32 = 0x10, array(8, 4), unordered;
        /// [`Pin`] settings.
        IRQ_CFG: Pin = 0x110, array(256, 4), unordered;
        /// Hardware version.
        PDC_VERSION: u32 = 0x1000, unordered;
    }
}
hw::regs! {
    /// The PDC of the PCIe block. [`IRQ_CFG`] has the same place in it.
    pub map PCIE {
        /// GPIO multiplexer. linux: irq_select_offset of canoe.
        IRQ_GP_SELECT: u32 = 0x4800, array(2, 0x14), unordered;
    }
}
hw::regs! {
    /// Level or edge of the wakeable GPIO interrupts at the GIC, one bit
    /// for each SPI. Set for a level. linux: spi_configure_type.
    pub map SPI {
        /// 32 interrupts each.
        SPI_CFG: u32 = 0x0, array(61, 4), unordered;
    }
}
hw::bitfield! {
    /// Settings of one pin.
    pub struct Pin(u32) {
        /// Trigger. linux: IRQ_i_CFG_TYPE_MASK.
        TYPE: [0..3],
        /// Forward the pin, since version 3.2. linux: IRQ_i_CFG_IRQ_ENABLE.
        ENABLE: [3],
    }
}
/// First version with [`Pin::ENABLE`]. linux: PDC_VERSION_3_2.
pub const VERSION_3_2: u32 = 0x3_0200;
