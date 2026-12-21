//! The PHY owns only the four Gen2 deemphasis registers here. The
//! surrounding DWC3 link and host mappings are shared with their owners.
//! linux: `snps-usbdp-con-reg.h` USB31DRD_LINK_LCSR_TX_DEEMPH.
hw::regs! {
    /// DWC3 link registers.
    pub map LINK {
        /// Normal and three compliance-pattern settings.
        LCSR_TX_DEEMPH: Deemphasis = 0xd060, array(4,4), unordered;
    }
}
hw::bitfield! {
    /// Gen2 feed-forward equalizer taps.
    pub struct Deemphasis(u32){
        PRE:[0..6],MAIN:[6..12],POST:[12..18],
    }
}
