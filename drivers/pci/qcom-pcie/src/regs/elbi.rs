//! External local bus interface registers.
//! linux: `pci-msm.c` `PCIE20_ELBI_SYS_CTRL` and `PCIE20_ELBI_SYS_STTS`.

hw::regs! {
    /// External local bus interface.
    pub map ELBI {
        /// Message requests.
        SYS_CTRL: u32 = 0x04, unordered;
        /// Link training state.
        SYS_STTS: Status = 0x08, unordered;
    }
}
hw::bitfield! {
    /// Link training state.
    pub struct Status(u32) {
        /// Physical link up, `XMLH_LINK_UP`.
        LINK_UP: [10],
        /// Training state machine.
        LTSSM: [12..18],
    }
}
/// Send `PME_Turn_Off`.
pub const PME_TURN_OFF: u32 = 1 << 4;
