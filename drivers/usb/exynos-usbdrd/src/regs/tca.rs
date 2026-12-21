//! Synopsys Type-C crossbar adapter.
//! linux: `snps-usbdp-tca-reg.h`.

hw::regs! {
    /// Synopsys Type-C crossbar adapter.
    pub map TCA {
        /// Synchronous request completion enables.
        INTR_EN: Interrupt = 0x004, unordered;
        /// Write-one-to-clear crossbar events.
        INTR_STS: Event = 0x008, unordered;
        /// Connector mode request.
        TCPC: Tcpc = 0x014, unordered;
        /// Switching controls.
        CTRLSYNCMODE_CFG0: SyncMode = 0x020, unordered;
        /// Active connector mode.
        GEN_STATUS: Current = 0x034, unordered;
    }
}
hw::bitfield! {
    /// Synchronous request completion enables.
    pub struct Interrupt(u32) {
        XA_ACK_EVT_EN: [0],
        XA_TIMEOUT_EVT_EN: [1],
    }
}
hw::bitfield! {
    /// Write-one-to-clear crossbar events.
    pub struct Event(u32) {
        XA_ACK_EVT: [0],
        XA_TIMEOUT_EVT: [1],
    }
}
hw::bitfield! {
    /// Connector mode request.
    pub struct Tcpc(u32) {
        TCPC_MUX_CONTROL: [0..2],
        TCPC_CONNECTOR_ORIENTATION: [2],
        TCPC_LOW_POWER_EN: [3],
        TCPC_VALID: [4],
    }
}
hw::bitfield! {
    /// Switching controls.
    pub struct SyncMode(u32) {
        AUTO_SAFE_STATE: [16],
    }
}
hw::bitfield! {
    /// Active connector mode.
    pub struct Current(u32) {
        PHY_TYPEC_CONN_MODE: [0..2],
        PHY_TYPEC_FLIP: [2],
        PHY_TYPEC_DISABLE: [3],
        TYPEC_FLIP_INVERT: [4],
    }
}
