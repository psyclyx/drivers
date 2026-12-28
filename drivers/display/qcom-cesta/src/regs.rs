//! Registers. linux: sde_cesta_hw.c.
hw::regs! {
    /// Window `rscc`, 0x9bc2000.
    pub map POWER {
        /// Version of the state coordinator. linux: RSCC_SEQ_RSC_ID_DRV.
        DRV_ID: u32 = 0x000;
        /// Sequencer state. linux: RSCC_SEQ_PWR_CTRL_STATUS.
        PWR_CTRL_STATUS: u32 = 0x2d0;
    }
}
hw::regs! {
    /// Windows `wrapper` and `scc_0` to `scc_8`, 0x9bd8000 to 0x9be2000.
    pub map CLIENT {
        /// Permission to gate the clock of a client.
        /// linux: RSCC_WRAPPER_SCC_CLK_GATE_ALLOW.
        CLK_GATE_ALLOW: u32 = 0x0040, array(9, 4);
        /// Client setup. linux: SCC_CTRL.
        SCC_CTRL: u32 = 0x1000, array(9, 0x1000);
        /// Forced transitions. linux: SCC_OVERRIDE_CTRL.
        SCC_OVERRIDE_CTRL: u32 = 0x1004, array(9, 0x1000);
        /// Source of the gate signal. linux: SCC_CLK_GATE_SEL.
        SCC_CLK_GATE_SEL: u32 = 0x1008, array(9, 0x1000);
        /// State machine. linux: SCC_HW_STATE_READBACK.
        SCC_STATE: u32 = 0x1010, array(9, 0x1000);
        /// Votes that came too late. linux: SCC_DEBUG_FLUSH_MISSED.
        SCC_FLUSH_MISSED: u32 = 0x1020, array(9, 0x1000);
        /// Clears the count. linux: DEBUG_FLUSH_MISSED_CLEAR.
        SCC_FLUSH_MISSED_CLEAR: u32 = 0x1024, array(9, 0x1000);
    }
}
hw::regs! {
    /// Window `disp_cc`, 0x9bb1000. One register of the display clock
    /// controller, which sets the gate bit when it starts.
    pub map GATE {
        /// Bit 4 lets the hardware gate the display clock.
        /// linux: DISP_CC_MISC_CMD.
        MISC_CMD: u32 = 0x0;
    }
}
/// Distance between clients.
pub const CLIENT_STRIDE: usize = 0x1000;
/// Bits of `SCC_CTRL`.
pub mod ctrl {
    /// Take the idle vote between frames.
    pub const SLEEP: u32 = 1 << 0;
    /// Change votes in the panic region instead of at once.
    pub const PANIC_REGION: u32 = 1 << 1;
    /// Take the busy vote on a panic signal.
    pub const ACTIVE_ON_PANIC: u32 = 1 << 3;
    /// Interface number of the writeback block.
    pub const WRITEBACK: u32 = 0xe << 4;
    /// Nothing connected.
    pub const NONE: u32 = 0xf << 4;
    /// Let this client gate the clock.
    pub const GATE: u32 = 1 << 8;
}
/// Bits of `SCC_OVERRIDE_CTRL`.
pub mod force {
    /// Take over the setup now.
    pub const UPDATE: u32 = 1 << 0;
    /// Reset the client.
    pub const RESET: u32 = 1 << 31;
}
/// Bits of `CTL_CESTA_FLUSH`. linux: sde_hw_ctl_cesta_flush.
pub mod flush {
    /// Hand over.
    pub const GO: u32 = 1 << 0;
    /// At least one vote rises.
    pub const UP: u32 = 1 << 1;
    /// Votes only fall.
    pub const DOWN: u32 = 2 << 1;
    /// The idle and the busy vote are the same.
    pub const FORCE: u32 = 3 << 1;
    /// The setup of the client changed.
    pub const SETUP: u32 = 1 << 16;
    /// Hold the frame until the votes have changed channels.
    pub const CHANNEL_WAIT: u32 = 1 << 30;
    /// Hold the frame until the client has its setup.
    pub const SETUP_WAIT: u32 = 1 << 31;
}
