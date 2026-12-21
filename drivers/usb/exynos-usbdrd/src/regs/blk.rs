//! USB link block control and remote wake assist.
//! linux: `exynos-usb-blkcon-sfr.h`.

hw::regs! {
    /// USB link block control and remote wake assist.
    pub map BLKCON {
        /// Block ID, including USB2 and USB3 PHY IDs.
        VERSION: u32 = 0x000, unordered;
        /// Link gating, bus filtering and PIPE emulation.
        LINKCTRL: LinkCtrl = 0x004, unordered;
        /// Link reset and PIPE clock source.
        LINK_CLKRST: Clock = 0x00c, unordered;
        /// Session indication to the UTMI link.
        UTMI_CTRL: Utmi = 0x010, unordered;
        /// High-speed wake assist enable.
        REWA_CTL: Rewa = 0x050, unordered;
        /// Interrupt and power request masks.
        HSREWA_INTR: Masks = 0x054, unordered;
        /// Wake handoff and retention status.
        HSREWA_CTL: Wake = 0x058, unordered;
        /// Host K timeout count.
        HSREWA_REFTO: u32 = 0x05c, unordered;
        /// Host K delay count.
        HSREWA_HSTK: u32 = 0x060, unordered;
        /// Retention and connection events.
        HSREWA_INT1_EVNT: Events = 0x068, unordered;
        /// One mask bit per retention event.
        HSREWA_INT1_EVNT_MSK: u32 = 0x06c, unordered;
        /// SuperSpeed LFPS wake assist.
        U3REWA_CTRL: Wake3 = 0x070, unordered;
        /// LFPS response timeout count.
        U3REWA_LMT_CNT: u32 = 0x074, unordered;
        /// Low half of the link logic trace.
        LINK_DEBUG_L: u32 = 0x084, unordered;
        /// High half of the link logic trace.
        LINK_DEBUG_H: u32 = 0x088, unordered;
        /// Resistance tune selection and line monitors.
        HSP_MISC: Misc = 0x114, unordered;
    }
}
hw::bitfield! {
    /// Link gating, bus filtering and PIPE emulation.
    pub struct LinkCtrl(u32) {
        BUS_FILTER_BYPASS: [4..8],
        FORCE_QACT: [8],
        DIS_BVALID_QACT: [9],
        DIS_VBUSVALID_QACT: [10],
        DIS_ID0_QACT: [11],
        DIS_LINKGATE_QACT: [12],
        FORCE_PIPE_EN: [16],
        FORCE_PHYSTATUS: [17],
        FORCE_RXELECIDLE: [18],
    }
}
hw::bitfield! {
    /// Link reset and PIPE clock source.
    pub struct Clock(u32) {
        LINK_SW_RST: [0],
        LINK_PCLK_SEL: [1],
    }
}
hw::bitfield! {
    /// Session indication to the UTMI link.
    pub struct Utmi(u32) {
        FORCE_BVALID: [0],
        FORCE_VBUSVALID: [1],
    }
}
hw::bitfield! {
    /// High-speed wake assist enable.
    pub struct Rewa(u32) {
        HSREWA_EN: [0],
    }
}
hw::bitfield! {
    /// Interrupt and power request masks.
    pub struct Masks(u32) {
        WAKEUP_INTR_MASK: [0],
        EVENT_INTR_MASK: [4],
        TIMEOUT_INTR_MASK: [8],
        WAKEUP_REQ_MASK: [12],
    }
}
hw::bitfield! {
    /// Wake handoff and retention status.
    pub struct Wake(u32) {
        HS_REWA_DONE: [0],
        HS_REWA_ERROR: [4],
        HS_SYS_VALID: [16],
        HS_LINK_READY: [20],
        DPDM_MON_SEL: [24],
        DIG_BYPASS_CON_EN: [28],
    }
}
hw::bitfield! {
    /// Retention and connection events.
    pub struct Events(u32) {
        RET_EN: [0],
        RET_DIS: [1],
        BYPASS_DIS: [2],
        DISCON: [16],
        ERR_DEV_K: [17],
        ERR_SUS: [18],
    }
}
hw::bitfield! {
    /// SuperSpeed LFPS wake assist.
    pub struct Wake3(u32) {
        U3REWA_BLK_EN: [0],
        OVERLAP_LFPS: [1],
        CHECK_U3: [2],
        SYS_WAKEUP_INTR_MASK: [24],
        SYS_WAKEUP_INTR: [28],
    }
}
hw::bitfield! {
    /// Resistance tune selection and line monitors.
    pub struct Misc(u32) {
        SEL_RES_TUNE_MUX: [0..2],
        SET_REQ_IN2: [4],
        SET_ACK_IN2: [5],
        SET_REQ_IN1: [6],
        SET_ACK_IN1: [7],
        FSVPLUS: [12],
        FSVMINUS: [13],
        FSVP_OUT_EN: [14],
        FSVM_OUT_EN: [15],
    }
}
