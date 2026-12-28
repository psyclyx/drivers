//! linux: drivers/soc/qcom/rpmh-rsc.c. The maps carry the version 3
//! offsets. [`Layout`] holds the ones that differ in version 2.
use hw::Reg;
hw::regs! {
    /// DRV window.
    pub map RSC {
        /// Version.
        RSC_DRV_ID: u32 = 0x00, unordered;
        /// Bit 24: the block can run power states by itself.
        DRV_SOLVER_CONFIG: u32 = 0x04, unordered;
        /// TCS and command counts.
        DRV_PRNT_CHLD_CONFIG: u32 = 0x0c, unordered;
        /// Next wakeup, high half and valid bit.
        RSC_DRV_CTL_TCS_DATA_HI: u32 = 0x38, unordered;
        /// Next wakeup, low half.
        RSC_DRV_CTL_TCS_DATA_LO: u32 = 0x40, unordered;
        /// Sequencer activity.
        RSC_DRV_CHN_SEQ_BUSY: u32 = 0x464, unordered;
        /// Sequencer position.
        RSC_DRV_CHN_SEQ_PC: u32 = 0x468, unordered;
        /// Triggered TCSes of both channels.
        RSC_DRV_CHN_TCS_TRIGGER: u32 = 0x490, unordered;
        /// Finished TCSes of both channels.
        RSC_DRV_CHN_TCS_COMPLETE: u32 = 0x494, unordered;
        /// Requested channel.
        RSC_DRV_CHN_UPDATE: u32 = 0x498, unordered;
        /// Channel in use.
        RSC_DRV_CHN_BUSY: u32 = 0x49c, unordered;
        /// Hardware channel enable.
        RSC_DRV_CHN_EN: u32 = 0x4a0, unordered;
    }
}
hw::regs! {
    /// TCS window of a version 3 block at the default distance.
    pub map TCS {
        /// Completion interrupt per TCS.
        RSC_DRV_IRQ_ENABLE: u32 = 0x00, unordered;
        /// Completed TCSes.
        RSC_DRV_IRQ_STATUS: u32 = 0x04, unordered;
        /// Write one to clear.
        RSC_DRV_IRQ_CLEAR: u32 = 0x08, unordered;
        /// Commands that need an answer before the next starts.
        RSC_DRV_CMD_WAIT_FOR_CMPL: u32 = 0x20, array(20, 0x2a0), unordered;
        /// Mode and trigger.
        RSC_DRV_CONTROL: u32 = 0x24, array(20, 0x2a0), unordered;
        /// Idle when not zero.
        RSC_DRV_STATUS: u32 = 0x28, array(20, 0x2a0), unordered;
        /// Commands to send.
        RSC_DRV_CMD_ENABLE: u32 = 0x2c, array(20, 0x2a0), unordered;
        /// Header of command 0.
        RSC_DRV_CMD_MSGID: u32 = 0x34, array(20, 0x2a0), unordered;
        /// Address of command 0.
        RSC_DRV_CMD_ADDR: u32 = 0x38, array(20, 0x2a0), unordered;
        /// Value of command 0.
        RSC_DRV_CMD_DATA: u32 = 0x3c, array(20, 0x2a0), unordered;
        /// Progress of command 0.
        RSC_DRV_CMD_STATUS: u32 = 0x40, array(20, 0x2a0), unordered;
        /// Answer to command 0.
        RSC_DRV_CMD_RESP_DATA: u32 = 0x44, array(20, 0x2a0), unordered;
    }
}
hw::bitfield! {
    /// linux: DRV_NUM_TCS_MASK, DRV_NCPT_MASK.
    pub struct ChildConfig(u32) {
        /// TCSes of DRV 0. DRV 1 and 2 follow in steps of six bits.
        TCS0: [0..6],
        /// TCSes of DRV 1.
        TCS1: [6..12],
        /// TCSes of DRV 2.
        TCS2: [12..18],
        /// Commands in each TCS.
        NCPT: [27..32],
    }
}
/// linux: DRV_HW_SOLVER_MASK.
pub const HW_SOLVER: u32 = 1 << 24;
/// linux: TCS_AMC_MODE_ENABLE.
pub const TCS_AMC_MODE_ENABLE: u32 = 1 << 16;
/// linux: TCS_AMC_MODE_TRIGGER.
pub const TCS_AMC_MODE_TRIGGER: u32 = 1 << 24;
/// linux: CMD_MSGID_LEN.
pub const CMD_MSGID_LEN: u32 = 8;
/// linux: CMD_MSGID_RESP_REQ.
pub const CMD_MSGID_RESP_REQ: u32 = 1 << 8;
/// linux: CMD_MSGID_WRITE.
pub const CMD_MSGID_WRITE: u32 = 1 << 16;
/// linux: CMD_STATUS_ISSUED.
pub const CMD_STATUS_ISSUED: u32 = 1 << 8;
/// linux: CMD_STATUS_COMPL.
pub const CMD_STATUS_COMPL: u32 = 1 << 16;
/// linux: CH_CLEAR_STATUS.
pub const CH_CLEAR_STATUS: u32 = 1 << 31;
/// linux: RSC_DRV_CTL_TCS_DATA_HI_VALID.
pub const WAKEUP_VALID: u32 = 1 << 31;
/// linux: RSC_DRV_CTL_TCS_DATA_HI_MASK.
pub const WAKEUP_HI: u32 = 0x00ff_ffff;

/// Offsets inside one TCS. linux: rpmh_rsc_reg_offset_ver_2_7 and
/// rpmh_rsc_reg_offset_ver_3_0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Distance of TCSes unless the platform gives another.
    pub distance: usize,
    /// Distance of commands.
    pub command: usize,
    /// First of wait, control, status and enable.
    wait: usize,
    /// First of header, address, value, status and answer.
    header: usize,
}
/// One of the registers a TCS has once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Tcs {
    /// [`RSC_DRV_CMD_WAIT_FOR_CMPL`].
    Wait,
    /// [`RSC_DRV_CONTROL`].
    Control,
    /// [`RSC_DRV_STATUS`].
    Status,
    /// [`RSC_DRV_CMD_ENABLE`].
    Enable,
}
/// One of the registers a TCS has per command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cmd {
    /// [`RSC_DRV_CMD_MSGID`].
    Header,
    /// [`RSC_DRV_CMD_ADDR`].
    Addr,
    /// [`RSC_DRV_CMD_DATA`].
    Data,
    /// [`RSC_DRV_CMD_STATUS`].
    Status,
    /// [`RSC_DRV_CMD_RESP_DATA`].
    Response,
}
impl Layout {
    /// Versions before 3.
    pub const V2: Self = Self {
        distance: 672,
        command: 20,
        wait: 0x10,
        header: 0x30,
    };
    /// Version 3 and later.
    pub const V3: Self = Self {
        distance: 672,
        command: 24,
        wait: 0x20,
        header: 0x34,
    };
    /// Layout for an identification register.
    pub const fn of(id: u32) -> Self {
        if id >> 16 & 0xff >= 3 {
            Self::V3
        } else {
            Self::V2
        }
    }
    /// Offset of a register in the first TCS.
    #[inline]
    pub const fn tcs(self, r: Tcs) -> Reg<u32> {
        Reg::new(self.wait + r as usize * 4)
    }
    /// Offset of a register of command `n` in the first TCS.
    #[inline]
    pub const fn cmd(self, r: Cmd, n: usize) -> Reg<u32> {
        Reg::new(self.header + r as usize * 4 + n * self.command)
    }
}
