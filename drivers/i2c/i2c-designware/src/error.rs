//! Everything that can go wrong, as data.
//!
//! Linux turns a DesignWare transfer's outcome into an errno in
//! `__i2c_dw_xfer_one_part` and `i2c_dw_handle_tx_abort`; here each
//! outcome is a variant carrying what the hardware said, and
//! [`i2c::BusError::bus_kind`] gives the I2C fault class a client driver
//! sees (through [`i2c::FaultKind`]).

use i2c::{ErrorKind, FaultKind};

use crate::abort::AbortSource;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `IC_STATUS.ACTIVITY` to clear before a transfer
        /// (`i2c_dw_wait_bus_not_busy`).
        BusIdle => "the bus to go idle",
        /// The transfer to complete (`adapter.timeout`, `i2c_dw_wait_transfer`).
        Transfer => "the transfer to complete",
        /// `IC_STATUS.MASTER_ACTIVITY` to clear after `STOP_DET`
        /// (`i2c_dw_is_controller_active`).
        ControllerIdle => "the controller to go idle after STOP",
        /// `IC_ENABLE.ABORT` to self-clear (`__i2c_dw_disable`).
        Abort => "IC_ENABLE.ABORT to clear",
        /// `IC_ENABLE_STATUS.IC_EN` to clear (`__i2c_dw_disable`'s loop).
        Disable => "the controller to disable",
        /// `IC_ENABLE.SDA_STUCK_RECOVERY_ENABLE` to self-clear.
        SdaRecovery => "SDA stuck recovery to finish",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A bus speed other than 100 kHz, 400 kHz, 1 MHz or 3.4 MHz
        /// (`i2c_dw_validate_speed`).
        BusSpeed(u32) => "{} Hz is unsupported, only 100kHz, 400kHz, 1MHz and 3.4MHz are supported",
        /// A zero-length message (`I2C_AQ_NO_ZERO_LEN`); `index` is the message.
        ZeroLength { index: usize } => "message {index} has zero length",
        /// A message to another address than its predecessor in the same
        /// transaction ("invalid target address", `i2c_dw_msg_is_valid`).
        AddressChange { index: usize } => "message {index}: invalid target address",
        /// Two consecutive messages in the same direction on a controller that
        /// cannot hold the bus with an empty FIFO ("cannot emit RESTART");
        /// `index` is the second.
        NoRestart { index: usize } => "message {index}: cannot emit RESTART",
        /// A buffer is too short for its purpose (an `I2C_M_RECV_LEN` read
        /// without room for the count byte and PEC).
        BufferTooSmall { need: usize, have: usize } => "buffer too small ({have} bytes, need {need})",
    }
    /// What the controller or this driver does not do.
    pub enum Unsupported {
        /// `IC_COMP_TYPE` is not `DW_IC_COMP_TYPE_VALUE` in any access mode
        /// ("Unknown Synopsys component type", `-ENODEV`).
        ComponentType(u32) => "Unknown Synopsys component type: {:#010x}",
        /// `IC_COMP_TYPE` reads byte-swapped: the registers need
        /// `dw_reg_read_swab`. Wrap the region in [`crate::access::Swab`] and
        /// attach again.
        ByteSwapped => "registers are byte-swapped (use access::Swab)",
        /// `IC_COMP_TYPE` reads `0x0140`: the registers are 16 bits wide
        /// (`dw_reg_read_word`). Wrap the region in [`crate::access::Word16`]
        /// and attach again.
        WordAccess => "registers are 16-bit (use access::Word16)",
        /// `MODEL_AMD_NAVI_GPU`: Linux drives these through
        /// `amd_i2c_dw_xfer_quirk`, which this driver does not implement.
        AmdNaviTransfer => "AMD NAVI GPU transfer quirk",
    }
    /// How the controller said a transfer failed.
    pub enum Fault {
        /// The controller aborted the transfer (`TX_ABRT`); the decoded
        /// `IC_TX_ABRT_SOURCE` says why (`i2c_dw_handle_tx_abort`).
        Abort(AbortSource) => "transfer aborted: {}",
        /// `STOP_DET` while a read or write was still in progress ("spurious
        /// STOP detected").
        SpuriousStop => "spurious STOP detected",
        /// The transfer ended with messages not fully queued or drained
        /// ("transfer terminated early - interrupt latency too high?").
        Incomplete => "transfer terminated early - interrupt latency too high?",
        /// An `I2C_M_RECV_LEN` block length that does not fit the caller's
        /// read buffer (`len` bytes needed: count byte, data, PEC). The bus
        /// transaction was finished the way Linux finishes an invalid
        /// length (one more byte, STOP).
        BlockOverflow { len: usize } => "block of {len} bytes does not fit the read buffer",
        /// SDA is stuck low and the controller's SDA-stuck recovery did not
        /// release it (`IC_STATUS.SDA_STUCK_NOT_RECOVERED`). The caller's
        /// GPIO recovery (`i2c_generic_scl_recovery`) is the next step.
        BusStuck => "SDA stuck low, controller recovery failed",
    }
}

impl FaultKind for Fault {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Fault::Abort(src) => src.kind(),
            Fault::SpuriousStop | Fault::Incomplete => ErrorKind::Io,
            Fault::BlockOverflow { .. } => ErrorKind::Overflow,
            Fault::BusStuck => ErrorKind::Busy,
        }
    }
}
