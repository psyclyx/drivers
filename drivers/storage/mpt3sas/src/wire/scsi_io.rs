//! SCSI IO and task management (`mpi2_init.h`): the request header
//! `scsih_qcmd()` builds, the error reply `_scsih_io_done()` decodes, and
//! the decision it makes from it.

use hw::ByteSource;
use scsi::{Cdb, Direction, Lun, Status};

use super::{IocStatus, function, get8, get16, get32, put16, put32};

/// Bytes of the SCSI IO request header (up to the SGL).
pub const SCSI_IO_HEADER_BYTES: usize = super::sgl::SGL_OFFSET;
/// Bytes of `MPI2_SCSI_IO_REPLY`.
pub const SCSI_IO_REPLY_BYTES: usize = 0x28;
/// `SCSI_SENSE_BUFFERSIZE`: the sense buffer per request.
pub const SENSE_BYTES: usize = 96;

/// Request offsets (`MPI25_SCSI_IO_REQUEST`; MPI 2.0's differs only at
/// 0x10, `SGLFlags` for `DMAFlags`, both zero here).
pub mod off {
    /// `DevHandle`.
    pub const DEV_HANDLE: usize = 0x00;
    /// `SenseBufferLowAddress`.
    pub const SENSE_LOW: usize = 0x0c;
    /// `SenseBufferLength`.
    pub const SENSE_LENGTH: usize = 0x12;
    /// `SGLOffset0`.
    pub const SGL_OFFSET0: usize = 0x14;
    /// `DataLength`.
    pub const DATA_LENGTH: usize = 0x1c;
    /// `IoFlags`.
    pub const IO_FLAGS: usize = 0x24;
    /// `LUN`.
    pub const LUN: usize = 0x34;
    /// `Control`.
    pub const CONTROL: usize = 0x3c;
    /// `CDB`.
    pub const CDB: usize = 0x40;
}

/// `MPI2_SCSIIO_CONTROL_*`.
pub mod control {
    /// `MPI2_SCSIIO_CONTROL_NODATATRANSFER`.
    pub const NODATATRANSFER: u32 = 0x0000_0000;
    /// `MPI2_SCSIIO_CONTROL_WRITE`.
    pub const WRITE: u32 = 0x0100_0000;
    /// `MPI2_SCSIIO_CONTROL_READ`.
    pub const READ: u32 = 0x0200_0000;
    /// `MPI2_SCSIIO_CONTROL_DATADIRECTION_MASK`.
    pub const DATADIRECTION_MASK: u32 = 0x0300_0000;
    /// `MPI2_SCSIIO_CONTROL_SIMPLEQ`.
    pub const SIMPLEQ: u32 = 0x0000_0000;
    /// `MPI2_SCSIIO_CONTROL_TLR_ON`.
    pub const TLR_ON: u32 = 0x0000_0040;
}

/// `MPI2_SCSIIO_IOFLAGS_CDBLENGTH_MASK`.
pub const IOFLAGS_CDBLENGTH_MASK: u16 = 0x01ff;

/// One SCSI IO request's header fields (`scsih_qcmd()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScsiIo {
    /// `MPI2_FUNCTION_SCSI_IO_REQUEST`, or `RAID_SCSI_IO_PASSTHROUGH`
    /// for a RAID component.
    pub function: u8,
    /// The target's device handle.
    pub dev_handle: u16,
    /// The logical unit.
    pub lun: u64,
    /// The CDB (at most 16 bytes; 32-byte CDBs are not built).
    pub cdb: Cdb,
    /// Data direction.
    pub direction: Direction,
    /// `DataLength`.
    pub data_len: u32,
    /// `SenseBufferLowAddress` (the high half is IOC Init's).
    pub sense_low: u32,
    /// `MPI2_SCSIIO_CONTROL_TLR_ON` (transport layer retries).
    pub tlr: bool,
}

impl ScsiIo {
    /// `Control`: direction, simple queue tag, TLR.
    #[inline]
    #[must_use]
    pub const fn control(&self) -> u32 {
        let dir = match self.direction {
            Direction::In => control::READ,
            Direction::Out => control::WRITE,
            Direction::None => control::NODATATRANSFER,
        };
        dir | control::SIMPLEQ | if self.tlr { control::TLR_ON } else { 0 }
    }

    /// Write the header into `frame[..0x60]` (zeroing it first, as
    /// `memset(mpi_request, 0, ioc->request_sz)` does; the SGL is
    /// [`super::sgl::build`]'s).
    pub fn encode(&self, frame: &mut [u8]) {
        frame[..SCSI_IO_HEADER_BYTES].fill(0);
        put16(frame, off::DEV_HANDLE, self.dev_handle);
        frame[super::hdr::FUNCTION] = self.function;
        // linux: MPI2_SCSIIO_MSGFLAGS_SYSTEM_SENSE_ADDR (0)
        put32(frame, off::SENSE_LOW, self.sense_low);
        frame[off::SENSE_LENGTH] = SENSE_BYTES as u8;
        frame[off::SGL_OFFSET0] = (super::sgl::SGL_OFFSET / 4) as u8;
        put32(frame, off::DATA_LENGTH, self.data_len);
        put16(
            frame,
            off::IO_FLAGS,
            u16::from(self.cdb.len) & IOFLAGS_CDBLENGTH_MASK,
        );
        frame[off::LUN..off::LUN + 8].copy_from_slice(&Lun::from_u64(self.lun).0);
        put32(frame, off::CONTROL, self.control());
        let n = usize::from(self.cdb.len.min(16));
        frame[off::CDB..off::CDB + n].copy_from_slice(&self.cdb.bytes[..n]);
    }

    /// Decode a request header (for models).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let len = (get16(b, off::IO_FLAGS) & IOFLAGS_CDBLENGTH_MASK).min(16) as u8;
        let mut bytes = [0u8; 16];
        for (i, x) in bytes.iter_mut().enumerate().take(usize::from(len)) {
            *x = get8(b, off::CDB + i);
        }
        let ctl = get32(b, off::CONTROL);
        Self {
            function: get8(b, super::hdr::FUNCTION),
            dev_handle: get16(b, off::DEV_HANDLE),
            lun: Lun(b.array_at::<8>(off::LUN)).to_u64(),
            cdb: Cdb { bytes, len },
            direction: match ctl & control::DATADIRECTION_MASK {
                control::READ => Direction::In,
                control::WRITE => Direction::Out,
                _ => Direction::None,
            },
            data_len: get32(b, off::DATA_LENGTH),
            sense_low: get32(b, off::SENSE_LOW),
            tlr: ctl & control::TLR_ON != 0,
        }
    }
}

/// `MPI2_SCSI_STATE_*`.
pub mod state {
    /// `MPI2_SCSI_STATE_RESPONSE_INFO_VALID`.
    pub const RESPONSE_INFO_VALID: u8 = 0x10;
    /// `MPI2_SCSI_STATE_TERMINATED`.
    pub const TERMINATED: u8 = 0x08;
    /// `MPI2_SCSI_STATE_NO_SCSI_STATUS`.
    pub const NO_SCSI_STATUS: u8 = 0x04;
    /// `MPI2_SCSI_STATE_AUTOSENSE_FAILED`.
    pub const AUTOSENSE_FAILED: u8 = 0x02;
    /// `MPI2_SCSI_STATE_AUTOSENSE_VALID`.
    pub const AUTOSENSE_VALID: u8 = 0x01;
}

/// `MPI2_SCSITASKMGMT_RSP_INVALID_FRAME`.
pub const RSP_INVALID_FRAME: u8 = 0x02;
/// `IOC_LOGINFO_SATA_NCQ_FAIL_AFTER_ERR`.
pub const LOGINFO_SATA_NCQ_FAIL_AFTER_ERR: u32 = 0x3108_0000;
/// `VIRTUAL_IO_FAILED_RETRY`.
pub const LOGINFO_VIRTUAL_IO_FAILED_RETRY: u32 = 0x0101_0014;
/// The SATA log info `_scsih_io_done()` retries twice then offlines.
pub const LOGINFO_SATA_DEVICE_FAILED: u32 = 0x3111_0630;
/// `REPORT_LUNS`.
pub const REPORT_LUNS: u8 = 0xa0;

/// `MPI2_SCSI_IO_REPLY`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ScsiIoReply {
    /// `DevHandle`.
    pub dev_handle: u16,
    /// `SCSIStatus`.
    pub scsi_status: u8,
    /// `SCSIState` ([`state`]).
    pub scsi_state: u8,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `IOCLogInfo`.
    pub log_info: u32,
    /// `TransferCount`.
    pub transfer_count: u32,
    /// `SenseCount`.
    pub sense_count: u32,
    /// `ResponseInfo`.
    pub response_info: u32,
    /// `TaskTag`.
    pub task_tag: u16,
}

impl ScsiIoReply {
    /// Decode a reply frame.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            dev_handle: get16(b, 0x00),
            scsi_status: get8(b, 0x0c),
            scsi_state: get8(b, 0x0d),
            ioc_status: IocStatus(get16(b, 0x0e)),
            log_info: get32(b, 0x10),
            transfer_count: get32(b, 0x14),
            sense_count: get32(b, 0x18),
            response_info: get32(b, 0x1c),
            task_tag: get16(b, 0x20),
        }
    }

    /// Encode as an IOC would.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; SCSI_IO_REPLY_BYTES] {
        let mut b = [0u8; SCSI_IO_REPLY_BYTES];
        put16(&mut b, 0x00, self.dev_handle);
        b[0x02] = (SCSI_IO_REPLY_BYTES / 4) as u8;
        b[0x03] = function::SCSI_IO_REQUEST;
        b[0x0c] = self.scsi_status;
        b[0x0d] = self.scsi_state;
        put16(&mut b, 0x0e, self.ioc_status.0);
        put32(&mut b, 0x10, self.log_info);
        put32(&mut b, 0x14, self.transfer_count);
        put32(&mut b, 0x18, self.sense_count);
        put32(&mut b, 0x1c, self.response_info);
        put16(&mut b, 0x20, self.task_tag);
        b
    }
}

/// What a SCSI command's completion means to the mid-layer
/// (`scmd->result` as `_scsih_io_done()` sets it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Outcome {
    /// `DID_OK` with this SAM status; `sense` when the IOC wrote autosense
    /// data (`MPI2_SCSI_STATE_AUTOSENSE_VALID`).
    Done {
        /// SAM status.
        status: Status,
        /// Sense bytes are in the request's sense buffer.
        sense: bool,
    },
    /// `DID_NO_CONNECT`: the device is gone.
    NoConnect,
    /// `DID_RESET`: terminated by a reset or task management.
    Reset,
    /// `DID_SOFT_ERROR`: retry.
    SoftError,
    /// `DID_IMM_RETRY`: retry without counting it (an NCQ command aborted
    /// because another failed).
    ImmediateRetry,
    /// `CHECK CONDITION` with sense the driver made up (ILLEGAL REQUEST,
    /// INVALID COMMAND OPERATION CODE): a REPORT LUNS the target
    /// underran with nothing.
    InvalidOpcode,
}

impl Outcome {
    /// A success reply descriptor: no reply frame (`mpi_reply == NULL`).
    pub const GOOD: Self = Self::Done {
        status: Status::Good,
        sense: false,
    };

    /// Good status, nothing else.
    #[inline]
    #[must_use]
    pub const fn is_good(&self) -> bool {
        matches!(
            self,
            Self::Done {
                status: Status::Good,
                ..
            }
        )
    }

    /// `_scsih_io_done()`'s decision for an error reply. `underflow` is
    /// `scmd->underflow` (the least the mid-layer accepts), `opcode` the
    /// CDB's first byte.
    #[must_use]
    pub fn decide(r: &ScsiIoReply, underflow: u32, opcode: u8) -> Self {
        let st = r.scsi_state;
        let response_code = if st & state::RESPONSE_INFO_VALID != 0 {
            r.response_info as u8
        } else {
            0
        };
        let log_info = if r.ioc_status.log_info_available() {
            r.log_info
        } else {
            0
        };
        let xfer = r.transfer_count;
        let status = Status::from_raw(r.scsi_status);
        let sense = st & state::AUTOSENSE_VALID != 0;
        let mut ioc = r.ioc_status.code();
        if ioc == IocStatus::SCSI_DATA_UNDERRUN
            && xfer == 0
            && matches!(
                status,
                Status::Busy | Status::ReservationConflict | Status::TaskSetFull
            )
        {
            ioc = IocStatus::SUCCESS;
        }
        let done = Self::Done { status, sense };
        match ioc {
            IocStatus::BUSY | IocStatus::INSUFFICIENT_RESOURCES => Self::Done {
                status: Status::Busy,
                sense: false,
            },
            IocStatus::SCSI_DEVICE_NOT_THERE => Self::NoConnect,
            IocStatus::SCSI_IOC_TERMINATED => match log_info {
                LOGINFO_SATA_NCQ_FAIL_AFTER_ERR => Self::ImmediateRetry,
                LOGINFO_VIRTUAL_IO_FAILED_RETRY => Self::Reset,
                _ => Self::SoftError,
            },
            IocStatus::SCSI_TASK_TERMINATED | IocStatus::SCSI_EXT_TERMINATED => Self::Reset,
            IocStatus::SCSI_RESIDUAL_MISMATCH => {
                if xfer == 0 || underflow > xfer {
                    Self::SoftError
                } else {
                    done
                }
            }
            IocStatus::SCSI_DATA_UNDERRUN => {
                if sense {
                    done
                } else if xfer < underflow {
                    if status == Status::Busy {
                        Self::Done {
                            status: Status::Busy,
                            sense: false,
                        }
                    } else {
                        Self::SoftError
                    }
                } else if st & (state::AUTOSENSE_FAILED | state::NO_SCSI_STATUS) != 0 {
                    Self::SoftError
                } else if st & state::TERMINATED != 0 {
                    Self::Reset
                } else if xfer == 0 && opcode == REPORT_LUNS {
                    Self::InvalidOpcode
                } else {
                    done
                }
            }
            IocStatus::SCSI_DATA_OVERRUN | IocStatus::SCSI_RECOVERED_ERROR | IocStatus::SUCCESS => {
                if response_code == RSP_INVALID_FRAME
                    || st & (state::AUTOSENSE_FAILED | state::NO_SCSI_STATUS) != 0
                {
                    Self::SoftError
                } else if st & state::TERMINATED != 0 {
                    Self::Reset
                } else {
                    done
                }
            }
            _ => Self::SoftError,
        }
    }
}

/// `MPI2_SCSITASKMGMT_TASKTYPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TaskType {
    /// `ABORT_TASK` (`scsih_abort()`).
    AbortTask,
    /// `ABRT_TASK_SET`.
    AbortTaskSet,
    /// `TARGET_RESET` (`scsih_target_reset()`).
    TargetReset,
    /// `LOGICAL_UNIT_RESET` (`scsih_dev_reset()`).
    LogicalUnitReset,
    /// `QUERY_TASK`.
    QueryTask,
}

impl TaskType {
    /// The `TaskType` byte.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::AbortTask => 0x01,
            Self::AbortTaskSet => 0x02,
            Self::TargetReset => 0x03,
            Self::LogicalUnitReset => 0x05,
            Self::QueryTask => 0x07,
        }
    }
    /// From the byte.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Option<Self> {
        Some(match v {
            0x01 => Self::AbortTask,
            0x02 => Self::AbortTaskSet,
            0x03 => Self::TargetReset,
            0x05 => Self::LogicalUnitReset,
            0x07 => Self::QueryTask,
            _ => return None,
        })
    }
}

/// Bytes of `MPI2_SCSI_TASK_MANAGE_REQUEST`.
pub const TASK_MGMT_REQUEST_BYTES: usize = 0x34;
/// Bytes of `MPI2_SCSI_TASK_MANAGE_REPLY`.
pub const TASK_MGMT_REPLY_BYTES: usize = 0x1c;
/// `MPI2_SCSITASKMGMT_MSGFLAGS_LINK_RESET`: the target reset method for
/// SAS devices (`tr_method`).
pub const MSGFLAGS_LINK_RESET: u8 = 0x00;

/// A task management request (`mpt3sas_scsih_issue_tm()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskMgmt {
    /// The target.
    pub dev_handle: u16,
    /// What to do.
    pub task_type: TaskType,
    /// The logical unit.
    pub lun: u64,
    /// `TaskMID`: the request to abort or query (zero otherwise).
    pub task_mid: u16,
    /// `MsgFlags`: the reset method, for ABORT_TASK and QUERY_TASK.
    pub tr_method: u8,
}

impl TaskMgmt {
    /// Encode the request.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; TASK_MGMT_REQUEST_BYTES] {
        let mut b = [0u8; TASK_MGMT_REQUEST_BYTES];
        put16(&mut b, 0x00, self.dev_handle);
        b[0x03] = function::SCSI_TASK_MGMT;
        b[0x05] = self.task_type.raw();
        if matches!(self.task_type, TaskType::AbortTask | TaskType::QueryTask) {
            b[0x07] = self.tr_method;
        }
        b[0x0c..0x14].copy_from_slice(&Lun::from_u64(self.lun).0);
        put16(&mut b, 0x30, self.task_mid);
        b
    }

    /// Decode a request (for models).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        Some(Self {
            dev_handle: get16(b, 0x00),
            task_type: TaskType::from_raw(get8(b, 0x05))?,
            lun: Lun(b.array_at::<8>(0x0c)).to_u64(),
            task_mid: get16(b, 0x30),
            tr_method: get8(b, 0x07),
        })
    }
}

/// `MPI2_SCSITASKMGMT_RSP_TM_COMPLETE`.
pub const RSP_TM_COMPLETE: u8 = 0x00;
/// `MPI2_SCSITASKMGMT_RSP_TM_SUCCEEDED`.
pub const RSP_TM_SUCCEEDED: u8 = 0x08;

/// `MPI2_SCSI_TASK_MANAGE_REPLY`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TaskMgmtReply {
    /// `DevHandle`.
    pub dev_handle: u16,
    /// `ResponseCode` (`MPI2_SCSITASKMGMT_RSP_*`).
    pub response_code: u8,
    /// `TaskType`.
    pub task_type: u8,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `IOCLogInfo`.
    pub log_info: u32,
    /// `TerminationCount`: requests the IOC terminated.
    pub termination_count: u32,
    /// `ResponseInfo`.
    pub response_info: u32,
}

impl TaskMgmtReply {
    /// Decode a reply.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            dev_handle: get16(b, 0x00),
            response_code: get8(b, 0x04),
            task_type: get8(b, 0x05),
            ioc_status: IocStatus(get16(b, 0x0e)),
            log_info: get32(b, 0x10),
            termination_count: get32(b, 0x14),
            response_info: get32(b, 0x18),
        }
    }

    /// Encode as an IOC would.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; TASK_MGMT_REPLY_BYTES] {
        let mut b = [0u8; TASK_MGMT_REPLY_BYTES];
        put16(&mut b, 0x00, self.dev_handle);
        b[0x02] = (TASK_MGMT_REPLY_BYTES / 4) as u8;
        b[0x03] = function::SCSI_TASK_MGMT;
        b[0x04] = self.response_code;
        b[0x05] = self.task_type;
        put16(&mut b, 0x0e, self.ioc_status.0);
        put32(&mut b, 0x10, self.log_info);
        put32(&mut b, 0x14, self.termination_count);
        put32(&mut b, 0x18, self.response_info);
        b
    }

    /// The IOC accepted and carried out the request.
    #[inline]
    #[must_use]
    pub const fn succeeded(&self) -> bool {
        self.ioc_status.is_success()
            && matches!(self.response_code, RSP_TM_COMPLETE | RSP_TM_SUCCEEDED)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use scsi::Command;
    use std::vec;

    #[test]
    fn header_offsets() {
        let c = Command::read10(0x1234, 8, false, 512);
        let io = ScsiIo {
            function: function::SCSI_IO_REQUEST,
            dev_handle: 0x0009,
            lun: 1,
            cdb: c.cdb,
            direction: c.direction,
            data_len: c.data_len,
            sense_low: 0xdead_b000,
            tlr: false,
        };
        let mut f = [0xffu8; 128];
        io.encode(&mut f);
        assert_eq!(&f[0..4], &[0x09, 0x00, 0x00, 0x00]);
        assert_eq!(&f[0x0c..0x10], &0xdead_b000u32.to_le_bytes());
        assert_eq!(f[0x12], 96);
        assert_eq!(f[0x14], 0x18);
        assert_eq!(&f[0x1c..0x20], &4096u32.to_le_bytes());
        assert_eq!(&f[0x24..0x26], &[10, 0]);
        assert_eq!(&f[0x34..0x3c], &[0, 1, 0, 0, 0, 0, 0, 0]);
        assert_eq!(&f[0x3c..0x40], &control::READ.to_le_bytes());
        assert_eq!(f[0x40], 0x28);
        // The SGL area is the SGL builder's: untouched.
        assert_eq!(f[0x60], 0xff);
        assert_eq!(ScsiIo::parse(&f[..]), io);
    }

    #[test]
    fn linux_decisions() {
        let r = |ioc: IocStatus, st: u8, scsi: u8, xfer: u32| ScsiIoReply {
            ioc_status: ioc,
            scsi_state: st,
            scsi_status: scsi,
            transfer_count: xfer,
            ..ScsiIoReply::default()
        };
        let cc = Status::CheckCondition.raw();
        assert_eq!(
            Outcome::decide(
                &r(IocStatus::SUCCESS, state::AUTOSENSE_VALID, cc, 0),
                0,
                0x28
            ),
            Outcome::Done {
                status: Status::CheckCondition,
                sense: true
            }
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_DEVICE_NOT_THERE, 0, 0, 0), 0, 0),
            Outcome::NoConnect
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_TASK_TERMINATED, 0, 0, 0), 0, 0),
            Outcome::Reset
        );
        // An underrun with BUSY and nothing moved is a plain BUSY.
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_DATA_UNDERRUN, 0, 0x08, 0), 0, 0),
            Outcome::Done {
                status: Status::Busy,
                sense: false
            }
        );
        // A short read above the underflow is fine.
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_DATA_UNDERRUN, 0, 0, 100), 50, 0x12),
            Outcome::GOOD
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_DATA_UNDERRUN, 0, 0, 10), 50, 0x12),
            Outcome::SoftError
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SCSI_DATA_UNDERRUN, 0, 0, 0), 0, REPORT_LUNS),
            Outcome::InvalidOpcode
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SUCCESS, state::NO_SCSI_STATUS, 0, 0), 0, 0),
            Outcome::SoftError
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::SUCCESS, state::TERMINATED, 0, 0), 0, 0),
            Outcome::Reset
        );
        let mut ncq = r(IocStatus(0x804b), 0, 0, 0);
        ncq.log_info = LOGINFO_SATA_NCQ_FAIL_AFTER_ERR;
        assert_eq!(Outcome::decide(&ncq, 0, 0), Outcome::ImmediateRetry);
        ncq.ioc_status = IocStatus(0x004b);
        assert_eq!(
            Outcome::decide(&ncq, 0, 0),
            Outcome::SoftError,
            "log info not flagged"
        );
        assert_eq!(
            Outcome::decide(&r(IocStatus::INSUFFICIENT_RESOURCES, 0, 0, 0), 0, 0),
            Outcome::Done {
                status: Status::Busy,
                sense: false
            }
        );
    }

    #[test]
    fn task_mgmt_layout() {
        let t = TaskMgmt {
            dev_handle: 0x0a,
            task_type: TaskType::AbortTask,
            lun: 0,
            task_mid: 0x33,
            tr_method: MSGFLAGS_LINK_RESET,
        };
        let b = t.to_bytes();
        assert_eq!(b[3], function::SCSI_TASK_MGMT);
        assert_eq!(b[5], 1);
        assert_eq!(&b[0x30..0x32], &[0x33, 0]);
        assert_eq!(TaskMgmt::parse(&b[..]), Some(t));
        let rep = TaskMgmtReply {
            response_code: RSP_TM_COMPLETE,
            termination_count: 1,
            ..TaskMgmtReply::default()
        };
        assert!(TaskMgmtReply::parse(&rep.to_bytes()[..]).succeeded());
    }

    proptest! {
        #[test]
        fn reply_round_trips(h in any::<u16>(), s in any::<u8>(), st in any::<u8>(), ioc in any::<u16>(),
                             li in any::<u32>(), x in any::<u32>(), sc in any::<u32>()) {
            let r = ScsiIoReply { dev_handle: h, scsi_status: s, scsi_state: st, ioc_status: IocStatus(ioc),
                                  log_info: li, transfer_count: x, sense_count: sc, ..ScsiIoReply::default() };
            prop_assert_eq!(ScsiIoReply::parse(&r.to_bytes()[..]), r);
        }

        #[test]
        fn decide_is_total(h in any::<u16>(), s in any::<u8>(), st in any::<u8>(), ioc in any::<u16>(),
                           li in any::<u32>(), x in any::<u32>(), u in any::<u32>(), op in any::<u8>()) {
            let r = ScsiIoReply { dev_handle: h, scsi_status: s, scsi_state: st, ioc_status: IocStatus(ioc),
                                  log_info: li, transfer_count: x, ..ScsiIoReply::default() };
            // Success with a clean state and the GOOD status is always good.
            let o = Outcome::decide(&r, u, op);
            if IocStatus(ioc).is_success() && st == 0 && s == 0 {
                prop_assert!(o.is_good());
            }
        }

        #[test]
        fn header_round_trips(h in any::<u16>(), lun in 0u64..256, len in prop::sample::select(vec![6u8, 10, 12, 16]),
                              cdb in any::<[u8; 16]>(), dir in 0u8..3, dl in any::<u32>(), sl in any::<u32>(), tlr in any::<bool>()) {
            let mut bytes = [0u8; 16];
            bytes[..len as usize].copy_from_slice(&cdb[..len as usize]);
            let io = ScsiIo {
                function: function::SCSI_IO_REQUEST, dev_handle: h, lun, cdb: Cdb { bytes, len },
                direction: [Direction::None, Direction::In, Direction::Out][dir as usize],
                data_len: dl, sense_low: sl, tlr,
            };
            let mut f = [0u8; 0x60];
            io.encode(&mut f);
            prop_assert_eq!(ScsiIo::parse(&f[..]), io);
        }
    }
}
