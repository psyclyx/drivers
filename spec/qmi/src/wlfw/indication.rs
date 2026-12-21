//! Unsolicited firmware events. linux: icnss2/qmi.c indication handlers
//! and cnss_utils/wlan_firmware_service_v01.c.
use super::{file::check_cal, get_string, id, number, put_string};
use crate::{Builder, Header, Kind, Message, ServiceError, ServiceResult};

/// Optional hang information in firmware-owned shared memory.
/// Consumers must check both fields against the host-provided carveout.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Diagnostic {
    /// Byte offset in shared memory.
    pub offset: Option<u32>,
    /// Diagnostic length in bytes.
    pub length: Option<u16>,
}

impl Diagnostic {
    pub(crate) fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        if let Some(offset) = self.offset {
            w.u32(0x10, offset)?;
        }
        if let Some(length) = self.length {
            w.u16(0x11, length)?;
        }
        Ok(())
    }
    pub(crate) fn decode(msg: Message<'_>) -> ServiceResult<Self> {
        msg.validate(&[], &[0x10, 0x11])?;
        Ok(Self {
            offset: number(msg, 0x10, u32::from_le_bytes)?,
            length: number(msg, 0x11, u16::from_le_bytes)?,
        })
    }
}

/// Pin connection test results.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Pins {
    /// Power pins.
    pub power: Option<u32>,
    /// PHY I/O pins.
    pub phy: Option<u32>,
    /// RF pins.
    pub rf: Option<u32>,
}

/// Details of an impending firmware subsystem restart.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Restart<'a> {
    /// Firmware reason code.
    pub cause: Option<u8>,
    /// Subsystem requesting the restart.
    pub subsystem: Option<u8>,
    /// Source line.
    pub line: Option<u16>,
    /// Firmware routine name.
    pub function: Option<&'a [u8]>,
}

/// Asynchronous event. Firmware ready and MSA ready can arrive before
/// a response to a command sent during initialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Indication<'a> {
    /// Wireless subsystem operational.
    Ready,
    /// Shared memory initialized.
    MsaReady(Diagnostic),
    /// Firmware memory initialized.
    MemoryReady,
    /// Initialization complete.
    InitDone(Diagnostic),
    /// Pin connection test results.
    Pins(Pins),
    /// Acknowledge the requested restart after quiescing clients.
    Restart(Restart<'a>),
    /// Crystal oscillator calibration byte.
    Xo(u8),
    /// Firmware requests calibration at a temperature index.
    Download {
        /// Temperature index.
        file: u32,
        /// File size hint.
        size: Option<u32>,
        /// Optional firmware location selector.
        location: Option<u32>,
    },
    /// New calibration data available to fetch.
    Update {
        /// Temperature index.
        file: u32,
        /// Expected file size.
        size: u32,
        /// Optional firmware location selector.
        location: Option<u32>,
    },
    /// Firmware finished calibration with an optional upload size.
    Calibrated(Option<u64>),
}
impl<'a> Indication<'a> {
    /// Service message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Ready => id::FW_READY,
            Self::MsaReady(_) => id::MSA_READY_IND,
            Self::MemoryReady => id::FW_MEM_READY,
            Self::InitDone(_) => id::FW_INIT_DONE,
            Self::Pins(_) => id::PIN_CONNECT_RESULT,
            Self::Restart(_) => id::REJUVENATE,
            Self::Xo(_) => id::XO_CAL,
            Self::Download { .. } => id::INITIATE_CAL_DOWNLOAD,
            Self::Update { .. } => id::INITIATE_CAL_UPDATE,
            Self::Calibrated(_) => id::CAL_DONE,
        }
    }
    /// Encode the full datagram including the QMI header.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(self.id())
            },
        )?;
        match self {
            Self::Ready | Self::MemoryReady => {}
            Self::MsaReady(d) | Self::InitDone(d) => d.encode(&mut w)?,
            Self::Pins(p) => {
                for (tag, v) in [(0x10, p.power), (0x11, p.phy), (0x12, p.rf)] {
                    if let Some(v) = v {
                        w.u32(tag, v)?;
                    }
                }
            }
            Self::Restart(r) => {
                if let Some(v) = r.cause {
                    w.u8(0x10, v)?;
                }
                if let Some(v) = r.subsystem {
                    w.u8(0x11, v)?;
                }
                if let Some(v) = r.line {
                    w.u16(0x12, v)?;
                }
                put_string(&mut w, 0x13, r.function, 128)?;
            }
            Self::Xo(xo) => w.u8(1, xo)?,
            Self::Download {
                file,
                size,
                location,
            } => {
                check_cal(file)?;
                w.u32(1, file)?;
                if let Some(v) = size {
                    w.u32(0x10, v)?;
                }
                if let Some(v) = location {
                    w.u32(0x11, v)?;
                }
            }
            Self::Update {
                file,
                size,
                location,
            } => {
                check_cal(file)?;
                w.u32(1, file)?;
                w.u32(2, size)?;
                if let Some(v) = location {
                    w.u32(0x10, v)?;
                }
            }
            Self::Calibrated(size) => {
                if let Some(v) = size {
                    w.u64(0x10, v)?;
                }
            }
        }
        Ok(w.finish()?)
    }
    /// Decode a firmware event including optional extensions.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        if msg.header.kind != Kind::Indication {
            return Err(ServiceError::Unexpected(msg.header));
        }
        Ok(match msg.header.id {
            id::FW_READY | id::FW_MEM_READY => {
                msg.validate(&[], &[])?;
                if msg.header.id == id::FW_READY {
                    Self::Ready
                } else {
                    Self::MemoryReady
                }
            }
            id::MSA_READY_IND => Self::MsaReady(Diagnostic::decode(msg)?),
            id::FW_INIT_DONE => Self::InitDone(Diagnostic::decode(msg)?),
            id::PIN_CONNECT_RESULT => {
                msg.validate(&[], &[0x10, 0x11, 0x12])?;
                Self::Pins(Pins {
                    power: number(msg, 0x10, u32::from_le_bytes)?,
                    phy: number(msg, 0x11, u32::from_le_bytes)?,
                    rf: number(msg, 0x12, u32::from_le_bytes)?,
                })
            }
            id::REJUVENATE => {
                msg.validate(&[], &[0x10, 0x11, 0x12, 0x13])?;
                Self::Restart(Restart {
                    cause: number(msg, 0x10, u8::from_le_bytes)?,
                    subsystem: number(msg, 0x11, u8::from_le_bytes)?,
                    line: number(msg, 0x12, u16::from_le_bytes)?,
                    function: get_string(msg, 0x13, 128)?,
                })
            }
            id::XO_CAL => {
                msg.validate(&[1], &[])?;
                Self::Xo(msg.u8(1)?)
            }
            id::INITIATE_CAL_DOWNLOAD => {
                msg.validate(&[1], &[0x10, 0x11])?;
                let file = msg.u32(1)?;
                check_cal(file)?;
                Self::Download {
                    file,
                    size: number(msg, 0x10, u32::from_le_bytes)?,
                    location: number(msg, 0x11, u32::from_le_bytes)?,
                }
            }
            id::INITIATE_CAL_UPDATE => {
                msg.validate(&[1, 2], &[0x10])?;
                let file = msg.u32(1)?;
                check_cal(file)?;
                Self::Update {
                    file,
                    size: msg.u32(2)?,
                    location: number(msg, 0x10, u32::from_le_bytes)?,
                }
            }
            id::CAL_DONE => {
                msg.validate(&[], &[0x10])?;
                Self::Calibrated(number(msg, 0x10, u64::from_le_bytes)?)
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
