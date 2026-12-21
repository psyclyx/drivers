//! WCN firmware service requests. linux: icnss2/qmi.c wlfw_*_send_sync_msg
//! and ath10k/qmi.c ath10k_qmi_host_cap_send_sync.
use super::{
    Calibration, DeviceMemory, Fragment, boolean, file::check_cal, get_string, id, number,
    put_flag, put_string,
};
use crate::{Builder, Error, Header, Kind, Message, ServiceError, ServiceResult};

/// Firmware indications to register. An absent field leaves that
/// subscription unchanged. A present false value disables it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Registration {
    /// Firmware ready.
    pub ready: Option<bool>,
    /// Calibration data requests.
    pub download: Option<bool>,
    /// Calibration data available.
    pub update: Option<bool>,
    /// Shared memory ready.
    pub msa: Option<bool>,
    /// Pin test results.
    pub pins: Option<bool>,
    /// Kernel or daemon client identifier.
    pub client: Option<u32>,
    /// Shared memory requests.
    pub request_memory: Option<bool>,
    /// Firmware memory ready.
    pub memory_ready: Option<bool>,
    /// Firmware initialization complete.
    pub init_done: Option<bool>,
    /// Rejuvenation event mask.
    pub restart: Option<u32>,
    /// Crystal oscillator calibration.
    pub xo: Option<bool>,
    /// Calibration complete.
    pub calibrated: Option<bool>,
}
impl Registration {
    fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        put_flag(w, 0x10, self.ready)?;
        put_flag(w, 0x11, self.download)?;
        put_flag(w, 0x12, self.update)?;
        put_flag(w, 0x13, self.msa)?;
        put_flag(w, 0x14, self.pins)?;
        if let Some(v) = self.client {
            w.u32(0x15, v)?;
        }
        put_flag(w, 0x16, self.request_memory)?;
        put_flag(w, 0x17, self.memory_ready)?;
        put_flag(w, 0x18, self.init_done)?;
        if let Some(v) = self.restart {
            w.u32(0x19, v)?;
        }
        put_flag(w, 0x1a, self.xo)?;
        put_flag(w, 0x1b, self.calibrated)?;
        Ok(())
    }
    fn decode(msg: Message<'_>) -> ServiceResult<Self> {
        msg.validate(
            &[],
            &[
                0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b,
            ],
        )?;
        Ok(Self {
            ready: boolean(msg, 0x10)?,
            download: boolean(msg, 0x11)?,
            update: boolean(msg, 0x12)?,
            msa: boolean(msg, 0x13)?,
            pins: boolean(msg, 0x14)?,
            client: number(msg, 0x15, u32::from_le_bytes)?,
            request_memory: boolean(msg, 0x16)?,
            memory_ready: boolean(msg, 0x17)?,
            init_done: boolean(msg, 0x18)?,
            restart: number(msg, 0x19, u32::from_le_bytes)?,
            xo: boolean(msg, 0x1a)?,
            calibrated: boolean(msg, 0x1b)?,
        })
    }
}

/// Host capability tag 0x10 has two wire widths in use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clients {
    /// Standard 32-bit client count or legacy daemon support value.
    Count(u32),
    /// Legacy firmware with the 8-bit host capability quirk.
    Byte(u8),
}

/// Integrated WLAN host capabilities. All fields are optional.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HostCapabilities<'a> {
    /// Client count or legacy support flag.
    pub clients: Option<Clients>,
    /// Platform description with no terminator.
    pub platform: Option<&'a [u8]>,
    /// Fixed-size array of firmware-visible memory ranges.
    pub ranges: Option<[DeviceMemory; 3]>,
    /// MSI vector for wake.
    pub wake_msi: Option<u32>,
    /// Modem presence.
    pub modem: Option<bool>,
    /// Host supplies board data.
    pub board: Option<bool>,
    /// Board cache support.
    pub board_cache: Option<bool>,
    /// M3 image support.
    pub m3: Option<bool>,
    /// M3 image cache.
    pub m3_cache: Option<bool>,
    /// File system calibration support.
    pub calibration: Option<bool>,
    /// Calibration cache.
    pub calibration_cache: Option<bool>,
    /// Cold boot calibration complete.
    pub calibrated: Option<bool>,
    /// Firmware memory bucket.
    pub memory_bucket: Option<u32>,
    /// Memory configuration mode.
    pub memory_mode: Option<u8>,
    /// Calibration interval.
    pub calibration_interval: Option<u16>,
    /// Host build type.
    pub build: Option<u32>,
    /// Feature list.
    pub features: Option<u64>,
    /// WLAN client limit.
    pub clients_limit: Option<u16>,
    /// Maximum virtual interfaces.
    pub vaps: Option<u8>,
    /// MSI wake address.
    pub wake_address: Option<u32>,
    /// Enable delay in milliseconds.
    pub enable_delay: Option<u32>,
}
impl<'a> HostCapabilities<'a> {
    fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        match self.clients {
            Some(Clients::Count(n)) => w.u32(0x10, n)?,
            Some(Clients::Byte(n)) => w.u8(0x10, n)?,
            None => {}
        }
        if let Some(v) = self.wake_msi {
            w.u32(0x11, v)?;
        }
        put_flag(w, 0x13, self.modem)?;
        put_flag(w, 0x14, self.board)?;
        put_flag(w, 0x15, self.board_cache)?;
        put_flag(w, 0x16, self.m3)?;
        put_flag(w, 0x17, self.m3_cache)?;
        put_flag(w, 0x18, self.calibration)?;
        put_flag(w, 0x19, self.calibration_cache)?;
        put_flag(w, 0x1a, self.calibrated)?;
        if let Some(v) = self.memory_bucket {
            w.u32(0x1b, v)?;
        }
        if let Some(v) = self.memory_mode {
            w.u8(0x1c, v)?;
        }
        if let Some(v) = self.calibration_interval {
            w.u16(0x1d, v)?;
        }
        put_string(w, 0x1e, self.platform, 64)?;
        if let Some(ranges) = self.ranges {
            DeviceMemory::encode(w, 0x1f, &ranges)?;
        }
        if let Some(v) = self.build {
            w.u32(0x20, v)?;
        }
        if let Some(v) = self.features {
            w.u64(0x27, v)?;
        }
        if let Some(v) = self.clients_limit {
            w.u16(0x28, v)?;
        }
        if let Some(v) = self.vaps {
            w.u8(0x29, v)?;
        }
        if let Some(v) = self.wake_address {
            w.u32(0x2a, v)?;
        }
        if let Some(v) = self.enable_delay {
            w.u32(0x2b, v)?;
        }
        Ok(())
    }
    fn decode(msg: Message<'a>) -> ServiceResult<Self> {
        msg.validate(
            &[],
            &[
                0x10, 0x1e, 0x1f, 0x11, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c,
                0x1d, 0x20, 0x27, 0x28, 0x29, 0x2a, 0x2b,
            ],
        )?;
        let clients = match msg.get(0x10)? {
            Some(&[n]) => Some(Clients::Byte(n)),
            Some(_) => Some(Clients::Count(msg.u32(0x10)?)),
            None => None,
        };
        Ok(Self {
            clients,
            platform: get_string(msg, 0x1e, 64)?,
            ranges: DeviceMemory::decode(msg, 0x1f)?,
            wake_msi: number(msg, 0x11, u32::from_le_bytes)?,
            modem: boolean(msg, 0x13)?,
            board: boolean(msg, 0x14)?,
            board_cache: boolean(msg, 0x15)?,
            m3: boolean(msg, 0x16)?,
            m3_cache: boolean(msg, 0x17)?,
            calibration: boolean(msg, 0x18)?,
            calibration_cache: boolean(msg, 0x19)?,
            calibrated: boolean(msg, 0x1a)?,
            memory_bucket: number(msg, 0x1b, u32::from_le_bytes)?,
            memory_mode: number(msg, 0x1c, u8::from_le_bytes)?,
            calibration_interval: number(msg, 0x1d, u16::from_le_bytes)?,
            build: number(msg, 0x20, u32::from_le_bytes)?,
            features: number(msg, 0x27, u64::from_le_bytes)?,
            clients_limit: number(msg, 0x28, u16::from_le_bytes)?,
            vaps: number(msg, 0x29, u8::from_le_bytes)?,
            wake_address: number(msg, 0x2a, u32::from_le_bytes)?,
            enable_delay: number(msg, 0x2b, u32::from_le_bytes)?,
        })
    }
}

/// Firmware operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Normal WLAN operation.
    Mission = 0,
    /// Factory test.
    Factory = 1,
    /// Endpoint test.
    Endpoint = 2,
    /// Wireless abstraction test.
    Waltest = 3,
    /// Quiesce WLAN.
    Off = 4,
    /// Continuous current measurement.
    Ccpm = 5,
    /// Validation mode.
    Qvit = 6,
    /// Cold boot calibration.
    Calibration = 7,
    /// Factory calibration.
    FactoryCalibration = 10,
}
impl Mode {
    fn decode(mode: u32) -> ServiceResult<Self> {
        match mode {
            0 => Ok(Self::Mission),
            1 => Ok(Self::Factory),
            2 => Ok(Self::Endpoint),
            3 => Ok(Self::Waltest),
            4 => Ok(Self::Off),
            5 => Ok(Self::Ccpm),
            6 => Ok(Self::Qvit),
            7 => Ok(Self::Calibration),
            10 => Ok(Self::FactoryCalibration),
            _ => Err(ServiceError::Value(1)),
        }
    }
}

/// One integrated WLAN command. Use [`super::Configuration`] and
/// [`super::ConfigView`] for WLAN_CFG.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// Subscribe to indications.
    Register(Registration),
    /// Host capabilities and chip-specific protocol options.
    Host(HostCapabilities<'a>),
    /// Describe the physical shared memory carveout.
    MsaInfo {
        /// Physical base address.
        address: u64,
        /// Byte length.
        size: u32,
    },
    /// Shared memory permissions ready.
    MsaReady,
    /// Query capabilities.
    Capabilities,
    /// Supply board data.
    Board {
        /// One file fragment.
        fragment: Fragment<'a>,
        /// Optional format selector.
        kind: Option<u8>,
    },
    /// Describe available calibration data.
    Report(Calibration),
    /// Supply one fragment of a calibration file.
    Download {
        /// File fragment.
        fragment: Fragment<'a>,
        /// Firmware location selector.
        location: Option<u32>,
    },
    /// Fetch a fragment of new calibration data.
    Update {
        /// Temperature index.
        file: u32,
        /// Zero-based segment number.
        segment: u32,
    },
    /// Select WLAN operating mode.
    Mode {
        /// Requested mode.
        mode: Mode,
        /// Optional hardware debugging flag.
        debug: Option<bool>,
    },
    /// Set firmware logging.
    Logging(bool),
    /// Battery voltage in microvolts.
    Battery(u64),
    /// Provision the device address.
    Mac([u8; 6]),
    /// Request feature mask or update it.
    Features(Option<u64>),
    /// Acknowledge restart.
    RestartAck,
    /// Report modem shutdown.
    Shutdown(bool),
    /// Query the antenna grant.
    Antenna,
    /// Change antenna ownership.
    Grant(u64),
    /// True requests wake, false releases the vote.
    Wake(bool),
    /// True enters power save, false exits power save.
    PowerSave(bool),
    /// Subsystem restart level.
    RestartLevel(u8),
}
impl<'a> Request<'a> {
    /// Service message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Register(_) => id::IND_REGISTER,
            Self::Host(_) => id::HOST_CAP,
            Self::MsaInfo { .. } => id::MSA_INFO,
            Self::MsaReady => id::MSA_READY,
            Self::Capabilities => id::CAP,
            Self::Board { .. } => id::BDF_DOWNLOAD,
            Self::Report(_) => id::CAL_REPORT,
            Self::Download { .. } => id::CAL_DOWNLOAD,
            Self::Update { .. } => id::CAL_UPDATE,
            Self::Mode { .. } => id::WLAN_MODE,
            Self::Logging(_) => id::INI,
            Self::Battery(_) => id::VBATT,
            Self::Mac(_) => id::MAC_ADDR,
            Self::Features(_) => id::DYNAMIC_FEATURE_MASK,
            Self::RestartAck => id::REJUVENATE_ACK,
            Self::Shutdown(_) => id::SHUTDOWN,
            Self::Antenna => id::ANTENNA_SWITCH,
            Self::Grant(_) => id::ANTENNA_GRANT,
            Self::Wake(_) => id::SOC_WAKE,
            Self::PowerSave(_) => id::POWER_SAVE,
            Self::RestartLevel(_) => id::SUBSYS_RESTART_LEVEL,
        }
    }
    /// Encode the complete request including the QMI header.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Register(r) => r.encode(&mut w)?,
            Self::Host(h) => h.encode(&mut w)?,
            Self::MsaInfo { address, size } => {
                w.u64(1, address)?;
                w.u32(2, size)?;
            }
            Self::Capabilities | Self::MsaReady | Self::RestartAck | Self::Antenna => {}
            Self::Board { fragment, kind } => {
                w.u8(1, 1)?;
                fragment.encode(&mut w)?;
                if let Some(v) = kind {
                    w.u8(0x15, v)?;
                }
            }
            Self::Report(c) => c.encode(&mut w)?,
            Self::Download { fragment, location } => {
                check_cal(fragment.file)?;
                w.u8(1, 1)?;
                fragment.encode(&mut w)?;
                if let Some(v) = location {
                    w.u32(0x15, v)?;
                }
            }
            Self::Update { file, segment } => {
                check_cal(file)?;
                w.u32(1, file)?;
                w.u32(2, segment)?;
            }
            Self::Mode { mode, debug } => {
                w.u32(1, mode as u32)?;
                put_flag(&mut w, 0x10, debug)?;
            }
            Self::Logging(on) | Self::Shutdown(on) => w.u8(0x10, u8::from(on))?,
            Self::Battery(uv) => w.u64(1, uv)?,
            Self::Mac(mac) => w.bytes(0x10, &mac)?,
            Self::Features(mask) => {
                if let Some(v) = mask {
                    w.u64(0x10, v)?;
                }
            }
            Self::Grant(grant) => w.u64(0x10, grant)?,
            Self::Wake(on) | Self::PowerSave(on) => w.u32(0x10, u32::from(!on))?,
            Self::RestartLevel(level) => w.u8(0x10, level)?,
        }
        Ok(w.finish()?)
    }
    /// Decode the supported host profile. Firmware defaults are left
    /// absent unless the command requires a specific choice.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        if msg.header.kind != Kind::Request {
            return Err(ServiceError::Unexpected(msg.header));
        }
        let id = msg.header.id;
        Ok(match id {
            id::IND_REGISTER => Self::Register(Registration::decode(msg)?),
            id::HOST_CAP => Self::Host(HostCapabilities::decode(msg)?),
            id::MSA_INFO => {
                msg.validate(&[1, 2], &[])?;
                Self::MsaInfo {
                    address: msg.u64(1)?,
                    size: msg.u32(2)?,
                }
            }
            id::CAP | id::MSA_READY | id::REJUVENATE_ACK | id::ANTENNA_SWITCH => {
                msg.validate(&[], &[])?;
                match id {
                    id::CAP => Self::Capabilities,
                    id::MSA_READY => Self::MsaReady,
                    id::REJUVENATE_ACK => Self::RestartAck,
                    _ => Self::Antenna,
                }
            }
            id::BDF_DOWNLOAD | id::CAL_DOWNLOAD => {
                msg.validate(&[1, 0x10, 0x11, 0x12, 0x13, 0x14], &[0x15])?;
                if msg.u8(1)? != 1 {
                    return Err(ServiceError::Value(1));
                }
                let fragment = Fragment::decode(msg)?;
                if id == id::BDF_DOWNLOAD {
                    Self::Board {
                        fragment,
                        kind: number(msg, 0x15, u8::from_le_bytes)?,
                    }
                } else {
                    check_cal(fragment.file)?;
                    Self::Download {
                        fragment,
                        location: number(msg, 0x15, u32::from_le_bytes)?,
                    }
                }
            }
            id::CAL_REPORT => Self::Report(Calibration::decode(msg)?),
            id::CAL_UPDATE => {
                msg.validate(&[1, 2], &[])?;
                let file = msg.u32(1)?;
                check_cal(file)?;
                Self::Update {
                    file,
                    segment: msg.u32(2)?,
                }
            }
            id::WLAN_MODE => {
                msg.validate(&[1], &[0x10])?;
                Self::Mode {
                    mode: Mode::decode(msg.u32(1)?)?,
                    debug: boolean(msg, 0x10)?,
                }
            }
            id::VBATT => {
                msg.validate(&[1], &[])?;
                Self::Battery(msg.u64(1)?)
            }
            _ => Self::single(msg)?,
        })
    }
    fn single(msg: Message<'a>) -> ServiceResult<Self> {
        msg.validate(&[], &[0x10])?;
        let flag = || boolean(msg, 0x10)?.ok_or(ServiceError::Wire(Error::Missing(0x10)));
        let vote = || match msg.u32(0x10)? {
            0 => Ok(true),
            1 => Ok(false),
            _ => Err(ServiceError::Value(0x10)),
        };
        Ok(match msg.header.id {
            id::INI => Self::Logging(flag()?),
            id::SHUTDOWN => Self::Shutdown(flag()?),
            id::MAC_ADDR => Self::Mac(msg.array(0x10)?),
            id::DYNAMIC_FEATURE_MASK => Self::Features(number(msg, 0x10, u64::from_le_bytes)?),
            id::ANTENNA_GRANT => Self::Grant(msg.u64(0x10)?),
            id::SOC_WAKE => Self::Wake(vote()?),
            id::POWER_SAVE => Self::PowerSave(vote()?),
            id::SUBSYS_RESTART_LEVEL => Self::RestartLevel(msg.u8(0x10)?),
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
