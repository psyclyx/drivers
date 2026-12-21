//! WLFW response bodies. linux: wlan_firmware_service_v01.c,
//! ath10k_qmi_cap_send_sync_msg and wlfw_msa_mem_info_send_sync_msg.
use super::{Fragment, MAX_REGIONS, file::check_cal, get_string, id, number, put_string, string};
use crate::{
    Builder, Error, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};

/// One region of the shared memory carveout.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Region {
    /// Physical base address.
    pub address: u64,
    /// Byte length.
    pub size: u32,
    /// Secure mapping requested.
    pub secure: bool,
}

/// Firmware-requested mappings. The caller must validate each returned
/// region against the carveout before accepting a permission change.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Regions {
    entries: [Region; MAX_REGIONS as usize],
    count: u8,
}
impl Regions {
    /// Copy up to two entries.
    pub fn new(entries: &[Region]) -> ServiceResult<Self> {
        if entries.len() > usize::from(MAX_REGIONS) {
            return Err(ServiceError::Value(3));
        }
        let mut value = Self::default();
        value.entries[..entries.len()].copy_from_slice(entries);
        value.count = u8::try_from(entries.len()).map_err(|_| ServiceError::Value(3))?;
        Ok(value)
    }
    /// Mappings in wire order.
    pub fn as_slice(&self) -> &[Region] {
        &self.entries[..usize::from(self.count)]
    }
    pub(crate) fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        let bytes = service::reserve_array(w, 3, MAX_REGIONS, 13, usize::from(self.count))?;
        for (out, r) in bytes
            .as_chunks_mut::<13>()
            .0
            .iter_mut()
            .zip(self.as_slice())
        {
            out[..8].copy_from_slice(&r.address.to_le_bytes());
            out[8..12].copy_from_slice(&r.size.to_le_bytes());
            out[12] = u8::from(r.secure);
        }
        Ok(())
    }
    pub(crate) fn decode(msg: Message<'_>) -> ServiceResult<Self> {
        let bytes = service::counted(msg.bytes(3)?, 3, MAX_REGIONS, 13)?;
        let mut regions = Self::default();
        for (dst, src) in regions.entries.iter_mut().zip(bytes.as_chunks::<13>().0) {
            dst.address = u64::from_le_bytes(src[..8].try_into().map_err(|_| Error::Width(3))?);
            dst.size = u32::from_le_bytes(src[8..12].try_into().map_err(|_| Error::Width(3))?);
            dst.secure = match src[12] {
                0 => false,
                1 => true,
                _ => return Err(ServiceError::Value(3)),
            };
            regions.count += 1;
        }
        Ok(regions)
    }
}

/// Fixed size memory description in CAP or HOST_CAP.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DeviceMemory {
    /// Start address in the firmware address space.
    pub start: u64,
    /// Byte length.
    pub size: u64,
}
impl DeviceMemory {
    pub(super) fn encode(w: &mut Builder<'_>, tag: u8, entries: &[Self]) -> ServiceResult<()> {
        let out = w.reserve(tag, entries.len() * 16)?;
        for (dst, entry) in out.as_chunks_mut::<16>().0.iter_mut().zip(entries) {
            dst[..8].copy_from_slice(&entry.start.to_le_bytes());
            dst[8..].copy_from_slice(&entry.size.to_le_bytes());
        }
        Ok(())
    }
    pub(super) fn decode<const N: usize>(
        msg: Message<'_>,
        tag: u8,
    ) -> ServiceResult<Option<[Self; N]>> {
        let Some(bytes) = msg.get(tag)? else {
            return Ok(None);
        };
        if bytes.len() != N * 16 {
            return Err(Error::Width(tag).into());
        }
        let mut entries = [Self::default(); N];
        for (dst, src) in entries.iter_mut().zip(bytes.as_chunks::<16>().0) {
            dst.start = u64::from_le_bytes(src[..8].try_into().map_err(|_| Error::Width(tag))?);
            dst.size = u64::from_le_bytes(src[8..].try_into().map_err(|_| Error::Width(tag))?);
        }
        Ok(Some(entries))
    }
}

/// Hardware identity from the firmware capability response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// Chip identifier.
    pub id: u32,
    /// RF family.
    pub family: u32,
}

/// Firmware revision plus its nested counted timestamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Firmware<'a> {
    /// Version.
    pub version: u32,
    /// Timestamp without a terminator, up to 32 bytes.
    pub timestamp: &'a [u8],
}

/// Optional firmware capability fields.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Capabilities<'a> {
    /// RF chip identity.
    pub chip: Option<Chip>,
    /// Firmware identity.
    pub firmware: Option<Firmware<'a>>,
    /// Firmware build string, up to 128 bytes.
    pub build: Option<&'a [u8]>,
    /// Four device memory descriptors.
    pub memory: Option<[DeviceMemory; 4]>,
    /// Foundry name, up to 16 bytes.
    pub foundry: Option<&'a [u8]>,
    /// Board identifier.
    pub board: Option<u32>,
    /// SoC identifier.
    pub soc: Option<u32>,
    /// Number of MACs.
    pub macs: Option<u8>,
    /// Supply voltage in mV.
    pub voltage_mv: Option<u32>,
    /// Time source frequency in Hz.
    pub time_frequency: Option<u32>,
    /// OTP revision.
    pub otp_version: Option<u32>,
    /// EEPROM calibration read timeout.
    pub eeprom_timeout: Option<u32>,
    /// Firmware features.
    pub flags: Option<u64>,
    /// RF card chain count capability.
    pub chain_capability: Option<u32>,
}
impl<'a> Capabilities<'a> {
    fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        if let Some(chip) = self.chip {
            let r = w.reserve(0x10, 8)?;
            r[..4].copy_from_slice(&chip.id.to_le_bytes());
            r[4..].copy_from_slice(&chip.family.to_le_bytes());
        }
        if let Some(v) = self.board {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.soc {
            w.u32(0x12, v)?;
        }
        if let Some(fw) = self.firmware {
            // Only strings embedded in a QMI structure have a length prefix.
            let text = string(fw.timestamp, 0x13, 32)?;
            let r = w.reserve(0x13, 5 + text.len())?;
            r[..4].copy_from_slice(&fw.version.to_le_bytes());
            r[4] = u8::try_from(text.len()).map_err(|_| ServiceError::Value(0x13))?;
            r[5..].copy_from_slice(text);
        }
        put_string(w, 0x14, self.build, 128)?;
        if let Some(v) = self.macs {
            w.u8(0x15, v)?;
        }
        if let Some(v) = self.voltage_mv {
            w.u32(0x16, v)?;
        }
        if let Some(v) = self.time_frequency {
            w.u32(0x17, v)?;
        }
        if let Some(v) = self.otp_version {
            w.u32(0x18, v)?;
        }
        if let Some(v) = self.eeprom_timeout {
            w.u32(0x19, v)?;
        }
        if let Some(v) = self.flags {
            w.u64(0x1a, v)?;
        }
        if let Some(v) = self.chain_capability {
            w.u32(0x1b, v)?;
        }
        if let Some(memory) = self.memory {
            DeviceMemory::encode(w, 0x1c, &memory)?;
        }
        put_string(w, 0x1d, self.foundry, 16)?;
        Ok(())
    }
    fn decode(msg: Message<'a>) -> ServiceResult<Self> {
        msg.validate(
            &[RESPONSE],
            &[
                0x10, 0x13, 0x14, 0x1c, 0x1d, 0x11, 0x12, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b,
            ],
        )?;
        let chip = if let Some(bytes) = msg.get(0x10)? {
            let &[id0, id1, id2, id3, f0, f1, f2, f3] = bytes else {
                return Err(Error::Width(0x10).into());
            };
            Some(Chip {
                id: u32::from_le_bytes([id0, id1, id2, id3]),
                family: u32::from_le_bytes([f0, f1, f2, f3]),
            })
        } else {
            None
        };
        let firmware = if let Some(bytes) = msg.get(0x13)? {
            let &[a, b, c, d, ref counted @ ..] = bytes else {
                return Err(Error::Width(0x13).into());
            };
            Some(Firmware {
                version: u32::from_le_bytes([a, b, c, d]),
                timestamp: string(service::counted(counted, 0x13, 32, 1)?, 0x13, 32)?,
            })
        } else {
            None
        };
        Ok(Self {
            chip,
            firmware,
            build: get_string(msg, 0x14, 128)?,
            memory: DeviceMemory::decode(msg, 0x1c)?,
            foundry: get_string(msg, 0x1d, 16)?,
            board: number(msg, 0x11, u32::from_le_bytes)?,
            soc: number(msg, 0x12, u32::from_le_bytes)?,
            macs: number(msg, 0x15, u8::from_le_bytes)?,
            voltage_mv: number(msg, 0x16, u32::from_le_bytes)?,
            time_frequency: number(msg, 0x17, u32::from_le_bytes)?,
            otp_version: number(msg, 0x18, u32::from_le_bytes)?,
            eeprom_timeout: number(msg, 0x19, u32::from_le_bytes)?,
            flags: number(msg, 0x1a, u64::from_le_bytes)?,
            chain_capability: number(msg, 0x1b, u32::from_le_bytes)?,
        })
    }
}

/// Firmware feature masks returned by a dynamic update or query.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Features {
    /// Previous mask.
    pub previous: Option<u64>,
    /// Active mask.
    pub current: Option<u64>,
}

/// Service-specific body following a common QMI status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply<'a> {
    /// Status-only response, tagged by request ID.
    Ack(u16),
    /// Indication registration with optional firmware status bits.
    Registered(Option<u64>),
    /// Shared memory access requests.
    Regions(Regions),
    /// Firmware capabilities.
    Capabilities(Capabilities<'a>),
    /// Board data reply and optional host BDF data.
    Board(Option<u64>),
    /// One calibration update fragment.
    Update {
        /// Temperature-indexed calibration data.
        fragment: Fragment<'a>,
        /// Firmware location selector.
        location: Option<u32>,
    },
    /// Dynamic feature selection.
    Features(Features),
    /// Antenna ownership.
    Antenna(Option<u64>),
}
impl Reply<'_> {
    /// Request message ID associated with this response.
    pub const fn id(self) -> u16 {
        match self {
            Self::Ack(n) => n,
            Self::Registered(_) => id::IND_REGISTER,
            Self::Regions(_) => id::MSA_INFO,
            Self::Capabilities(_) => id::CAP,
            Self::Board(_) => id::BDF_DOWNLOAD,
            Self::Update { .. } => id::CAL_UPDATE,
            Self::Features(_) => id::DYNAMIC_FEATURE_MASK,
            Self::Antenna(_) => id::ANTENNA_SWITCH,
        }
    }
}

/// Response with a common result code. Check [`Status::is_ok`] before
/// using returned parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response<'a> {
    /// Service completion status.
    pub status: Status,
    /// Typed reply or status-only acknowledgement.
    pub reply: Reply<'a>,
}

impl<'a> Response<'a> {
    /// Successful reply.
    pub const fn ok(reply: Reply<'a>) -> Self {
        Self {
            status: Status::OK,
            reply,
        }
    }
    /// Rejected command without service-specific fields.
    pub const fn failure(id: u16, error: u16) -> Self {
        Self {
            status: Status::failure(error),
            reply: Reply::Ack(id),
        }
    }
    /// Encode the full reply.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header::request(transaction, self.reply.id()).response(),
        )?;
        w.status(self.status)?;
        match self.reply {
            Reply::Ack(_) => {}
            Reply::Registered(v) | Reply::Board(v) | Reply::Antenna(v) => {
                if let Some(v) = v {
                    w.u64(0x10, v)?;
                }
            }
            Reply::Regions(r) => r.encode(&mut w)?,
            Reply::Capabilities(c) => c.encode(&mut w)?,
            Reply::Update { fragment, location } => {
                check_cal(fragment.file)?;
                fragment.encode(&mut w)?;
                if let Some(v) = location {
                    w.u32(0x15, v)?;
                }
            }
            Reply::Features(f) => {
                if let Some(v) = f.previous {
                    w.u64(0x10, v)?;
                }
                if let Some(v) = f.current {
                    w.u64(0x11, v)?;
                }
            }
        }
        Ok(w.finish()?)
    }
    /// Decode a response. A rejected firmware command need only supply
    /// its common status. This preserves that error even when required
    /// success parameters are absent.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        if msg.header.kind != Kind::Response {
            return Err(ServiceError::Unexpected(msg.header));
        }
        let id = msg.header.id;
        let status = msg.status()?;
        if !status.is_ok() {
            msg.validate(&[RESPONSE], if id == id::MSA_INFO { &[3] } else { &[] })?;
            return Ok(Self {
                status,
                reply: Reply::Ack(id),
            });
        }
        let reply = match id {
            id::IND_REGISTER | id::BDF_DOWNLOAD | id::ANTENNA_SWITCH => {
                msg.validate(&[RESPONSE], &[0x10])?;
                let v = number(msg, 0x10, u64::from_le_bytes)?;
                match id {
                    id::IND_REGISTER => Reply::Registered(v),
                    id::BDF_DOWNLOAD => Reply::Board(v),
                    _ => Reply::Antenna(v),
                }
            }
            id::MSA_INFO => {
                msg.validate(&[RESPONSE, 3], &[])?;
                Reply::Regions(Regions::decode(msg)?)
            }
            id::CAP => Reply::Capabilities(Capabilities::decode(msg)?),
            id::CAL_UPDATE => {
                msg.validate(&[RESPONSE, 0x10, 0x11, 0x12, 0x13, 0x14], &[0x15])?;
                let fragment = Fragment::decode(msg)?;
                check_cal(fragment.file)?;
                Reply::Update {
                    fragment,
                    location: number(msg, 0x15, u32::from_le_bytes)?,
                }
            }
            id::DYNAMIC_FEATURE_MASK => {
                msg.validate(&[RESPONSE], &[0x10, 0x11])?;
                Reply::Features(Features {
                    previous: number(msg, 0x10, u64::from_le_bytes)?,
                    current: number(msg, 0x11, u64::from_le_bytes)?,
                })
            }
            id::WLAN_MODE
            | id::WLAN_CFG
            | id::CAL_REPORT
            | id::CAL_DOWNLOAD
            | id::MSA_READY
            | id::INI
            | id::VBATT
            | id::MAC_ADDR
            | id::HOST_CAP
            | id::REJUVENATE_ACK
            | id::SHUTDOWN
            | id::ANTENNA_GRANT
            | id::SOC_WAKE
            | id::POWER_SAVE
            | id::SUBSYS_RESTART_LEVEL => {
                msg.validate(&[RESPONSE], &[])?;
                Reply::Ack(id)
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        };
        Ok(Self { status, reply })
    }
}
