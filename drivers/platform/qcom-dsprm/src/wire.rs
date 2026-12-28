//! CDSP resource manager wire formats.
//!
//! linux: drivers/soc/qcom/cdsprm.c sysmon_msg, sysmon_msg_tx,
//! sysmon_msg_tx_v2 and include/linux/soc/qcom/cdsprm_cxlimit.h.
use crate::{
    Error, Invalid, Result,
    error::{SETTINGS, TABLE, WIRE},
};
use hw::ByteSource;
/// Compute DSP RPMsg channel name.
pub const CHANNEL: &[u8] = b"cdsprmglink-apps-dsp";
/// Bytes in an ordinary outbound message.
pub const TX: usize = 12;
/// Minimum bytes in a received message.
pub const RX: usize = 20;
/// Maximum VTCM partitions.
pub const PARTITIONS: usize = 16;
/// Maximum application bindings.
pub const APPLICATIONS: usize = 32;
/// Offset of the fixed application table.
pub const MAP_START: usize = 20 + PARTITIONS * 12;
/// Bytes in a version-two VTCM command.
pub const EXTENDED: usize = MAP_START + APPLICATIONS * 2;
/// Highest advertised thermal level for both cooling devices.
pub const THERMAL_MAX: u16 = 10;
/// NPU performance corner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Corner {
    /// Clock off.
    Off = 0,
    /// Minimum SVS.
    MinSvs = 1,
    /// Low SVS.
    LowSvs = 2,
    /// SVS.
    Svs = 3,
    /// SVS level one.
    SvsL1 = 4,
    /// Nominal.
    Nominal = 5,
    /// Nominal level one.
    NominalL1 = 6,
    /// Turbo.
    Turbo = 7,
    /// Turbo level one.
    TurboL1 = 8,
}

impl Corner {
    /// Validate a firmware value.
    pub const fn parse(value: u32) -> Result<Self> {
        match value {
            0 => Ok(Self::Off),
            1 => Ok(Self::MinSvs),
            2 => Ok(Self::LowSvs),
            3 => Ok(Self::Svs),
            4 => Ok(Self::SvsL1),
            5 => Ok(Self::Nominal),
            6 => Ok(Self::NominalL1),
            7 => Ok(Self::Turbo),
            8 => Ok(Self::TurboL1),
            _ => Err(WIRE),
        }
    }
}
/// Relative compute priority.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Priority {
    /// HVX maximum.
    HvxMax = 1,
    /// AIX maximum.
    AixMax = 2,
    /// Prefer HVX.
    HvxOverAix = 3,
    /// Prefer AIX.
    AixOverHvx = 4,
    /// Balanced.
    Balanced = 5,
}

/// Simultaneous thermal constraints.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Thermal {
    /// HVX instruction level.
    pub hvx: u16,
    /// CDSP clock level.
    pub cdsp: u16,
}

impl Thermal {
    /// Both limits fit the Linux cooling device range.
    pub const fn valid(self) -> bool {
        self.hvx <= THERMAL_MAX && self.cdsp <= THERMAL_MAX
    }
}
/// One VTCM partition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition {
    /// Dense partition index.
    pub id: u8,
    /// Size reported in firmware units.
    pub size: u32,
    /// Firmware partition flags.
    pub flags: u32,
}

/// Application binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Application {
    /// Application identifier.
    pub id: u8,
    /// Existing partition identifier.
    pub partition: u8,
}

/// Complete VTCM partition layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table<'a> {
    /// Unique dense partitions.
    pub partitions: &'a [Partition],
    /// Application bindings.
    pub applications: &'a [Application],
}

impl Table<'_> {
    /// Validate counts, IDs, uniqueness and references before publication.
    pub fn validate(self) -> Result<()> {
        let n = self.partitions.len();
        if n == 0 || n > PARTITIONS || self.applications.len() > APPLICATIONS {
            return Err(TABLE);
        }
        let mut mask = 0u16;
        for p in self.partitions {
            if usize::from(p.id) >= n || mask & (1 << p.id) != 0 {
                return Err(TABLE);
            }
            mask |= 1 << p.id;
        }
        let mut apps = [0u64; 4];
        for a in self.applications {
            let word = &mut apps[usize::from(a.id / 64)];
            let bit = 1u64 << (a.id % 64);
            if *word & bit != 0 || usize::from(a.partition) >= n {
                return Err(TABLE);
            }
            *word |= bit;
        }
        Ok(())
    }
    fn fill(self, dst: &mut [u8]) {
        dst[16] = self.partitions.len() as u8;
        dst[17] = self.applications.len() as u8;
        for (p, chunk) in self
            .partitions
            .iter()
            .zip(dst[20..MAP_START].as_chunks_mut::<12>().0.iter_mut())
        {
            chunk[0] = p.id;
            chunk[4..8].copy_from_slice(&p.size.to_le_bytes());
            chunk[8..12].copy_from_slice(&p.flags.to_le_bytes());
        }
        for (a, chunk) in self
            .applications
            .iter()
            .zip(dst[MAP_START..].as_chunks_mut::<2>().0.iter_mut())
        {
            chunk.copy_from_slice(&[a.id, a.partition]);
        }
    }
}
/// VTCM operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Vtcm {
    /// Restore unpartitioned state.
    Remove = 0,
    /// Enable this partition table.
    Set = 1,
    /// Request a firmware partition test.
    Test = 2,
}

/// One request. Power-limit replies are generated by the controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Compute scheduling policy.
    Priority(Priority),
    /// Enable or disable NPU activity.
    Activity(bool),
    /// Notify the DSP of a corner transition.
    Corner(Corner),
    /// Set both thermal limits atomically.
    Thermal(Thermal),
    /// Notify the DSP of camera activity.
    Camera(bool),
    /// Set, remove or test a VTCM partition table.
    Partition(Vtcm, Table<'a>),
    /// Let the resource manager of the DSP end processes ("PD kill"), from
    /// version three. linux: cdsprm_resmgr_pdkill_config
    Kill(bool),
}
pub(crate) fn simple(dst: &mut [u8], feature: u32, value: u32) -> Result<usize> {
    let bytes = dst.get_mut(..TX).ok_or(Error::Invalid(Invalid::Space))?;
    bytes[..4].copy_from_slice(&feature.to_le_bytes());
    bytes[4..8].copy_from_slice(&value.to_le_bytes());
    bytes[8..12].copy_from_slice(&(TX as u32).to_le_bytes());
    Ok(TX)
}
fn extended(dst: &mut [u8], feature: u32, value: u32) -> Result<&mut [u8]> {
    let bytes = dst
        .get_mut(..EXTENDED)
        .ok_or(Error::Invalid(Invalid::Space))?;
    bytes.fill(0);
    for (word, v) in
        bytes
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip([EXTENDED as u32, 2, feature, value])
    {
        *word = v.to_le_bytes();
    }
    Ok(bytes)
}
impl Command<'_> {
    /// Check command fields independently of firmware support.
    pub fn validate(self) -> Result<()> {
        match self {
            Self::Thermal(t) if !t.valid() => Err(SETTINGS),
            Self::Partition(_, table) => table.validate(),
            _ => Ok(()),
        }
    }
    /// Encode the exact outbound frame. Mandatory padding is zeroed.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let (feature, value) = match self {
            Self::Priority(priority) => (3, priority as u32),
            Self::Activity(on) => (6, u32::from(on)),
            Self::Corner(corner) => (8, corner as u32),
            Self::Thermal(t) => (10, u32::from(t.hvx) | (u32::from(t.cdsp) << 16)),
            Self::Camera(on) => (11, u32::from(on)),
            Self::Partition(action, table) => {
                table.fill(extended(dst, 13, action as u32)?);
                return Ok(EXTENDED);
            }
            Self::Kill(on) => {
                extended(dst, 16, u32::from(on))?;
                return Ok(EXTENDED);
            }
        };
        simple(dst, feature, value)
    }
}
/// Host CPU latency request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Latency {
    /// No change.
    Ignore,
    /// Hold until an absolute architectural counter value.
    Enable(u64),
    /// Withdraw the current request.
    Disable,
}

/// Incoming resource management message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Message {
    /// Requested L3 frequency in kHz.
    L3(u32),
    /// Host latency constraint.
    Latency(Latency),
    /// NPU corner limit to acknowledge.
    Limit(Corner),
    /// Remote accepted NPU activity.
    Activity,
    /// Remote allowed corner.
    Corner(Corner),
    /// Resource manager version.
    Version(u32),
    /// VTCM partition status.
    Partition(u32),
    /// VTCM test status.
    Test(u32),
    /// Status of [`Command::Kill`].
    Kill(u32),
}

impl Message {
    /// Decode one received frame. Firmware may leave the size word zero.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < RX {
            return Err(WIRE);
        }
        let size = bytes.u32_at(16) as usize;
        if size != 0 && (size < RX || size > bytes.len()) {
            return Err(WIRE);
        }
        let value = bytes.u32_at(4);
        Ok(match bytes.u32_at(0) {
            1 => Self::L3(value),
            2 => Self::Latency(match value {
                0 => Latency::Ignore,
                1 => Latency::Enable(bytes.u64_at(8)),
                2 => Latency::Disable,
                _ => return Err(WIRE),
            }),
            5 => Self::Limit(Corner::parse(value)?),
            7 => Self::Activity,
            9 => Self::Corner(Corner::parse(value)?),
            12 if value != 0 => Self::Version(value),
            14 => Self::Partition(value),
            15 => Self::Test(value),
            17 => Self::Kill(value),
            _ => return Err(WIRE),
        })
    }
}
