//! ADSP readiness, firmware service discovery and custom topologies.
//! linux: q6core_is_adsp_ready, parse_fwk_version_info, q6core_get_service_version.
pub mod modules;
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    memory::External,
    wire::{Writer, get32},
};
/// Query ADSP readiness.
pub const AVCS_CMD_ADSP_EVENT_GET_STATE: u32 = 0x0001_290c;
/// Readiness response.
pub const AVCS_CMDRSP_ADSP_EVENT_GET_STATE: u32 = 0x0001_290d;
/// Firmware version query.
pub const AVCS_CMD_GET_FWK_VERSION: u32 = 0x0001_292c;
/// Firmware version reply.
pub const AVCS_CMDRSP_GET_FWK_VERSION: u32 = 0x0001_292d;
/// Maximum number of service descriptors in a version response.
pub const MAX_SERVICES: usize = 25;
/// Core service query.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Query {
    /// Poll firmware readiness.
    State,
    /// Discover build and service versions.
    Version,
}

impl Command for Query {
    fn encode(&self, _: &mut [u8]) -> Result<Encoded> {
        let (op, reply) = match self {
            Self::State => (
                AVCS_CMD_ADSP_EVENT_GET_STATE,
                AVCS_CMDRSP_ADSP_EVENT_GET_STATE,
            ),
            Self::Version => (AVCS_CMD_GET_FWK_VERSION, AVCS_CMDRSP_GET_FWK_VERSION),
        };
        Ok(Encoded::new(Service::Core, op, Reply::Service(reply), 0))
    }
}
/// Decode the DSP state word. The service treats every nonzero state as ready.
pub fn ready(payload: &[u8]) -> Result<bool> {
    Ok(get32(payload, 0)? != 0)
}
/// Audio firmware build identifier.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Build {
    /// Major version.
    pub major: u32,
    /// Minor version.
    pub minor: u32,
    /// Release branch.
    pub branch: u32,
    /// Branch revision.
    pub subbranch: u32,
}

/// A versioned firmware service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Api {
    /// Numeric AVCS service ID.
    pub id: u32,
    /// Service API level.
    pub version: u32,
    /// API branch.
    pub branch: u32,
}

/// Validated view of the firmware response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Firmware<'a> {
    /// ADSP build.
    pub build: Build,
    services: &'a [u8],
}
impl<'a> Firmware<'a> {
    /// Check the count and enclosing length before exposing descriptors.
    pub fn parse(payload: &'a [u8]) -> Result<Self> {
        let count = get32(payload, 16)?;
        if count > MAX_SERVICES as u32 {
            return Err(Error::Length);
        }
        let services = payload
            .get(20..20 + 12 * count as usize)
            .ok_or(Error::Length)?;
        let build = Build {
            major: get32(payload, 0)?,
            minor: get32(payload, 4)?,
            branch: get32(payload, 8)?,
            subbranch: get32(payload, 12)?,
        };
        Ok(Self { build, services })
    }
    /// Enumerate all reported services, including unrecognized extensions.
    pub fn services(self) -> impl ExactSizeIterator<Item = Api> + 'a {
        self.services.as_chunks::<12>().0.iter().map(|b| {
            let id = [b[0], b[1], b[2], b[3]];
            let version = [b[4], b[5], b[6], b[7]];
            let branch = [b[8], b[9], b[10], b[11]];
            Api {
                id: u32::from_le_bytes(id),
                version: u32::from_le_bytes(version),
                branch: u32::from_le_bytes(branch),
            }
        })
    }
    /// Return the version for a service or `None` if absent.
    pub fn api(self, service: Service) -> Option<Api> {
        self.services().find(|s| s.id == u32::from(service.id()))
    }
}
/// Caller-supplied AVS topology registration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Topologies {
    /// Register the mapped data with its owning service.
    Add(External),
    /// Remove selected topologies from the core service.
    Remove(External),
    /// Remove all custom core topologies.
    RemoveAll,
}

impl Command for Topologies {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let (service, op) = match *self {
            Self::Add(buf) => {
                let svc = buf.handle.service();
                let opcode = match svc {
                    Service::Core => 0x0001_2923,
                    Service::Adm => 0x0001_0335,
                    Service::Asm => 0x0001_0dbe,
                    Service::Afe => 0x0001_00f8,
                    Service::Lsm => return Err(Error::Opcode),
                };
                buf.write(svc, &mut w)?;
                w.u32(buf.data.bytes)?;
                (svc, opcode)
            }
            Self::Remove(buf) => {
                buf.write(Service::Core, &mut w)?;
                w.u32(buf.data.bytes)?;
                w.u32(1)?;
                (Service::Core, 0x0001_292a)
            }
            Self::RemoveAll => {
                w.zero(16)?;
                w.u32(2)?;
                (Service::Core, 0x0001_292a)
            }
        };
        Ok(Encoded::new(service, op, Reply::Basic, w.len()))
    }
}
