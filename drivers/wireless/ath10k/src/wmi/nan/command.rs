//! WMI_NAN_CMDID and the inner discovery engine commands.
use super::{HEADER, INFORMATION, Kind, Limits, NAME, Session, VERSION};
use crate::{
    Result,
    wmi::{
        Command, PARAM,
        ids::{cmd, tag},
    },
};
use qca_fw::wmi::tag::ARRAY_BYTE;

/// Discovery engine enable parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cluster {
    /// Inclusive lower and upper limits on the cluster ID.
    pub range: [u16; 2],
    /// Master preference. One and 255 are reserved.
    pub preference: u8,
    /// Enable discovery in the 5 GHz band when permitted.
    pub five_ghz: bool,
}

/// Finite lifetime of a service identified by its UTF-8 name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Service<'a> {
    /// One to 255 bytes. ASCII is restricted to alphanumerics, '.' and '-'.
    pub name: &'a str,
    /// Seconds until automatic termination. Must be nonzero.
    pub ttl: u16,
    /// Awake interval in discovery windows. A power of two from one to 16.
    pub period: u16,
}

/// Operations admitted by the discovery interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation<'a> {
    /// Query limits, retained in [`super::Discovery::limits`].
    Capabilities,
    /// Start the firmware discovery engine.
    Enable(Cluster),
    /// Register a passive listener.
    Subscribe(Service<'a>),
    /// Enable solicited unicast service replies. The second argument
    /// holds up to 1024 bytes of service-specific information.
    Publish(Service<'a>, &'a [u8]),
    /// Cancel one previously allocated service.
    Cancel(Session),
    /// Stop discovery and invalidate all handles.
    Disable,
}

impl Operation<'_> {
    pub(crate) const fn message(self) -> u16 {
        match self {
            Self::Capabilities => 33,
            Self::Enable(_) => 22,
            Self::Publish(..) => 3,
            Self::Subscribe(_) => 9,
            Self::Cancel(Session {
                kind: Kind::Publish,
                ..
            }) => 5,
            Self::Cancel(Session {
                kind: Kind::Subscribe,
                ..
            }) => 11,
            Self::Disable => 24,
        }
    }
    const fn handle(self) -> u16 {
        match self {
            Self::Publish(..) | Self::Subscribe(_) => u16::MAX,
            Self::Cancel(session) => session.id as u16,
            _ => 0,
        }
    }
    pub(super) fn lengths(self, limits: Limits) -> bool {
        match self {
            Self::Subscribe(s) => s.name.len() <= limits.name as usize,
            Self::Publish(s, info) => {
                s.name.len() <= limits.name as usize && info.len() <= limits.information as usize
            }
            _ => true,
        }
    }

    fn length(self) -> Result<usize> {
        let bytes = match self {
            Self::Enable(c) => {
                if c.range[1] < c.range[0] || matches!(c.preference, 1 | 255) {
                    return Err(PARAM);
                }
                // Cluster bounds, master preference and 5 GHz support.
                6 + 6 + 5 + 5
            }
            Self::Cancel(Session { id: 0, .. }) => return Err(PARAM),
            Self::Publish(s, _) | Self::Subscribe(s) => {
                if s.name.len() > 255
                    || !s.name.bytes().all(|b| {
                        !b.is_ascii() || b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-')
                    })
                    || s.ttl == 0
                    || !s.period.is_power_of_two()
                    || s.period > 16
                {
                    return Err(PARAM);
                }
                let publish = if let Self::Publish(_, info) = self {
                    Some(info.len())
                } else {
                    None
                };
                service_bytes(s.name.len(), publish).ok_or(PARAM)?
            }
            _ => 0,
        };
        Ok(HEADER + bytes)
    }

    pub(crate) fn encode(self, out: &mut [u8], transaction: u16) -> Result<usize> {
        let n = self.length()?;
        let mut w = Command::new(out, cmd::NAN)?;
        w.words(tag::NAN_CMD, &[n as u32])?;
        let data = w.reserve(ARRAY_BYTE, n)?;
        data[..2].copy_from_slice(&(self.message() << 4 | VERSION).to_le_bytes());
        data[2..4].copy_from_slice(&(n as u16).to_le_bytes());
        data[4..6].copy_from_slice(&self.handle().to_le_bytes());
        data[6..8].copy_from_slice(&transaction.to_le_bytes());
        let mut fields = &mut data[HEADER..];
        match self {
            Self::Enable(c) => {
                fields = put(fields, 4111, &c.range[0].to_le_bytes())?;
                fields = put(fields, 4112, &c.range[1].to_le_bytes())?;
                fields = put(fields, 4110, &[c.preference])?;
                fields = put(fields, 4102, &[u8::from(c.five_ghz)])?;
            }
            Self::Subscribe(s) | Self::Publish(s, _) => {
                let (fixed, rest) = fields.split_at_mut_checked(8).ok_or(PARAM)?;
                fixed[..2].copy_from_slice(&s.ttl.to_le_bytes());
                fixed[2..4].copy_from_slice(&s.period.to_le_bytes());
                fields = put(rest, NAME, s.name.as_bytes())?;
                if let Self::Publish(_, info) = self {
                    // Reply indication, solicited publication, unicast.
                    fixed[4] = 1 | (1 << 1) | (1 << 3);
                    if !info.is_empty() {
                        fields = put(fields, INFORMATION, info)?;
                    }
                    // NAN20_RSPNR_ACCEPT_POLICY. No autonomous data path.
                    fields = put(fields, 17, &[0; 4])?;
                }
            }
            _ => {}
        }
        if !fields.is_empty() {
            return Err(PARAM);
        }
        // No host band shutdown or ranging roles. Disable 6 GHz.
        w.array(12)?.words(tag::NAN_HOST_CONFIG, &[0, 1 << 2])?;
        Ok(w.finish())
    }
}

const fn service_bytes(name: usize, publish: Option<usize>) -> Option<usize> {
    if name == 0 || name > 255 {
        return None;
    }
    let extra = match publish {
        Some(0) => 8,
        Some(n) if n <= 1024 => 8 + 4 + n,
        Some(_) => return None,
        None => 0,
    };
    Some(8 + 4 + name + extra)
}

fn put<'a>(out: &'a mut [u8], ty: u16, value: &[u8]) -> Result<&'a mut [u8]> {
    let (head, body) = out.split_first_chunk_mut::<4>().ok_or(PARAM)?;
    let (dst, rest) = body.split_at_mut_checked(value.len()).ok_or(PARAM)?;
    head[..2].copy_from_slice(&ty.to_le_bytes());
    head[2..].copy_from_slice(&(value.len() as u16).to_le_bytes());
    dst.copy_from_slice(value);
    Ok(rest)
}

#[cfg(kani)]
#[kani::proof]
fn frame_size() {
    let name: usize = kani::any();
    let info: Option<usize> = kani::any();
    if let Some(body) = service_bytes(name, info) {
        assert!(name > 0 && name <= 255);
        assert!(info.is_none_or(|n| n <= 1024));
        // WMI header, length field, ARRAY_BYTE, ARRAY_STRUCT and host TLV.
        assert!(32 + (HEADER + body).next_multiple_of(4) < crate::target::FRAME);
    } else {
        assert!(name == 0 || name > 255 || info.is_some_and(|n| n > 1024));
    }
}
