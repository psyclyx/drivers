//! Listen mode routing table. The host determines the order, targets,
//! power states and matching rules. Reserve any off-host environment
//! before publishing a route. AOSP: nfa_ee_act.cc and nci_snd_set_routing_cmd.
use crate::{
    Command, Error, op,
    params::{List, Tlv},
};

/// Selection key. An empty application identifier is the default route.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Key<'a> {
    /// Technology identifier.
    Technology(u8),
    /// Protocol identifier.
    Protocol(u8),
    /// Application identifier and matching allowances.
    Application {
        /// Empty default or a 5–16 byte AID.
        aid: &'a [u8],
        /// Accept a longer SELECT by matching the supplied prefix.
        longer: bool,
        /// Accept a shorter SELECT.
        shorter: bool,
    },
    /// Type 3 Tag system code.
    System(u16),
}
/// A listen-mode routing entry.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Entry<'a> {
    /// Device host (0) or a controller-assigned NFCEE ID.
    pub target: u8,
    /// Power state mask in the controller's NCI version.
    pub power: u8,
    /// Block other routes in unsupported power states.
    pub block: bool,
    /// Routing key.
    pub key: Key<'a>,
}
impl<'a> Entry<'a> {
    fn tag(self) -> u8 {
        let kind = match self.key {
            Key::Technology(_) => 0,
            Key::Protocol(_) => 1,
            Key::Application {
                longer, shorter, ..
            } => 2 | (u8::from(longer) << 4) | (u8::from(shorter) << 5),
            Key::System(_) => 3,
        };
        kind | (u8::from(self.block) << 6)
    }
    /// Size including tag and length.
    pub fn size(self) -> Result<usize, Error> {
        let n = match self.key {
            Key::Technology(_) | Key::Protocol(_) => 1,
            Key::Application { aid, .. } if matches!(aid.len(), 0 | 5..=16) => aid.len(),
            Key::System(_) => 2,
            Key::Application { .. } => return Err(Error::Length),
        };
        Ok(4 + n)
    }
    /// Decode one entry from the list in a routing command or notification.
    pub fn parse(tlv: Tlv<'a>) -> Result<Self, Error> {
        let (&[target, power], tail) = tlv.value.split_first_chunk::<2>().ok_or(Error::Length)?;
        let key = match (tlv.tag & !0x40, tail) {
            (0, [v]) => Key::Technology(*v),
            (1, [v]) => Key::Protocol(*v),
            (2 | 0x12 | 0x22 | 0x32, aid) => Key::Application {
                aid,
                longer: tlv.tag & 0x10 != 0,
                shorter: tlv.tag & 0x20 != 0,
            },
            (3, &[hi, lo]) => Key::System(u16::from_be_bytes([hi, lo])),
            _ => return Err(Error::Header),
        };
        let entry = Self {
            target,
            power,
            block: tlv.tag & 0x40 != 0,
            key,
        };
        entry.size()?;
        Ok(entry)
    }
    fn write(self, out: &mut [u8]) {
        let len = (out.len() - 2) as u8;
        out[..4].copy_from_slice(&[self.tag(), len, self.target, self.power]);
        match self.key {
            Key::Technology(v) | Key::Protocol(v) => out[4] = v,
            Key::Application { aid, .. } => out[4..].copy_from_slice(aid),
            Key::System(code) => out[4..].copy_from_slice(&code.to_be_bytes()),
        }
    }
}
/// One complete table change, preflighted against negotiated routing
/// memory and control packet limits.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Table<'a> {
    entries: &'a [Entry<'a>],
    limit: u8,
}
impl<'a> Table<'a> {
    /// Reject invalid entries and impossible packet splits before the
    /// first write. An empty table explicitly clears all routes.
    pub fn new(
        entries: &'a [Entry<'a>],
        routing_size: u16,
        max_control: u8,
    ) -> Result<Self, Error> {
        if max_control < 2 {
            return Err(Error::Length);
        }
        let mut left = usize::from(routing_size);
        for entry in entries {
            let n = entry.size()?;
            if n + 2 > usize::from(max_control) {
                return Err(Error::Length);
            }
            left = left.checked_sub(n).ok_or(Error::Space)?;
        }
        Ok(Self {
            entries,
            limit: max_control,
        })
    }
    /// Emit a whole number of entries. Continue with the returned
    /// table suffix only once this command has succeeded. The table's
    /// More byte differs from NCI packet fragmentation.
    pub fn command(self, out: &mut [u8]) -> Result<(Command<'_>, Option<Self>), Error> {
        let mut n = 2;
        let mut count = 0;
        for entry in self.entries {
            let size = entry.size()?;
            if n + size > usize::from(self.limit) {
                break;
            }
            n += size;
            count += 1;
        }
        let tail = &self.entries[count..];
        let more = (!tail.is_empty()).then_some(Self {
            entries: tail,
            limit: self.limit,
        });
        let b = out.get_mut(..n).ok_or(Error::Space)?;
        b[0] = u8::from(more.is_some());
        b[1] = count as u8;
        let mut offset = 2;
        for entry in &self.entries[..count] {
            let end = offset + entry.size()?;
            entry.write(&mut b[offset..end]);
            offset = end;
        }
        Ok((Command::new(op::SET_ROUTING, b)?, more))
    }
}
/// Parse a RF_GET_LISTEN_MODE_ROUTING_NTF or corresponding command.
/// Return the continuation bit and raw TLVs, including any vendor entries.
pub fn routes(data: &[u8]) -> Result<(bool, List<'_>), Error> {
    let (&more, tail) = data.split_first().ok_or(Error::Length)?;
    if more > 1 {
        return Err(Error::Header);
    }
    let list = List::counted(tail)?;
    if more != 0 && list.len() == 0 {
        return Err(Error::Length);
    }
    Ok((more != 0, list))
}
