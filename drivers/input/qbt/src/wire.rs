//! QBT little-endian host ABI. linux: qbt_handler.h, qbt_ioctl and
//! qbt_read. The 64-bit event layout includes explicit zero padding.
use crate::{
    Area, Error, Finger, Firmware, Invalid, Origin, Phase, Point, Policy, Radius, Result, Scale,
    Unsupported, error::PACKET,
};
use hw::{ByteSource, Instant};

/// Latest supported QBT touch configuration revision.
pub const VERSION: u32 = 3;
/// Capacity of the host event buffer.
pub const MAX_EVENTS: usize = 128;
/// Size of one aligned fd_event.
pub const EVENT_BYTES: usize = 40;
/// Size of fd_userspace_buf including all padding and unused events.
pub const BATCH_BYTES: usize = 8 + EVENT_BYTES * MAX_EVENTS;

fn boolean(v: u8) -> Result<bool> {
    match v {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(PACKET),
    }
}
fn narrow(v: u32) -> Result<u16> {
    u16::try_from(v).map_err(|_| PACKET)
}
/// Decode qbt_touch_config_v2 or qbt_touch_config_v3. Native width is
/// the absolute X-axis maximum plus one. Version two couples INTR2 to
/// software event delivery.
pub fn policy(bytes: &[u8], native_width: u16) -> Result<Policy> {
    if bytes.len() < 4 {
        return Err(PACKET);
    }
    let version = bytes.u32_at(0);
    let size = match version {
        2 => 32,
        VERSION => 36,
        other => return Err(Error::Unsupported(Unsupported::Version(other))),
    };
    if bytes.len() < size {
        return Err(PACKET);
    }
    let events = boolean(bytes[4])?;
    let intr2 = if version == 2 {
        events
    } else {
        boolean(bytes[32])?
    };
    let area = Area {
        left: narrow(bytes.u32_at(8))?,
        top: narrow(bytes.u32_at(12))?,
        right: narrow(bytes.u32_at(16))?,
        bottom: narrow(bytes.u32_at(20))?,
    };
    let radius = if boolean(bytes[5])? {
        Some(Radius {
            x: narrow(bytes.u32_at(24))?,
            y: narrow(bytes.u32_at(28))?,
        })
    } else {
        None
    };
    if !events && !intr2 && !area.valid() {
        return Err(PACKET);
    }
    let scale = if !events && !intr2 && area.left == 0 && area.right == 0 {
        Scale::UNITY
    } else {
        Scale::centered(native_width, area)?
    };
    Ok(Policy {
        area,
        scale,
        radius,
        events,
        intr2,
    })
}
impl Firmware {
    /// Emit one ipc_event.
    pub const fn encode(self) -> [u8; 4] {
        (self as u32).to_le_bytes()
    }
    /// Decode a firmware event.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let value = u32::from_le_bytes(bytes.try_into().map_err(|_| PACKET)?);
        match value {
            1 => Ok(Self::Down),
            2 => Ok(Self::Up),
            3 => Ok(Self::Ipc),
            _ => Err(PACKET),
        }
    }
}
impl Finger {
    /// Encode the aligned fd_event with timespec64 and slot index.
    pub fn encode(self) -> Result<[u8; EVENT_BYTES]> {
        let mut dst = [0; EVENT_BYTES];
        let ns = self.time.as_nanos();
        let id = match self.origin {
            Origin::Detector => 0,
            Origin::LowPower => u32::MAX,
            Origin::Touch(n) if usize::from(n) < touch::SLOTS => u32::from(n),
            Origin::Touch(_) => return Err(PACKET),
        };
        dst[..8].copy_from_slice(&(ns / 1_000_000_000).to_le_bytes());
        dst[8..16].copy_from_slice(&(ns % 1_000_000_000).to_le_bytes());
        dst[16..20].copy_from_slice(&u32::from(self.point.x).to_le_bytes());
        dst[20..24].copy_from_slice(&u32::from(self.point.y).to_le_bytes());
        dst[24..28].copy_from_slice(&id.to_le_bytes());
        dst[28..32].copy_from_slice(&(self.phase as u32).to_le_bytes());
        dst[32] = u8::from(self.origin != Origin::Detector);
        Ok(dst)
    }
    /// Decode one aligned record, validating timestamp and slot bounds.
    pub fn parse(src: &[u8]) -> Result<Self> {
        if src.len() != EVENT_BYTES {
            return Err(PACKET);
        }
        let nanos = src.u64_at(8);
        if nanos >= 1_000_000_000 {
            return Err(PACKET);
        }
        let ns = src
            .u64_at(0)
            .checked_mul(1_000_000_000)
            .and_then(|v| v.checked_add(nanos))
            .ok_or(PACKET)?;
        let point = Point {
            x: narrow(src.u32_at(16))?,
            y: narrow(src.u32_at(20))?,
        };
        let origin = match (boolean(src[32])?, src.u32_at(24)) {
            (false, 0) => Origin::Detector,
            (true, u32::MAX) => Origin::LowPower,
            (true, n) if n < touch::SLOTS as u32 => Origin::Touch(n as u8),
            _ => return Err(PACKET),
        };
        let phase = match src.u32_at(28) {
            0 => Phase::Up,
            1 => Phase::Down,
            2 => Phase::Move,
            _ => return Err(PACKET),
        };
        Ok(Self {
            time: Instant::from_nanos(ns),
            point,
            origin,
            phase,
        })
    }
}
/// Write the fixed-size QBT read result. The first word is committed
/// only after all supplied events have been encoded.
pub fn batch(dst: &mut [u8], events: &[Finger]) -> Result<usize> {
    if events.len() > MAX_EVENTS {
        return Err(PACKET);
    }
    let dst = dst
        .get_mut(..BATCH_BYTES)
        .ok_or(Error::Invalid(Invalid::Storage))?;
    dst.fill(0);
    for (event, slot) in events.iter().zip(dst[8..].as_chunks_mut::<EVENT_BYTES>().0) {
        slot.copy_from_slice(&event.encode()?);
    }
    dst[..4].copy_from_slice(&(events.len() as u32).to_le_bytes());
    Ok(BATCH_BYTES)
}
/// Iterate the committed prefix of one fixed-size host batch.
pub fn events(src: &[u8]) -> Result<impl Iterator<Item = Result<Finger>> + '_> {
    if src.len() != BATCH_BYTES {
        return Err(PACKET);
    }
    let n = src.u32_at(0) as usize;
    if n > MAX_EVENTS {
        return Err(PACKET);
    }
    Ok(src[8..].as_chunks::<EVENT_BYTES>().0[..n]
        .iter()
        .map(|b| Finger::parse(b)))
}
