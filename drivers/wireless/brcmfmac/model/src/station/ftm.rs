//! Single associated-station timing engine. Decode the delivered iovar
//! and generate independent WLC notifications through the event ring.
use super::{AccessPoint, Reply, Station};
use hw::ByteSource;
use std::collections::BTreeMap;

/// Per-burst record layout provided by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimingFormat {
    /// Inline average.
    V1,
    /// Versioned records with channel.
    V2,
    /// Additional group delay variance.
    V3,
}

#[derive(Debug, Clone, Copy)]
struct Slot {
    id: u16,
    version: u16,
    frames: u8,
    peer: [u8; 6],
    channel: u16,
}

/// Programmable timing result for one connected station.
pub struct FineTiming {
    /// Result layout, independent of the command version.
    pub format: TimingFormat,
    /// ABI returned by GET_VERSION.
    pub version: u16,
    /// Round-trip interval in picoseconds.
    pub ps: u32,
    /// Firmware distance in 1/256 metre.
    pub distance: u32,
    /// Session status for a terminal error.
    pub status: i32,
    /// Successfully delivered command numbers.
    pub commands: Vec<u16>,
    enabled: Option<u16>,
    slot: Option<Slot>,
    running: bool,
}
impl FineTiming {
    /// Start disabled.
    pub fn new(format: TimingFormat, ps: u32, distance: u32) -> Self {
        Self {
            version: 0x400,
            format,
            ps,
            distance,
            status: 0,
            commands: Vec::new(),
            enabled: None,
            slot: None,
            running: false,
        }
    }
    /// The firmware service is inactive and owns no session.
    pub const fn idle(&self) -> bool {
        self.enabled.is_none() && self.slot.is_none() && !self.running
    }
    pub(super) fn reset(&mut self) {
        self.enabled = None;
        self.slot = None;
        self.running = false;
    }
}

fn options(mut b: &[u8]) -> Option<BTreeMap<u16, &[u8]>> {
    let mut fields = BTreeMap::new();
    while !b.is_empty() {
        let head = b.get(..4)?;
        let n = usize::from(head.u16_at(2));
        if fields.insert(head.u16_at(0), b.get(4..4 + n)?).is_some() {
            return None;
        }
        b = b.get(4 + n.next_multiple_of(4)..)?;
    }
    Some(fields)
}

fn configure(ap: &AccessPoint, bytes: &[u8]) -> Option<Slot> {
    let version = bytes.u16_at(0);
    let id = bytes.u16_at(8);
    let fields = options(&bytes[12..])?;
    let flags = if version == 0x400 {
        &[1, 16, 0, 0, 0, 0, 0, 0][..]
    } else {
        &[1, 16, 0, 0][..]
    };
    let interval = [128, 0, 0, 0, 2, 0, 0, 0];
    let count = *fields.get(&9)?;
    if fields.len() != 9
        || !(0x7c00..=0x7cff).contains(&id)
        || bytes[10] != u8::from(version == 0x400)
        || count.len() != 2
        || !(2..=31).contains(&count.u16_at(0))
        || *fields.get(&25)? != flags
        || *fields.get(&26)? != flags
        || *fields.get(&18)? != ap.peer
        || *fields.get(&3)? != u32::from(ap.channel).to_le_bytes()
        || *fields.get(&16)? != [96, 0, 0, 0]
        || *fields.get(&10)? != [1, 0]
        || *fields.get(&6)? != interval
        || *fields.get(&15)? != interval
    {
        return None;
    }
    Some(Slot {
        version,
        id,
        peer: ap.peer,
        channel: ap.channel,
        frames: count[0],
    })
}

fn put16(data: &mut [u8], at: usize, value: u16) {
    data[at..at + 2].copy_from_slice(&value.to_le_bytes());
}
fn put32(data: &mut [u8], at: usize, value: u32) {
    data[at..at + 4].copy_from_slice(&value.to_le_bytes());
}
fn event(slot: Slot, kind: u16, tag: u16, bytes: usize) -> Vec<u8> {
    let mut data = vec![0; 16 + bytes];
    put16(&mut data, 0, slot.version);
    put16(&mut data, 2, 16 + bytes as u16);
    put16(&mut data, 4, kind);
    put16(&mut data, 6, 4);
    put16(&mut data, 8, slot.id);
    put16(&mut data, 12, tag);
    put16(&mut data, 14, bytes as u16);
    data
}

impl FineTiming {
    fn burst(&self, slot: Slot, rssi: i16) -> Vec<u8> {
        // One average plus one detail record.
        let (version, tag, base, at, offset, stride) = match self.format {
            TimingFormat::V1 => (1, 515, 0, 24, 68, 44),
            TimingFormat::V2 => (2, 520, 4, 44, 28, 52),
            TimingFormat::V3 => (3, 521, 4, 44, 28, 56),
        };
        let mut data = event(
            slot,
            5,
            tag,
            if version == 1 { 128 } else { 44 + 2 * stride },
        );
        let r = &mut data[16..];
        if version != 1 {
            put16(r, 0, version);
            put16(r, 2, 44);
        }
        put16(r, base, slot.id);
        r[base + 8..base + 14].copy_from_slice(&slot.peer);
        put16(r, base + 14, 5);
        put32(r, offset, self.distance);
        put16(r, offset + 4, 12);
        r[offset + 6] = 1;
        r[offset + 7] = slot.frames;
        put16(r, offset + 8, 1);
        put16(r, offset + 10, 1);
        put16(r, offset + 12, 1);
        for (id, start) in [
            (0, at),
            (1, offset + 16 + usize::from(version != 1) * stride),
        ] {
            let s = &mut r[start..start + stride];
            if version != 1 {
                put16(s, 0, version);
                put16(s, 2, stride as u16);
                put32(s, 48, u32::from(slot.channel));
            }
            s[base] = id;
            put16(s, base + 2, rssi.cast_unsigned());
            put32(s, base + 4, self.ps);
            put16(s, base + 8, 5);
            put32(s, base + 12, 0x0200_0010);
        }
        data
    }

    fn command(&mut self, s: &mut Station, bytes: &[u8]) -> Reply {
        if bytes.len() < 12
            || usize::from(bytes.u16_at(2)) != bytes.len()
            || bytes.u16_at(6) != 4
            || !matches!(bytes.u16_at(0), 0x300 | 0x400)
        {
            return Err(-2);
        }
        let cmd = bytes.u16_at(4);
        let id = bytes.u16_at(8);
        let version = bytes.u16_at(0);
        if cmd != 2 && self.enabled != Some(version) {
            return Err(-25);
        }
        if !matches!(cmd, 4 | 8) && id != 0 || !matches!(cmd, 4 | 18) && bytes.len() != 12 {
            return Err(-2);
        }
        match cmd {
            2 if self.idle() => self.enabled = Some(version),
            3 if self.slot.is_none() => self.enabled = None,
            4 if self.slot.is_none() => {
                self.slot = Some(configure(s.joined.as_ref().ok_or(-17i16)?, bytes).ok_or(-2i16)?);
            }
            8 if !self.running && self.slot.is_some_and(|v| v.id == id) => self.slot = None,
            18 if !self.running => {
                let slot = self.slot.ok_or(-25i16)?;
                let ap = s.joined.as_ref().ok_or(-17i16)?;
                if ap.peer != slot.peer || ap.channel != slot.channel {
                    return Err(-17);
                }
                let list = options(&bytes[12..]).ok_or(-2i16)?;
                let [lo, hi] = slot.id.to_le_bytes();
                if list.len() != 3
                    || list.get(&29).copied() != Some(&[1, 0])
                    || list.get(&30).copied() != Some(&[255, 255])
                    || list.get(&519).copied() != Some(&[1, 0, lo, hi])
                {
                    return Err(-2);
                }
                self.running = true;
                if self.status == 0 {
                    s.emit(0, 109, 0, 0, slot.peer, &self.burst(slot, ap.rssi));
                }
                let mut end = event(slot, 6, 518, 12);
                put16(&mut end, 16, slot.id);
                put16(&mut end, 18, 7);
                put32(&mut end, 20, self.status.cast_unsigned());
                put16(&mut end, 24, 1);
                s.emit(0, 109, 0, 0, slot.peer, &end);
            }
            19 if self.running => {
                self.slot = None;
                self.running = false;
            }
            _ => return Err(-2),
        }
        self.commands.push(cmd);
        Ok(Vec::new())
    }
}

impl Station {
    pub(super) fn proxd(&mut self, set: bool, value: &[u8]) -> Reply {
        if !set {
            let api = self.timing.as_ref().ok_or(-23i16)?.version;
            if value.len() < 12
                || !matches!(value.u16_at(0), 0x300 | 0x400)
                || value[2..12] != [12, 0, 1, 0, 4, 0, 0, 0, 0, 0]
                || value[12..].iter().any(|&b| b != 0)
            {
                return Err(-2);
            }
            let mut reply = value[..12].to_vec();
            put16(&mut reply, 0, api);
            return Ok(reply);
        }

        let mut engine = self.timing.take().ok_or(-23i16)?;
        let result = engine.command(self, value);
        self.timing = Some(engine);
        result
    }
}
