//! Independent firmware peer for the Wi-Fi Aware iovar and event ABIs.
//! Responses are matched by subcommand within a batch. Earlier commands
//! stay committed on rejection. No RF, timing, key or peer emulation.
use super::{Reply, Station};
use hw::ByteSource;
use std::collections::BTreeMap;

#[derive(Debug, Default)]
/// Stateful NAN module. Install in [`Station::nan`] to opt in.
pub struct Nan {
    /// Firmware module allocated.
    pub initialized: bool,
    /// Cluster enabled.
    pub enabled: bool,
    /// NAN management address.
    pub address: Option<[u8; 6]>,
    /// Cluster ID.
    pub cluster: [u8; 6],
    /// Master preference and random factor.
    pub election: Option<(u8, u8)>,
    /// Raw control words from both configuration operations.
    pub flags: [u32; 3],
    /// Subscribed reason mask.
    pub mask: [u8; 16],
    /// Ordered subcommand trace.
    pub commands: Vec<u16>,
    /// Reject one subcommand by its zero-based position in the next
    /// batch. The status is a signed 32-bit firmware value.
    pub reject: Option<(u8, i32)>,
    /// Local data interfaces by ifidx.
    pub interfaces: BTreeMap<u8, [u8; 6]>,
    /// Allocated paths by ID, mapped to a local data address.
    pub paths: BTreeMap<u8, [u8; 6]>,
    services: BTreeMap<u8, Service>,
}

#[derive(Debug)]
struct Service {
    subscribe: bool,
    suspendable: bool,
    suspended: bool,
}

fn tlv(id: u16, data: &[u8]) -> Vec<u8> {
    let mut v = Vec::new();
    v.extend(id.to_le_bytes());
    v.extend((data.len() as u16).to_le_bytes());
    v.extend(data);
    v.resize(v.len().next_multiple_of(4), 0);
    v
}
fn options(mut bytes: &[u8]) -> Result<(), i32> {
    while !bytes.is_empty() {
        if bytes.len() < 4 {
            return Err(-2);
        }
        let end = 4 + usize::from(bytes.u16_at(2));
        let size = end.next_multiple_of(4);
        if bytes.len() < size || bytes[end..size].iter().any(|b| *b != 0) {
            return Err(-2);
        }
        bytes = &bytes[size..];
    }
    Ok(())
}
fn caps() -> Vec<u8> {
    let mut base = [0; 40];
    base[..4].copy_from_slice(&0x4808_0000u32.to_le_bytes());
    base[8..16].copy_from_slice(&[4, 4, 1, 1, 2, 4, 4, 1]);
    for (i, value) in [255u16, 128, 192, 255, 128, 0, 384, 512]
        .into_iter()
        .enumerate()
    {
        base[16 + i * 2..18 + i * 2].copy_from_slice(&value.to_le_bytes());
    }
    base[32..36].copy_from_slice(&[4, 4, 7, 0]);
    let mut result = tlv(0x0801, &base);
    let mut extra = [0; 36];
    extra[..14].copy_from_slice(&base[..14]);
    extra[15] = 4;
    result.extend(tlv(0x0802, &extra));
    result
}

impl Station {
    /// Inject an inner NAN reason and original XTLV bytes. Both the
    /// WLC event mask and the NAN reason mask gate delivery.
    pub fn nan_notice(&mut self, reason: u8, payload: &[u8]) -> bool {
        let Some(nan) = self.nan.take() else {
            return false;
        };
        let delivered = nan.notify(self, reason, payload);
        self.nan = Some(nan);
        delivered
    }

    pub(crate) fn clear_nan(&mut self) {
        if let Some(nan) = &mut self.nan {
            for id in nan.interfaces.keys() {
                self.interfaces.remove(id);
            }
            *nan = Nan::default();
        }
    }

    pub(super) fn nan_batch(&mut self, set: bool, data: &[u8]) -> Reply {
        let mut nan = self.nan.take().ok_or(-23i16)?;
        let result = nan.execute(self, set, data);
        self.nan = Some(nan);
        result
    }
}

impl Nan {
    /// Whether the service is active and awake.
    pub fn active(&self, id: u8) -> bool {
        self.services.get(&id).is_some_and(|s| !s.suspended)
    }

    fn notify(&self, station: &mut Station, reason: u8, data: &[u8]) -> bool {
        if !self.initialized || !(1..=128).contains(&reason) || data.len() > u16::MAX as usize - 74
        {
            return false;
        }
        let bit = reason - 1;
        if self.mask[usize::from(bit / 8)] & (1 << (bit % 8)) == 0 {
            return false;
        }
        let event = if matches!(reason, 5 | 8 | 46) {
            159
        } else {
            158
        };
        let n = station.pending.len();
        station.emit_status(
            0,
            event,
            (0, u32::from(reason)),
            0,
            self.address.unwrap_or(station.mac),
            data,
        );
        station.pending.len() > n
    }

    fn execute(&mut self, station: &mut Station, set: bool, input: &[u8]) -> Reply {
        if input.len() < 4
            || input.u16_at(0) != 0x8000
            || input[2] == 0
            || input[3] != u8::from(set)
        {
            return Err(-2);
        }
        let mut out = if set { b"nan\0".to_vec() } else { vec![] };
        let count = out.len() + 2;
        out.extend([0, 128, 0, 0]);
        let mut at = 4;
        for index in 0..input[2] {
            let bytes = input.get(at..).ok_or(-2i16)?;
            if bytes.len() < 8 || bytes.u32_at(4) != 1 {
                return Err(-2);
            }
            let id = bytes.u16_at(0);
            let n = 4 + usize::from(bytes.u16_at(2));
            let end = n.next_multiple_of(4);
            if n < 8 || end > bytes.len() || bytes[n..end].iter().any(|b| *b != 0) {
                return Err(-2);
            }
            self.commands.push(id);
            let reply = if let Some((i, code)) = self.reject
                && i == index
            {
                self.reject = None;
                Err(code)
            } else {
                self.command(station, set, id, &bytes[8..n])
            };
            let mut body = reply
                .as_ref()
                .err()
                .copied()
                .unwrap_or(0)
                .to_le_bytes()
                .to_vec();
            if let Ok(payload) = &reply {
                body.extend(payload);
            }
            out.extend(tlv(id, &body));
            out[count] += 1;
            if reply.is_err() {
                return Ok(out);
            }
            at += end;
        }
        if input[at..].iter().any(|b| *b != 0) {
            return Err(-2);
        }
        Ok(out)
    }

    fn command(
        &mut self,
        station: &mut Station,
        set: bool,
        id: u16,
        v: &[u8],
    ) -> Result<Vec<u8>, i32> {
        match (set, id, v) {
            (false, 0, [0, 0]) => return Ok(vec![1, 3]),
            (true, 0x0101, [1]) => self.initialized = true,
            (true, 0x0101, [0]) if !self.enabled && self.interfaces.is_empty() => {
                self.initialized = false;
                self.address = None;
                self.mask = [0; 16];
                self.flags = [0; 3];
            }
            _ if !self.initialized => return Err(-17),
            (false, 0x0802, _) if v == [0; 40] => return Ok(caps()),
            (true, 0x010c, _) if v.len() == 6 => self.cluster = v.array_at(0),
            (true, 0x010d, _) if v.len() == 6 && v[0] & 1 == 0 => {
                self.address = Some(v.array_at(0));
            }
            (_, 0x0114, [1, 0, 16, 0, ..]) if v.len() == 20 => {
                if set {
                    self.mask = v.array_at(4);
                } else {
                    let mut r = v.to_vec();
                    r[4..].copy_from_slice(&self.mask);
                    return Ok(r);
                }
            }
            (_, 0x0115, _) if v.len() == 4 => {
                if set {
                    self.flags[0] = v.u32_at(0);
                } else {
                    return Ok(self.flags[0].to_le_bytes().to_vec());
                }
            }
            (_, 0x0118, _) if v.len() == 8 => {
                if set {
                    self.flags[1] = v.u32_at(0);
                    self.flags[2] = v.u32_at(4);
                } else {
                    return Ok(self.flags[1..]
                        .iter()
                        .flat_map(|v| v.to_le_bytes())
                        .collect());
                }
            }
            (true, 0x0202, [factor, pref @ 1..=254, 0, 0]) => {
                self.election = Some((*pref, *factor));
            }
            (true, 0x0116, [1]) if station.up => {
                let mut result = [0; 60];
                result[..6].copy_from_slice(&self.address.ok_or(-2)?);
                result[6] = 1;
                result[8..14].copy_from_slice(&self.cluster);
                self.enabled = true;
                self.notify(station, 1, &tlv(0x0105, &result));
            }
            (true, 0x0116, [0]) if self.paths.is_empty() => {
                self.enabled = false;
                self.services.clear();
                self.notify(station, 11, &[]);
            }
            _ if !self.enabled => return Err(-17),
            (false, 0x0504 | 0x0505, _) | (true, 0x0506, _) => return self.path(id, v),
            (true, 0x0302..=0x0310, _) => self.discovery(station, id, v)?,
            _ => return Err(-2),
        }
        Ok(vec![])
    }

    fn discovery(&mut self, station: &mut Station, id: u16, v: &[u8]) -> Result<(), i32> {
        match (id, v) {
            (0x0302 | 0x0305, [0, 0, 1, 0 | 1 | 2 | 4 | 8 | 16, ..])
                if v.len() >= 20 && v[10] != 0 =>
            {
                options(&v[20..])?;
                self.services.insert(
                    v[10],
                    Service {
                        subscribe: id == 0x0305,
                        suspendable: v.u32_at(12) & (1 << 28) != 0,
                        suspended: false,
                    },
                );
            }
            (0x0304 | 0x0307, [service]) => {
                let sub = self.services.get(service).ok_or(-2)?.subscribe;
                if sub != (id == 0x0307) {
                    return Err(-2);
                }
                self.services.remove(service);
                self.notify(
                    station,
                    7,
                    &tlv(0x0307, &[*service, 2, u8::from(sub), 0, 0, 0, 0, 0]),
                );
            }
            (0x0310, [service, state @ 0..=1]) => {
                let s = self.services.get_mut(service).ok_or(-2)?;
                if !s.suspendable {
                    return Err(-2);
                }
                s.suspended = *state == 1;
                self.notify(station, 56, &tlv(0x0317, &[*state + 1, 0, 0, 0]));
            }
            (0x030a, _) if v.len() >= 14 && self.active(v[0]) => {
                options(&v[14..])?;
                if v.u16_at(12) != 0
                    && (v.len() < 18 || v.u16_at(14) != 0x0301 || v.u16_at(16) != v.u16_at(12))
                {
                    return Err(-2);
                }
                let mut result = vec![1, 1, v[8], v[9], 2, 0, 8, 0];
                result.extend(tlv(0x030b, &v[..2]));
                self.notify(station, 31, &tlv(0x0134, &result));
            }
            _ => return Err(-2),
        }
        Ok(())
    }

    fn path(&mut self, id: u16, v: &[u8]) -> Result<Vec<u8>, i32> {
        let (key, address, offset) = match (id, v) {
            (0x0504, [0, ..]) if v.len() >= 34 => {
                let key = (1..=4).find(|k| !self.paths.contains_key(k)).ok_or(-22)?;
                (key, v.array_at(16), 34)
            }
            (0x0505, [0, accept @ 0..=1, 0, key, ..]) if v.len() >= 30 && *key != 0 => {
                if *accept == 0 {
                    options(&v[30..])?;
                    return Ok(vec![0; 4]);
                }
                (*key, v.array_at(18), 30)
            }
            (0x0506, [key, 1, 0, 0, 0, 0, 0, 0]) => {
                self.paths.remove(key).ok_or(-2)?;
                return Ok(vec![]);
            }
            _ => return Err(-2),
        };
        if !self.interfaces.values().any(|mac| *mac == address)
            || v[offset - 4..offset] != [0, 0, 255, 255]
            || self.paths.contains_key(&key)
        {
            return Err(-2);
        }
        options(&v[offset..])?;
        self.paths.insert(key, address);
        if id == 0x0505 {
            return Ok(vec![0; 4]);
        }
        let mut result = address.to_vec();
        result.extend([key, 0]);
        Ok(result)
    }
}
