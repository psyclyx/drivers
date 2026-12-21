//! Synthetic host-directed scan engine. No automatic handoffs.
use super::{ByteSource, Ctx, Engine, MacAddr, Model, Tlvs};

pub(super) fn schema(id: u32) -> Option<(u16, usize)> {
    Some(match id {
        0xb001 => (111, 20),
        0xb002 => (112, 40),
        0xb003 => (113, 32),
        0xb004 => (114, 16),
        0xb005 => (174, 8),
        0xb006 => (205, 16),
        0xb007 => (266, 8),
        0xb00b => (389, 32),
        0xb010 => (680, 32),
        0xb012 => (737, 4),
        0xb018 => (870, 4),
        0x1d00f => (404, 52),
        0x3d001 => (711, 8),
        0x3d002 => (712, 44),
        _ => return None,
    })
}

/// Parameters retained for a single station.
#[derive(Default, Debug)]
pub struct Roaming {
    /// Activated scan mode.
    pub mode: u32,
    /// Last provisioned frequency cache.
    pub channels: Vec<u32>,
    /// Configured SSID.
    pub ssid: Vec<u8>,
    /// Avoided, allowed and preferred table lengths.
    pub filter: [u32; 3],
    /// A neighbor report subscription.
    pub neighbors: bool,
    /// Number of immediate neighbor report requests.
    pub requests: usize,
    /// Scan period.
    pub period: u32,
    /// Last low threshold.
    pub threshold: i32,
    /// Current BTM selection flags.
    pub btm: u32,
    monitor: [u32; 13],
}

fn words(a: MacAddr) -> [u32; 2] {
    [a.0.u32_at(0), u32::from(a.0.u16_at(4))]
}
fn name(bytes: &[u8]) -> Option<&[u8]> {
    let n = bytes.u32_at(0) as usize;
    bytes.get(4..)?.get(..n)
}
fn check(body: &[u8], schema: &[(u16, usize)]) -> Option<()> {
    let mut tlvs = Tlvs::new(body).skip(1);
    for &(tag, n) in schema {
        let t = tlvs.next()?.ok()?;
        if t.tag != tag || t.value.len() != n {
            return None;
        }
    }
    tlvs.next().is_none().then_some(())
}

impl Model {
    /// Sample a configured link and return true when it generated a breach report.
    pub fn sample_signal(&mut self, cx: &mut Ctx, id: u8, value: i32) -> bool {
        let Some(port) = self.radio.ports.get(&id) else {
            return false;
        };
        let Some(bssid) = port.bssid else {
            return false;
        };
        let thresholds = port.roaming.monitor;
        let mut mask = 0;
        for i in 0..6 {
            let level = thresholds[3 + i].cast_signed();
            if (i < 3 && value <= level) || (i >= 3 && value >= level) {
                mask |= 1 << i;
            }
        }
        mask &= thresholds[2];
        if mask == 0 {
            return false;
        }
        let [lo, hi] = words(bssid);
        self.response(cx, 0x1d014, None, |w| {
            w.words(
                405,
                &[
                    u32::from(id),
                    thresholds[1],
                    mask,
                    value.cast_unsigned(),
                    lo,
                    hi,
                ],
            )
            .unwrap();
        });
        true
    }
    fn history(&mut self, cx: &mut Ctx, vdev: u8, credit: Option<u8>) -> Option<()> {
        let p = self.radio.ports.get(&vdev)?;
        let [lo, hi] = words(p.bssid?);
        self.response(cx, 0xb005, credit, |w| {
            w.words(738, &[u32::from(vdev), 2]).unwrap();
            for (tag, data) in [
                (16, &[3u32, 3][..]),
                (19, &[20, 0, 40, 1]),
                (16, &[1, 2]),
                (16, &[2412, 5180, 5200]),
                (19, &[lo, hi, lo, hi]),
                (16, &[0, 0]),
                (19, &[0, 0, 0, 0]),
                (16, &[1, 2]),
                (19, &[3, 8, 2, 9]),
                (19, &[0x0022, 1, 0x0044, 2, 0x0066, 3]),
                (16, &[11, 22, 33]),
                (16, &[2412, 5180, 5200]),
                (16, &[21, 26, 37]),
            ] {
                w.words(tag, data).unwrap();
            }
        });
        Some(())
    }
    fn frequencies(&mut self, cx: &mut Ctx, id: u8, credit: Option<u8>) -> Option<()> {
        let r = &self.radio.ports.get(&id)?.roaming;
        let channels = r.channels.clone();
        let mut fixed = [0u8; 44];
        fixed[0] = id;
        fixed[4] = u8::try_from(r.ssid.len()).ok()?;
        fixed[8..8 + r.ssid.len()].copy_from_slice(&r.ssid);
        fixed[40] = 1;
        self.response(cx, 0xb00a, credit, |w| {
            w.push(871, &fixed).unwrap();
            w.words(16, &channels).unwrap();
        });
        Some(())
    }
    pub(super) fn roam_command(
        &mut self,
        cx: &mut Ctx,
        id: u32,
        body: &[u8],
        v: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        let index = v.u32_at(if matches!(id, 0xb001 | 0xb005) { 4 } else { 0 });
        let key = u8::try_from(index).ok()?;
        let reject = self.rejected() != 0;
        let p = self.radio.ports.get_mut(&key)?;
        if p.role[0] != 2 || p.bssid.is_none() || id != 0x1d00f && !self.cfg.roaming {
            return None;
        }
        let r = &mut p.roaming;
        match id {
            0xb001 => {
                check(
                    body,
                    &[
                        (77, 168),
                        (18, 0),
                        (18, 0),
                        (18, 0),
                        (18, 0),
                        (18, 0),
                        (17, 0),
                    ],
                )?;
                let scan = Tlvs::find(body, 77).ok()?;
                if scan.u32_at(48) == 0 || v.u32_at(0) > 3 || v.u32_at(8) > 1 {
                    return None;
                }
                if !reject {
                    r.mode = v.u32_at(0);
                }
                if v[8] != 0 {
                    self.response(cx, 0xb001, credit, |w| {
                        w.words(48, &[index, 7, 0, if reject { 5 } else { 4 }, 0, 0])
                            .unwrap();
                    });
                    return Some(());
                }
            }
            0xb002 => {
                check(body, &[(18, 40), (18, 12), (18, 20), (18, 20), (18, 16)])?;
                for (item, expected) in Tlvs::new(body).skip(1).zip([388, 427, 452, 674, 931]) {
                    let mut tlvs = Tlvs::new(item.ok()?.value);
                    if tlvs.next()?.ok()?.tag != expected || tlvs.next().is_some() {
                        return None;
                    }
                }
                r.threshold = v.u32_at(4).cast_signed();
            }
            0xb003 => r.period = v.u32_at(4),
            0xb004 => {}
            0xb005 => {
                check(
                    body,
                    &[
                        (175, 72),
                        (685, 208),
                        (18, 0),
                        (18, 0),
                        (18, 0),
                        (18, 0),
                        (16, 0),
                    ],
                )?;
                let profile = Tlvs::find(body, 175).ok()?;
                if Tlvs::find(body, 685).ok()?.u32_at(0) != u32::MAX {
                    return None;
                }
                r.ssid = name(&profile[8..44])?.to_vec();
            }
            0xb006 if v.u32_at(8) <= 80 => {
                let n = v.u32_at(8) as usize;
                check(body, &[(16, n * 4)])?;
                let bytes = Tlvs::find(body, 16).ok()?;
                r.channels = bytes
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .copied()
                    .map(u32::from_le_bytes)
                    .collect();
            }
            0xb007 if v.u32_at(4) == 1 && r.mode != 0 => {}
            0xb00b => {
                let [avoid, allow, prefer] = [v.u32_at(12), v.u32_at(16), v.u32_at(20)];
                if avoid > 16 || allow > 8 || prefer > 16 {
                    return None;
                }
                check(
                    body,
                    &[
                        (19, avoid as usize * 8),
                        (19, allow as usize * 36),
                        (19, prefer as usize * 8),
                        (16, prefer as usize * 4),
                        (18, 0),
                        (18, 0),
                    ],
                )?;
                r.filter = [avoid, allow, prefer];
            }
            0xb010 => r.btm = v.u32_at(4),
            0xb012 => return self.history(cx, key, credit),
            0xb018 => return self.frequencies(cx, key, credit),
            0x1d00f if v.u32_at(8) < 64 => r.monitor = core::array::from_fn(|i| v.u32_at(i * 4)),
            0x3d001 => {
                if v.u32_at(4) == 1 {
                    check(body, &[(18, 64)])?;
                    let neighbor = Tlvs::find(Tlvs::find(body, 18).ok()?, 713).ok()?;
                    if neighbor.len() != 60 {
                        return None;
                    }
                    name(&neighbor[24..])?;
                } else if v.u32_at(4) != 0 {
                    return None;
                }
                r.neighbors = v[4] != 0;
            }
            0x3d002 if v.u32_at(4) == 1 => {
                name(&v[8..])?;
                r.requests += 1;
            }
            _ => return None,
        }
        if let Some(eid) = credit {
            self.message(cx, Engine::Event, eid, &[], credit);
        }
        Some(())
    }
}
