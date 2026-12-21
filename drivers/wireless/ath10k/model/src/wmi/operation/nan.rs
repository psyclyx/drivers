//! Autonomous discovery engine. Validate the packed discovery bytes
//! independently of the host, including their separate WMI alignment.
use super::{ByteSource, Ctx, MacAddr, Model, Tlvs};
use std::collections::BTreeMap;

/// One admitted service.
#[derive(Debug)]
pub struct Service {
    /// Discovery name as transmitted to firmware.
    pub name: Vec<u8>,
    /// Solicited reply data.
    pub information: Vec<u8>,
    /// Lifetime in seconds.
    pub ttl: u16,
    /// Interval in discovery windows.
    pub period: u16,
}

/// Synthetic firmware discovery state. Tests advance matches and
/// expirations explicitly, without radio timers.
#[derive(Default, Debug)]
pub struct Discovery {
    /// Low and high cluster IDs, master preference and 5 GHz support.
    pub cluster: Option<([u16; 2], u8, bool)>,
    /// Registered publications.
    pub publications: BTreeMap<u8, Service>,
    /// Registered subscriptions.
    pub subscriptions: BTreeMap<u8, Service>,
    pub(super) found: Option<(u8, u32, MacAddr)>,
}

fn field<'a>(fields: &mut &'a [u8], ty: u16) -> Option<&'a [u8]> {
    if fields.len() < 4 || fields.u16_at(0) != ty {
        return None;
    }
    let (value, rest) = fields[4..].split_at_checked(usize::from(fields.u16_at(2)))?;
    *fields = rest;
    Some(value)
}

fn service(bytes: &[u8], publish: bool) -> Option<Service> {
    let (fixed, mut fields) = bytes.split_at_checked(8)?;
    let ttl = fixed.u16_at(0);
    let period = fixed.u16_at(2);
    if fixed.u32_at(4) != if publish { 11 } else { 0 }
        || ttl == 0
        || !matches!(period, 1 | 2 | 4 | 8 | 16)
    {
        return None;
    }
    let name = field(&mut fields, 0)?;
    if !(1..=255).contains(&name.len()) || core::str::from_utf8(name).is_err() {
        return None;
    }
    let info = field(&mut fields, 4).unwrap_or_default();
    if info.len() > 1024 || publish && field(&mut fields, 17)? != [0; 4] {
        return None;
    }
    fields.is_empty().then(|| Service {
        name: name.to_vec(),
        information: info.to_vec(),
        ttl,
        period,
    })
}

fn frame(code: u16, handle: u16, transaction: u16, body: &[u8]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for word in [1 + 16 * code, 8 + body.len() as u16, handle, transaction] {
        bytes.extend_from_slice(&word.to_le_bytes());
    }
    bytes.extend_from_slice(body);
    bytes
}

impl Model {
    fn emit_nan(&mut self, cx: &mut Ctx, data: &[u8], credit: Option<u8>) {
        self.response(cx, 0x28001, credit, |w| {
            w.words(258, &[data.len() as u32]).unwrap();
            w.push(17, data).unwrap();
            if data.u16_at(0) == 23 * 16 + 1 {
                let mut field = qca_fw::wmi::Writer::array(w.reserve(18, 16).unwrap());
                field
                    .words(765, &[0, u32::from(data.u16_at(8) != 0), 3])
                    .unwrap();
            }
        });
    }
    /// Match one subscription with a particular peer. The caller
    /// supplies a nonzero in-band discovery instance.
    pub fn nan_match(
        &mut self,
        cx: &mut Ctx,
        subscription: u8,
        instance: u32,
        peer: MacAddr,
        info: &[u8],
    ) -> bool {
        let d = &mut self.radio.nan;
        if !d.subscriptions.contains_key(&subscription)
            || !peer.is_valid()
            || instance == 0
            || info.len() > 1024
        {
            return false;
        }
        d.found = Some((subscription, instance, peer));
        let mut body = instance.to_le_bytes().to_vec();
        body.extend_from_slice(&[0; 4]);
        body.extend_from_slice(&[2, 32, 6, 0]);
        body.extend_from_slice(&peer.0);
        body.extend_from_slice(&[4, 0]);
        body.extend_from_slice(&(info.len() as u16).to_le_bytes());
        body.extend_from_slice(info);
        self.emit_nan(cx, &frame(13, u16::from(subscription), 0, &body), None);
        true
    }
    /// Expire an active subscription as a normal or piggybacked WoW event.
    pub fn nan_expire(&mut self, cx: &mut Ctx, subscription: u8, wake: Option<u8>) -> bool {
        let d = &mut self.radio.nan;
        if d.subscriptions.remove(&subscription).is_none() {
            return false;
        }
        d.drop_match(subscription);
        let msg = frame(15, u16::from(subscription), 0, &3u32.to_le_bytes());
        if let Some(vdev) = wake {
            self.response(cx, 0x13001, None, |w| {
                w.words(49, &[u32::from(vdev), 0, 28, 0, 0]).unwrap();
                w.push(18, &[]).unwrap();
                let field = w.reserve(17, 4 + 12 + msg.len()).unwrap();
                field[..4].copy_from_slice(&(12 + msg.len() as u32).to_le_bytes());
                let mut data = qca_fw::wmi::Writer::array(&mut field[4..]);
                data.words(258, &[msg.len() as u32]).unwrap();
                data.push(17, &msg).unwrap();
            });
        } else {
            self.emit_nan(cx, &msg, None);
        }
        true
    }

    pub(super) fn nan_command(
        &mut self,
        cx: &mut Ctx,
        body: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        let mut fields = Tlvs::new(body);
        let n = fields.next()?.ok()?.value.u32_at(0) as usize;
        let data = fields.next()?.ok()?;
        let host = fields.next()?.ok()?;
        if fields.next().is_some()
            || data.tag != 17
            || host.tag != 18
            || n < 8
            || n > data.value.len()
            || data.value.len() != n.next_multiple_of(4)
            || data.value[n..].iter().any(|b| *b != 0)
            || host.value.len() != 12
            || host.value.u32_at(0) != (753 << 16) | 8
            || host.value.u32_at(4) != 0
            || host.value.u32_at(8) != 4
        {
            return None;
        }
        let record = &data.value[..n];
        if record[0] & 15 != 1 || usize::from(record.u16_at(2)) != n {
            return None;
        }
        let code = record.u16_at(0) >> 4;
        let txn = record.u16_at(6);
        let status = self.rejected();
        let mut handle = record.u16_at(4);
        let mut reply = status.to_le_bytes().to_vec();
        if status == 0 {
            let d = &mut self.radio.nan;
            let mut fields = &record[8..];
            match code {
                22 if d.cluster.is_none() && handle == 0 => {
                    let low = read16(&mut fields, 4111)?;
                    let high = read16(&mut fields, 4112)?;
                    let [preference] = *field(&mut fields, 4110)? else {
                        return None;
                    };
                    let [five] = *field(&mut fields, 4102)? else {
                        return None;
                    };
                    if low > high || !fields.is_empty() || five > 1 || matches!(preference, 1 | 255)
                    {
                        return None;
                    }
                    d.cluster = Some(([low, high], preference, five == 1));
                }
                33 if fields.is_empty() && handle == 0 => {
                    reply = [0u32, 0, 1, 2, 3, 255, 128, 256, 1024]
                        .into_iter()
                        .flat_map(u32::to_le_bytes)
                        .collect();
                }
                24 if d.cluster.is_some() && fields.is_empty() && handle == 0 => {
                    *d = Discovery::default();
                }
                3 | 9 if d.cluster.is_some() && handle == u16::MAX => {
                    let request = service(fields, code == 3)?;
                    let (set, max) = if code == 3 {
                        (&mut d.publications, 2)
                    } else {
                        (&mut d.subscriptions, 3)
                    };
                    let free = (1..=max).find(|h| !set.contains_key(h))?;
                    set.insert(free, request);
                    handle = u16::from(free);
                }
                5 | 11 if fields.is_empty() => {
                    let id = u8::try_from(handle).ok()?;
                    if code == 5 {
                        d.publications.remove(&id)?;
                    } else {
                        d.subscriptions.remove(&id)?;
                        d.drop_match(id);
                    }
                }
                _ => return None,
            }
        } else if code == 33 {
            reply.resize(8, 0);
        }
        self.emit_nan(cx, &frame(code + 1, handle, txn, &reply), credit);
        Some(())
    }
}

impl Discovery {
    fn drop_match(&mut self, id: u8) {
        if self.found.is_some_and(|(s, _, _)| s == id) {
            self.found = None;
        }
    }
}

fn read16(fields: &mut &[u8], ty: u16) -> Option<u16> {
    Some(u16::from_le_bytes(field(fields, ty)?.try_into().ok()?))
}
