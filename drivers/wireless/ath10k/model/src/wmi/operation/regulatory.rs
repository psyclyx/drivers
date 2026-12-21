//! Firmware-side regulatory reports and dynamic transmit limits.
use super::{ByteSource, Ctx, Engine, Model, Tlvs};
use qca_fw::wmi::Writer;
pub(super) fn schema(id: u32) -> Option<(u16, usize)> {
    Some(match id {
        0x29001 => (261, 4),
        0x29002 => (276, 0),
        0x29004 => (524, 4),
        0x29006 => (590, 12),
        0x29007 => (708, 4),
        0x3a001 => (607, 8),
        0x3a002 => (610, 12),
        0x3a003 => (611, 4),
        0x3a004 => (647, 12),
        _ => return None,
    })
}

impl Model {
    /// A discovered country is advisory and leaves the selector unchanged.
    pub fn discovery(&mut self, cx: &mut Ctx, alpha: [u8; 3]) {
        if self.radio.discovery.is_some() {
            let code = u32::from_le_bytes([alpha[0], alpha[1], alpha[2], 0]);
            self.response(cx, 0x3a002, None, |w| w.words(612, &[code]).unwrap());
        }
    }
    fn database(&mut self, cx: &mut Ctx, v: &[u8], credit: Option<u8>) -> Option<()> {
        let kind = if v.len() == 8 { 0 } else { v.u32_at(4) };
        if kind > 2 {
            return None;
        }
        let value = v.u32_at(v.len() - 4);
        let mut codes = [u32::from_le_bytes(*b"00\0\0"), 100, 43];
        codes[kind as usize] = value;
        let status = self.rejected();
        if status == 0 {
            self.radio.country = Some((kind, value));
        }
        self.response(cx, 0x3a001, credit, |w| {
            w.words(
                609,
                &[
                    status, 0, codes[0], 1, codes[1], codes[2], 2, 0, 20, 40, 20, 80, 1, 2,
                ],
            )
            .unwrap();
            let mut rules = Writer::array(w.reserve(18, 48).unwrap());
            for [lo, hi, width, flags] in [
                [2402, 2482, 40, 0],
                [5170, 5250, 80, 8],
                [5250, 5330, 80, 3],
            ] {
                rules
                    .words(608, &[lo | hi << 16, width | 15 << 16 | 3 << 24, flags])
                    .unwrap();
            }
            let mut fcc = Writer::array(w.reserve(18, 8).unwrap());
            fcc.words(1111, &[2422 + (11 << 16)]).unwrap();
        });
        Some(())
    }
    fn limits(&mut self, v: &[u8], body: &[u8]) -> Option<u32> {
        let mode = v.u32_at(0);
        let n = v.u32_at(4) as usize;
        if n > 64 || v.u32_at(8) != 1 || !matches!((mode, n), (1..=5, 0) | (7 | 8, 1..)) {
            return None;
        }
        let bytes = Tlvs::find(body, 18).ok()?;
        let mut rows = Vec::new();
        for item in Tlvs::new(bytes) {
            let tlv = item.ok()?;
            if tlv.tag != 591 || tlv.value.len() != 20 {
                return None;
            }
            let row: [u32; 5] = core::array::from_fn(|i| tlv.value.u32_at(i * 4));
            if row[0] > 1 || row[1] > 1 || row[2] > 1 || row[4] > 7 {
                return None;
            }
            rows.push(row);
        }
        if rows.len() != n {
            return None;
        }
        let status = if mode == 8 { self.rejected() } else { 0 };
        if status == 0 {
            self.radio.limits = (mode, rows);
        }
        Some(status)
    }
    pub(super) fn regulatory(
        &mut self,
        cx: &mut Ctx,
        id: u32,
        body: &[u8],
        v: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        match id {
            0x29002 => {
                let modem = self.radio.modem;
                self.response(cx, 0x1d00a, credit, |w| {
                    w.words(71, &[u32::from(modem)]).unwrap();
                    let mut nested =
                        Writer::array(w.reserve(18, if modem { 12 } else { 0 }).unwrap());
                    if modem {
                        nested.words(72, &[2402, 2410]).unwrap();
                    }
                });
                return Some(());
            }
            0x3a001 | 0x3a004 => return self.database(cx, v, credit),
            0x3a002 => {
                let iface = self.radio.ports.get(&u8::try_from(v.u32_at(0)).ok()?)?;
                if iface.role[0] != 2 || self.radio.discovery.is_some() || v.u32_at(4) == 0 {
                    return None;
                }
                self.radio.discovery = Some([v.u32_at(0), v.u32_at(4), v.u32_at(8)]);
            }
            0x3a003 if self.radio.discovery?[0] == v.u32_at(0) => self.radio.discovery = None,
            0x29001 if v.u32_at(0) <= 1 => self.radio.modem = v[0] != 0,
            0x29004 if v.u32_at(0) <= 1 => self.radio.avoidance = v[0] != 0,
            0x29006 => {
                let result = self.limits(v, body)?;
                if v.u32_at(0) == 8 {
                    self.response(cx, 0x1d01c, credit, |w| w.words(699, &[result]).unwrap());
                    return Some(());
                }
            }
            0x29007 if v.u32_at(0) == 0 => {
                let (mode, rows) = self.radio.limits.clone();
                self.response(cx, 0x29002, credit, |w| {
                    w.words(709, &[mode, rows.len() as u32]).unwrap();
                    let mut nested = Writer::array(w.reserve(18, rows.len() * 20).unwrap());
                    for r in rows {
                        nested.words(710, &r[..4]).unwrap();
                    }
                });
                return Some(());
            }
            _ => return None,
        }
        if let Some(eid) = credit {
            self.message(cx, Engine::Event, eid, &[], credit);
        }
        Some(())
    }
}
