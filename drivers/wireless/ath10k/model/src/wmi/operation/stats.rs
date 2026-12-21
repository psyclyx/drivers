//! Synthetic telemetry for each configured interface and its mapped peers.
use super::{ByteSource, Ctx, Engine, MacAddr, Model, svc};
use qca_fw::wmi::Writer;

fn record(mac: MacAddr, n: usize) -> Vec<u32> {
    let mut v = vec![0; n];
    v[0] = mac.0.u32_at(0);
    v[1] = u32::from(mac.0.u16_at(4));
    v
}
impl Model {
    /// Emit one log fragment when any of the event bits is selected.
    pub fn packet_log(&mut self, cx: &mut Ctx, event: u32, fragment: &[u8]) {
        if self.radio.log_filter & event == 0 {
            return;
        }
        if let Some(endpoint) = self.endpoint(svc::PKT_LOG) {
            self.message(cx, Engine::Log, endpoint, fragment, None);
        } else if let Some(endpoint) = self.endpoint(svc::HTT_DATA_MSG) {
            let mut b = vec![8, 0];
            b.extend_from_slice(&(fragment.len() as u16).to_le_bytes());
            b.extend_from_slice(fragment);
            self.message(cx, Engine::Data, endpoint, &b, None);
        }
    }
    pub(super) fn counters(
        &mut self,
        cx: &mut Ctx,
        id: u32,
        v: &[u8],
        mut credit: Option<u8>,
    ) -> Option<()> {
        let vdev = u8::try_from(v.u32_at(4)).ok()?;
        let request = v.u32_at(0);
        if !self.radio.ports.contains_key(&vdev) {
            return None;
        }
        let peers: Vec<_> = self
            .radio
            .peers
            .keys()
            .filter(|(port, mac)| {
                *port == vdev
                    && (v[8..14] == mac.0 || v[8..14] == [255; 6] || id == 0x1600c && request == 2)
            })
            .map(|(_, mac)| *mac)
            .collect();
        if id == 0x1600c && (!(1..=2).contains(&request) || v.u32_at(16) > 1) {
            return None;
        }
        let total = peers.len().div_ceil(8).max(1);
        for page in 0..total {
            let entries = &peers[(8 * page)..(8 * page + 8).min(peers.len())];
            let last = page + 1 == total;
            if id == 0x1600c {
                self.response(cx, 0x1600b, credit.take(), |w| {
                    w.words(
                        604,
                        &[u32::from(vdev), entries.len() as u32, u32::from(!last)],
                    )
                    .unwrap();
                    let mut records = Writer::array(w.reserve(18, 116 * entries.len()).unwrap());
                    for (i, &mac) in entries.iter().enumerate() {
                        let mut p = record(mac, 28);
                        p[2..10].copy_from_slice(&[1024, 1, 17, 0, 4096, 3, 19, 0]);
                        p[10..18].copy_from_slice(&[
                            3,
                            2,
                            4,
                            7,
                            6000,
                            54000,
                            (-50i32).cast_unsigned(),
                            15,
                        ]);
                        p[18] = (-47i32).cast_unsigned();
                        p[26] = (i + 1) as u32;
                        p[27] = 1;
                        records.words(603, &p).unwrap();
                    }
                    w.words(
                        16,
                        &(1..=(entries.len() * (entries.len() + 1) / 2) as u32).collect::<Vec<_>>(),
                    )
                    .unwrap();
                    w.words(16, &vec![15; entries.len()]).unwrap();
                });
            } else {
                self.response(cx, 0x1d004, credit.take(), |w| {
                    let mut head = [0; 13];
                    head[0] = request;
                    head[7] = v.u32_at(16);
                    head[11] = 1 << 31 | u32::from(last);
                    let mut data = Vec::new();
                    if request & 4 != 0 && page == 0 {
                        head[1] = 1;
                        data.extend([(-97i32).cast_unsigned(), 123, 231, 33, 100, 5, 20]);
                        data.extend(1..=38);
                    }
                    if request & 8 != 0 && page == 0 {
                        head[2] = 1;
                        data.push(u32::from(vdev));
                        data.extend(1..=40);
                    }
                    if request & 1 != 0 {
                        head[3] = entries.len() as u32;
                        for &mac in entries {
                            let mut peer = record(mac, 5);
                            peer[2..].copy_from_slice(&[(-64i32).cast_unsigned(), 6000, 54000]);
                            data.extend(peer);
                        }
                    }
                    for (mask, idx, words) in [(16, 4, 6), (128, 6, 39), (2048, 8, 3)] {
                        if request & mask != 0 && page == 0 {
                            head[idx] = 1;
                            data.extend(1..=words);
                        }
                    }
                    if request & 1024 != 0 {
                        head[9] = entries.len() as u32;
                        for &mac in entries {
                            let mut peer = record(mac, 11);
                            peer[2..9].copy_from_slice(&[9, 500, 520, 12, 11, 3, 0x8000_0010]);
                            data.extend(peer);
                        }
                    }
                    if request & 16384 != 0 && page == 0 {
                        head[12] = 1;
                        data.extend(1..=15);
                    }
                    w.words(70, &head).unwrap();
                    w.words(17, &data).unwrap();
                });
            }
        }
        Some(())
    }
}
