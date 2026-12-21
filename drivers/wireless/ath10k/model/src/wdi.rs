//! Independent firmware and accelerator peer for the 64-bit WDI rings.
//! Transfers run to completion in one step. The caller routes the resulting
//! firmware doorbell writes to a separate GSI model when present.
use super::{BusAddr, ByteSource, Ctx, Engine, Fault, Model, r, svc};

/// State reconstructed from CE5 registers and HTT messages.
#[derive(Debug, Default)]
pub struct Accelerator {
    /// TX and RX running state.
    pub active: [bool; 2],
    /// GSI doorbells, TX then RX.
    pub bells: [BusAddr; 2],
    /// TX completion, CE source, RX ready and RX completion ring bases.
    pub rings: [BusAddr; 4],
    /// CE cursor, RX read and RX2 completion writebacks.
    pub indices: [BusAddr; 3],
    /// Observed opcodes.
    pub operations: Vec<u16>,
    /// Firmware writes for the external GSI device.
    pub writes: Vec<(BusAddr, u32)>,
    /// Active sharing threshold or zero.
    pub quota: u64,
    count: [u32; 3],
    tx_r: u32,
    tx_w: u32,
    ce: u32,
    rx: u32,
    sharing: [u64; 8],
    bytes: u64,
    sent: u32,
    received: u32,
    deferred: Option<Vec<u8>>,
}

fn event(op: u16, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![0x14, 0];
    b.extend_from_slice(&op.to_le_bytes());
    b.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    b.extend_from_slice(payload);
    b
}

impl Accelerator {
    fn response(&mut self, b: &[u8]) -> Option<Vec<u8>> {
        let op = b.u16_at(2);
        let mut payload = Vec::new();
        match (op, b.len()) {
            (0, 4) if self.active == [true, false] => self.active[0] = false,
            (1, 4) if self.active == [false, false] => self.active[0] = true,
            (2, 4) if self.active == [true, true] => self.active[1] = false,
            (3, 4) if self.active == [true, false] => self.active[1] = true,
            (4, 4) => {
                for word in [
                    self.rings[0].0 as u32,
                    self.count[0],
                    self.bells[0].0 as u32,
                    self.tx_w,
                    self.tx_w,
                    self.sent,
                    self.sent,
                    u32::from(!self.active[0]),
                    0,
                    self.rings[2].0 as u32,
                    self.count[2],
                    self.bells[1].0 as u32,
                    self.rx,
                    self.rx,
                    self.indices[1].0 as u32,
                    self.rx,
                    self.rx,
                    self.received,
                    self.received,
                    0,
                    0,
                    u32::from(!self.active[1]),
                    0,
                ] {
                    payload.extend_from_slice(&word.to_le_bytes());
                }
            }
            (5, 8) if b.u32_at(4) <= 1 => {
                for value in self.sharing {
                    payload.extend_from_slice(&value.to_le_bytes());
                }
                if b[4] == 1 {
                    self.sharing.fill(0);
                }
            }
            (6, 16) if b.u32_at(4) == u32::from(b.u64_at(8) != 0) => {
                let bytes = b.u64_at(8);
                let accepted = bytes == 0 || bytes > self.bytes;
                if accepted {
                    self.quota = bytes;
                }
                payload.extend_from_slice(&u32::from(accepted).to_le_bytes());
                payload.extend_from_slice(&self.bytes.to_le_bytes());
            }
            _ => return None,
        }
        self.operations.push(op);
        Some(event(op, &payload))
    }
    fn account(&mut self, tx: bool, frame: &[u8]) -> bool {
        let i = 4 * usize::from(tx) + 2 * usize::from(frame[12..14] == [0x86, 0xdd]);
        self.sharing[i] += 1;
        self.sharing[i + 1] += frame.len() as u64;
        self.bytes += frame.len() as u64;
        if self.quota != 0 && self.bytes >= self.quota {
            self.quota = 0;
            true
        } else {
            false
        }
    }
    fn transmit(&mut self, cx: &mut Ctx, header: &[u8; 28], data: &[u8]) -> Option<Vec<u8>> {
        if !self.active[0]
            || data.len() > 1970
            || header[..10] != [0; 10]
            || header[11..14] != [0; 3]
        {
            return None;
        }
        let tx = self.rings[0];
        let addr = BusAddr(cx.read_u64_le(tx.offset(u64::from(self.tx_r) * 8)));
        let ce = self.rings[1].offset(u64::from(self.ce) * 16);
        if addr.0 == 0 || cx.read_u32_le(ce.offset(4)) & !31 != 0x0040_00a0 {
            return None;
        }
        let bytes = data.len() + 14;
        let a = addr.offset(50);
        cx.write(a, header);
        cx.write(a.offset(28), data);
        cx.write(a, &(bytes as u16).to_le_bytes());
        cx.write_u32_le(ce, addr.0 as u32);
        cx.write_u32_le(ce.offset(4), 0x0040_00a0 | (addr.0 >> 32) as u32);
        let from = BusAddr(cx.read_u64_le(ce) & 0x1f_ffff_ffff);
        let frame = BusAddr((from.0 & !0xffff_ffff) | u64::from(cx.read_u32_le(from.offset(44))));
        let mut out = vec![0; bytes];
        cx.read(frame, &mut out);
        self.tx_r = (self.tx_r + 1) & (self.count[0] - 1);
        self.ce = (self.ce + 1) & (self.count[1] - 1);
        cx.write_u32_le(self.indices[0], self.ce);
        cx.write_u64_le(tx.offset(u64::from(self.tx_w) * 8), from.0);
        self.tx_w = (self.tx_w + 1) & (self.count[0] - 1);
        self.writes.push((self.bells[0], self.tx_w));
        self.sent += 1;
        Some(out)
    }
    fn receive(&mut self, cx: &mut Ctx, addr: BusAddr, vdev: u8, frame: &[u8]) -> Option<Vec<u8>> {
        if !self.active[1] {
            return None;
        }
        let ready = self.rings[2].offset(u64::from(self.rx) * 16);
        let ret = self.rings[3].offset(u64::from(self.rx) * 8);
        cx.write(addr, frame);
        cx.write_u64_le(ready, addr.0);
        cx.write_u32_le(ready.offset(8), u32::from(vdev));
        cx.write_u32_le(ready.offset(12), frame.len() as u32);
        self.rx = (self.rx + 1) & (self.count[2] - 1);
        self.writes.push((self.bells[1], self.rx));
        let mut out = vec![0; cx.read_u32_le(ready.offset(12)) as usize];
        let packet = BusAddr(cx.read_u64_le(ready));
        cx.read(packet, &mut out);
        cx.write_u32_le(self.indices[1], self.rx);
        cx.write_u64_le(ret, packet.0);
        cx.write_u32_le(self.indices[2], self.rx);
        self.received += 1;
        Some(out)
    }
}

impl Model {
    /// Configured firmware resource view.
    pub const fn wdi(&self) -> Option<&Accelerator> {
        self.wdi.as_ref()
    }

    fn setup_wdi(&self, cx: &Ctx, b: &[u8]) -> Option<Accelerator> {
        let reg = |offset| self.reg(offset + 5 * r::STRIDE);
        let count = [b.u32_at(12), reg(r::SR_SIZE.offset), b.u32_at(40)];
        let ce = BusAddr(
            u64::from(reg(r::SR_BASE_ADDR_LO.offset))
                | (u64::from(reg(r::SR_BASE_ADDR_HI.offset)) << 32),
        );
        let tx = BusAddr(b.u64_at(4));
        if count
            .iter()
            .any(|n| !n.is_power_of_two() || !(2..=2048).contains(n))
            || u32::from(b.u16_at(2)) + 1 != count[0]
            || b.u32_at(68) != count[2]
            || b.u64_at(72) != b.u64_at(80)
            || b.u64_at(44) == b.u64_at(72)
            || b.u64_at(16) == b.u64_at(52)
            || reg(r::CTRL1.offset) & 0xaffff != 0x80200
            || reg(r::HOST_IE.offset) != 0
            || reg(r::MISC_IE.offset) != 0
            || reg(r::SR_WATERMARK.offset) != count[1]
        {
            return None;
        }
        for i in 0..u64::from(count[1]) {
            let a = ce.offset(i * 16);
            if cx.read_u64_le(a) != 0x0040_00a0_0000_0000 || cx.read_u64_le(a.offset(8)) != 128 {
                return None;
            }
        }
        for i in 0..u64::from(count[0] - 1) {
            let a = BusAddr(cx.read_u64_le(tx.offset(i * 8)));
            let mut h = [0; 64];
            cx.read(a, &mut h);
            if h.u32_at(0) != 0x07c0_4001
                || h.u16_at(6) < self.data.descriptors
                || h.u64_at(8) != a.0 + 20
                || h.u32_at(16) != u32::MAX
                || h[20..44] != [0; 24]
                || h.u32_at(44) != (a.0 + 64) as u32
            {
                return None;
            }
        }
        let tx_w = count[0] - 1;
        if cx.read_u64_le(tx.offset(u64::from(tx_w) * 8)) != 0 {
            return None;
        }
        Some(Accelerator {
            bells: [BusAddr(b.u64_at(16)), BusAddr(b.u64_at(52))],
            rings: [tx, ce, BusAddr(b.u64_at(32)), BusAddr(b.u64_at(60))],
            indices: [
                BusAddr(b.u64_at(24)),
                BusAddr(b.u64_at(44)),
                BusAddr(b.u64_at(72)),
            ],
            count,
            tx_w,
            ..Accelerator::default()
        })
    }

    pub(super) fn wdi_command(&mut self, cx: &mut Ctx, eid: u8, b: &[u8]) -> Option<()> {
        if b[0] == 8 && b.len() == 88 && self.wdi.is_none() {
            self.wdi = Some(self.setup_wdi(cx, b)?);
        } else if b[0] == 9 && b.len() >= 4 {
            let w = self.wdi.as_mut()?;
            let reply = w.response(b)?;
            if self.fault == Fault::WdiHold(b.u16_at(2)) {
                w.deferred = Some(reply);
            } else {
                self.message(cx, Engine::Data, eid, &reply, None);
            }
        } else {
            return None;
        }
        Some(())
    }

    /// Release an acknowledgement withheld by [`Fault::WdiHold`].
    pub fn release_wdi(&mut self, cx: &mut Ctx) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        let Some(reply) = self.wdi.as_mut().and_then(|w| w.deferred.take()) else {
            return false;
        };
        let eid = self.endpoint(svc::HTT_DATA_MSG).unwrap();
        self.message(cx, Engine::Data, eid, &reply, None);
        true
    }
    fn account_wdi(&mut self, cx: &mut Ctx, tx: bool, frame: &[u8]) {
        let w = self.wdi.as_mut().unwrap();
        if w.account(tx, frame) {
            let reply = event(7, &w.bytes.to_le_bytes());
            let eid = self.endpoint(svc::HTT_DATA_MSG).unwrap();
            self.message(cx, Engine::Data, eid, &reply, None);
        }
    }
    /// IPA consumes a free buffer and fills the fragment and CE5
    /// descriptors. Firmware returns the pointer and the frame bytes.
    pub fn wdi_tx(&mut self, cx: &mut Ctx, template: &[u8; 28], data: &[u8]) -> Option<Vec<u8>> {
        if !self.presence.is_present() {
            return None;
        }
        let w = self.wdi.as_mut()?;
        let frame = w.transmit(cx, template, data)?;
        let next = w.ce;
        self.set(r::SR_WR_INDEX.offset + 5 * r::STRIDE, next);
        self.set(r::CURRENT_SRRI.offset + 5 * r::STRIDE, next);
        let idx = BusAddr(
            u64::from(self.reg(r::CE_RRI_LOW.offset))
                | u64::from(self.reg(r::CE_RRI_HIGH.offset)) << 32,
        );
        cx.write_u32_le(idx.offset(20), next);
        self.account_wdi(cx, true, &frame);
        Some(frame)
    }
    /// Firmware and IPA borrow then synchronously recycle a posted HTT
    /// slot, recording both RX indication and return descriptors.
    pub fn wdi_rx(&mut self, cx: &mut Ctx, vdev: u8, frame: &[u8]) -> Option<Vec<u8>> {
        if !self.presence.is_present()
            || self.cfg.wmi && !self.radio.ports.get(&vdev).is_some_and(|p| p.ipa)
        {
            return None;
        }
        let capacity = self.data.slot_bytes.checked_sub(self.data.payload)?;
        if !(14..=capacity).contains(&frame.len())
            || cx.read_u32_le(self.data.index) == u32::from(self.data.head)
        {
            return None;
        }
        let w = self.wdi.as_mut()?;
        let slot = BusAddr(cx.read_u64_le(self.data.ring.offset(u64::from(self.data.head) * 8)));
        let out = w.receive(cx, slot.offset(self.data.payload as u64), vdev, frame)?;
        self.account_wdi(cx, false, &out);
        Some(out)
    }
}
