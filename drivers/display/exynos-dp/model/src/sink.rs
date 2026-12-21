//! A virtual receiver and E-DDC target, independent of the source state machine.
use crate::{Fault, ModelConfig};
use dp::{Drive, Link, dpcd as d};
use std::collections::{BTreeMap, VecDeque};

/// Synthetic base block with one 1080p60 detailed timing and an LPCM
/// extension. Tests can replace all blocks with [`Receiver::edid`].
#[must_use]
pub fn display() -> Vec<[u8; 128]> {
    let mut base = [0; 128];
    base[..8].copy_from_slice(&[0, 255, 255, 255, 255, 255, 255, 0]);
    base[18] = 1;
    base[19] = 4;
    base[20] = 0xa5;
    base[54..72].copy_from_slice(&[
        0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 88, 44, 0x45, 0, 0, 0, 0, 0, 0, 0x1e,
    ]);
    base[126] = 1;
    let mut cta = [0; 128];
    cta[..8].copy_from_slice(&[2, 3, 8, 0x40, 0x23, 0x0f, 0x7f, 7]);
    for b in [&mut base, &mut cta] {
        b[127] = b[..127].iter().fold(0u8, |sum, v| sum.wrapping_sub(*v));
    }
    vec![base, cta]
}

/// One observed AUX command. Empty I²C data denotes an address-only request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Transaction {
    /// Command nibble including MOT.
    pub command: u8,
    /// DPCD byte index or I²C device.
    pub address: u32,
    /// Actual read or written data.
    pub data: Vec<u8>,
    /// Hardware monitor status.
    pub status: u8,
}

/// DP receiver, including training status production and DDC.
pub struct Receiver {
    bytes: BTreeMap<u32, u8>,
    blocks: Vec<[u8; 128]>,
    segment: u8,
    offset: u8,
    requests: Vec<Transaction>,
    errors: VecDeque<u8>,
    nak: Option<u32>,
    max_clock: u8,
    max_eq: u8,
    max_lanes: u8,
    swing: u8,
    pre: u8,
    lost: bool,
    no_segment: bool,
    no_fec: bool,
    mot: bool,
}
impl Receiver {
    pub(crate) fn new(c: ModelConfig) -> Self {
        let mut s = Self {
            bytes: BTreeMap::new(),
            blocks: display(),
            segment: 0,
            offset: 0,
            requests: vec![],
            errors: VecDeque::new(),
            nak: None,
            max_clock: c.link.rate as u8,
            max_eq: c.link.rate as u8,
            max_lanes: c.link.lanes as u8,
            swing: c.swing,
            pre: c.pre,
            lost: false,
            no_segment: false,
            no_fec: false,
            mot: false,
        };
        s.write(
            d::REV,
            &[
                0x14,
                c.link.rate as u8,
                c.link.lanes as u8 | 64 | (u8::from(c.link.enhanced) << 7),
                128 | u8::from(c.link.spread),
            ],
        );
        s.write(d::FEC_CAPABILITY, &[u8::from(c.link.fec)]);
        s.write(d::SET_POWER, &[2]);
        s.set_count(1);
        s
    }
    /// Write receiver storage directly, bypassing write-one-to-clear.
    pub fn write(&mut self, address: u32, data: &[u8]) {
        for (p, &b) in (address..).zip(data) {
            self.bytes.insert(p, b);
        }
    }
    /// Peek at a DPCD byte.
    #[must_use]
    pub fn get(&self, address: u32) -> u8 {
        self.bytes.get(&address).copied().unwrap_or(0)
    }
    /// Replace all EDID blocks.
    pub fn edid(&mut self, blocks: Vec<[u8; 128]>) {
        self.blocks = blocks;
    }
    /// Update both legacy and extended sink counts.
    pub fn set_count(&mut self, n: u8) {
        let raw = (n & 63) | ((n & 64) << 1);
        self.write(d::SINK_COUNT, &[raw]);
        self.write(d::SINK_COUNT_ESI, &[raw]);
    }
    /// Update lane status and adjustment requests in both status banks.
    pub fn status(&mut self, value: [u8; 6]) {
        self.write(d::LANE0_1_STATUS, &value);
        self.write(d::LANE0_1_STATUS_ESI, &value);
    }
    /// Whether a DDC transaction is still open.
    #[must_use]
    pub const fn mot(&self) -> bool {
        self.mot
    }
    /// Traffic observed so far.
    #[must_use]
    pub fn requests(&self) -> &[Transaction] {
        &self.requests
    }

    pub(crate) fn inject(&mut self, f: Fault) {
        match f {
            Fault::Reply(v) => self.errors.push_back(v & 15),
            Fault::Nak(a) => self.nak = Some(a),
            Fault::ClockRate(rate) => self.max_clock = rate as u8,
            Fault::Equalization(rate) => self.max_eq = rate as u8,
            Fault::LaneLimit(n) => self.max_lanes = n,
            Fault::LoseClock => self.lost = true,
            Fault::NoSegment => self.no_segment = true,
            Fault::NoFec => self.no_fec = true,
            _ => {}
        }
    }
    pub(crate) fn clear(&mut self, c: ModelConfig) {
        self.errors.clear();
        self.nak = None;
        self.max_clock = c.link.rate as u8;
        self.max_eq = c.link.rate as u8;
        self.max_lanes = c.link.lanes as u8;
        self.lost = false;
        self.no_segment = false;
        self.no_fec = false;
    }
    // Model the wire encoding separately from the source's PCS programming.
    fn train(
        &mut self,
        phy: Option<Link>,
        drive: [Drive; 4],
        pcs: u32,
        errors: &mut Vec<&'static str>,
    ) {
        let rate = self.get(d::LINK_BW_SET);
        let n = self.get(d::LINK_BW_SET + 1) & 31;
        let pattern = self.get(d::TRAINING_PATTERN_SET);
        let phase = match pattern {
            0x21 => 1,
            0x22 => 2,
            0x23 => 3,
            7 => 5,
            _ => return,
        };
        let bypass = u32::from(pattern & 0x20 != 0);
        if (pcs >> 4) & 7 != phase || pcs & 1 != bypass || pcs & 4 == 0 {
            errors.push("PCS and receiver patterns disagree");
        }
        if !phy.is_some_and(|v| v.rate as u8 == rate && v.lanes as u8 == n) {
            errors.push("receiver and PHY settings disagree");
        }
        let mut status = [0; 6];
        let mut aligned = true;
        for (i, level) in drive.iter().enumerate().take(n.into()) {
            let lane = self.get(d::TRAINING_LANE0_SET + u32::try_from(i).unwrap_or(0));
            let swing = lane & 3;
            let pre = (lane >> 3) & 3;
            if level.swing() != swing || level.pre() != pre || swing + pre > 3 {
                errors.push("driver and receiver levels disagree");
            }
            let cr = n <= self.max_lanes
                && rate <= self.max_clock
                && swing >= self.swing
                && !(self.lost && phase != 1);
            let eq = cr && phase != 1 && rate <= self.max_eq && pre >= self.pre;
            let shift = (i % 2) * 4;
            status[i / 2] |= (if eq { 7 } else { u8::from(cr) }) << shift;
            let adjust = (self.swing & 3) | if phase == 1 { 0 } else { (self.pre & 3) << 2 };
            status[4 + i / 2] |= adjust << shift;
            aligned &= eq;
        }
        status[2] = u8::from(aligned);
        self.status(status);
    }
    fn native(&mut self, t: &mut Transaction) {
        if self.nak == Some(t.address) {
            t.status = 1;
            return;
        }
        for (addr, b) in (t.address..).zip(&mut t.data) {
            if t.command == 9 {
                *b = self.get(addr);
            } else {
                let w1c = matches!(
                    addr,
                    d::DEVICE_SERVICE_IRQ_VECTOR | d::FEC_STATUS | 0x2003..=0x2005
                );
                let value = if w1c {
                    self.get(addr) & !*b
                } else if self.no_fec && addr == d::FEC_CONFIGURATION {
                    0
                } else {
                    *b
                };
                self.bytes.insert(addr, value);
            }
        }
    }
    fn i2c(&mut self, t: &mut Transaction) {
        self.mot = t.command & 4 != 0;
        if t.data.is_empty() {
            return;
        }
        match (t.address, t.command & 1) {
            (0x30, 0) if !self.no_segment => self.segment = t.data[0],
            (0x50, 0) => self.offset = t.data[0],
            (0x50, 1) => {
                for byte in &mut t.data {
                    let index = usize::from(self.segment) * 2 + usize::from(self.offset / 128);
                    let Some(block) = self.blocks.get(index) else {
                        t.status = 8;
                        return;
                    };
                    *byte = block[usize::from(self.offset % 128)];
                    self.offset = self.offset.wrapping_add(1);
                }
            }
            _ => t.status = 8,
        }
    }
    pub(crate) fn transfer(
        &mut self,
        mut t: Transaction,
        phy: Option<Link>,
        drive: [Drive; 4],
        pcs: u32,
        errors: &mut Vec<&'static str>,
    ) -> Transaction {
        t.status = self.errors.pop_front().unwrap_or(0);
        if t.status == 0 {
            match t.command {
                8 | 9 => {
                    self.native(&mut t);
                    if t.status == 0 && t.command == 8 && t.address == d::TRAINING_LANE0_SET {
                        self.train(phy, drive, pcs, errors);
                    }
                }
                0 | 1 | 4 | 5 => self.i2c(&mut t),
                _ => t.status = 3,
            }
        }
        self.requests.push(t.clone());
        t
    }
}
