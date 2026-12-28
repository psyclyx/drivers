//! A monitor: DPCD, training status and EDID.
use dp::{Drive, Lanes, Link, Rate, dpcd as d};
use std::collections::BTreeMap;

/// What the monitor sees on the main link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wire {
    /// Lane rate of the PLL.
    pub rate: Rate,
    /// Driven lanes.
    pub lanes: u8,
    /// Training pattern, zero for none.
    pub pattern: u8,
    /// Drive codes of the lanes.
    pub codes: (u8, u8),
}
/// Limits of the monitor.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Fastest rate with a stable clock.
    pub clock: Rate,
    /// Fastest rate with an open eye.
    pub eye: Rate,
    /// Lanes that work.
    pub lanes: u8,
    /// Swing and pre-emphasis it needs.
    pub drive: Drive,
}
/// Monitor state.
#[derive(Clone, Debug)]
pub struct Monitor {
    bytes: BTreeMap<u32, u8>,
    /// Working range.
    pub limits: Limits,
    /// EDID blocks.
    pub edid: Vec<[u8; 128]>,
    segment: u8,
    offset: u8,
    /// Never reports error correction.
    pub deaf: bool,
}
impl Monitor {
    /// A revision 1.4 monitor with these capabilities.
    #[must_use]
    pub fn new(link: Link) -> Self {
        let mut s = Self {
            bytes: BTreeMap::new(),
            limits: Limits {
                clock: link.rate,
                eye: link.rate,
                lanes: link.lanes as u8,
                drive: Drive::ZERO,
            },
            edid: vec![display()],
            segment: 0,
            offset: 0,
            deaf: false,
        };
        let lanes = link.lanes as u8 | 0x40 | u8::from(link.enhanced) << 7;
        s.write(d::REV, &[0x14, link.rate as u8, lanes, 0x80]);
        s.write(d::FEC_CAPABILITY, &[u8::from(link.fec)]);
        s.write(d::SET_POWER, &[2]);
        s.write(d::SINK_COUNT, &[1]);
        s
    }
    /// Store DPCD bytes.
    pub fn write(&mut self, address: u32, data: &[u8]) {
        for (a, b) in (address..).zip(data) {
            self.bytes.insert(a, *b);
        }
    }
    /// One DPCD byte.
    #[must_use]
    pub fn get(&self, address: u32) -> u8 {
        self.bytes.get(&address).copied().unwrap_or(0)
    }
    /// Lose the main link.
    pub fn drop_link(&mut self) {
        self.write(d::LANE0_1_STATUS, &[0; 6]);
    }
    /// Reply to a native transaction.
    pub(crate) fn native(
        &mut self,
        read: bool,
        address: u32,
        data: &mut [u8],
        wire: Option<Wire>,
        table: fn(Rate, Drive) -> (u8, u8),
    ) -> Result<(), &'static str> {
        if self.get(d::SET_POWER) & 3 != 1
            && !read
            && address != d::SET_POWER
            && address < d::SET_POWER
        {
            return Err("write to a sleeping sink");
        }
        if read {
            for (a, b) in (address..).zip(data) {
                *b = self.get(a);
            }
            return Ok(());
        }
        self.write(address, data);
        if address == d::TRAINING_LANE0_SET {
            self.train(wire, table)?;
        }
        Ok(())
    }
    fn train(
        &mut self,
        wire: Option<Wire>,
        table: fn(Rate, Drive) -> (u8, u8),
    ) -> Result<(), &'static str> {
        let wire = wire.ok_or("training without a main link")?;
        let count = self.get(d::LINK_BW_SET + 1) & 31;
        if self.get(d::LINK_BW_SET) != wire.rate as u8 || count != wire.lanes {
            return Err("source and sink use different links");
        }
        let expected = match self.get(d::TRAINING_PATTERN_SET) {
            0x21 => 1,
            0x22 => 2,
            0x23 => 3,
            7 => 4,
            _ => return Err("lane setting outside of training"),
        };
        if wire.pattern != expected {
            return Err("wrong training pattern on the wire");
        }
        let limits = self.limits;
        let mut status = [0; 6];
        for lane in 0..count {
            let set = self.get(d::TRAINING_LANE0_SET + u32::from(lane));
            let drive = Drive::new(set & 3, set >> 3 & 3).ok_or("drive over budget")?;
            if table(wire.rate, drive) != wire.codes {
                return Err("source drives another level than announced");
            }
            let clock = lane < limits.lanes
                && wire.rate <= limits.clock
                && drive.swing() >= limits.drive.swing();
            let eye = expected > 1
                && clock
                && wire.rate <= limits.eye
                && drive.pre() >= limits.drive.pre();
            let bits = if eye { 7 } else { u8::from(clock) };
            let i = usize::from(lane / 2);
            let shift = lane % 2 * 4;
            status[i] |= bits << shift;
            status[4 + i] |= (limits.drive.swing() | limits.drive.pre() << 2) << shift;
        }
        let good = (0..count).all(|l| status[usize::from(l / 2)] >> (l % 2 * 4) & 7 == 7);
        status[2] = u8::from(good);
        self.write(d::LANE0_1_STATUS, &status);
        Ok(())
    }
    /// Reply to an I2C transaction. `false` is a refusal.
    pub(crate) fn i2c(&mut self, read: bool, address: u32, data: &mut [u8]) -> bool {
        match (address, read) {
            (0x30, false) => self.segment = data[0],
            (0x50, false) => self.offset = data[0],
            (0x50, true) => {
                let index = usize::from(self.segment) * 2 + usize::from(self.offset >> 7);
                let Some(block) = self.edid.get(index) else {
                    return false;
                };
                for (b, v) in data
                    .iter_mut()
                    .zip(block.iter().skip(usize::from(self.offset & 127)))
                {
                    *b = *v;
                }
                // The transaction ended with STOP.
                self.segment = 0;
            }
            _ => return false,
        }
        true
    }
}
/// EDID base block with 3840 x 2160 at 60 Hz, 594 MHz.
#[must_use]
pub fn display() -> [u8; 128] {
    let mut b = [0; 128];
    b[..8].copy_from_slice(&[0, 255, 255, 255, 255, 255, 255, 0]);
    b[18] = 1;
    b[19] = 4;
    b[20] = 0xa5;
    // 594 MHz, 3840+560, 2160+90, sync 176+88 and 8+10.
    b[54..72].copy_from_slice(&[
        0x08, 0xe8, 0x00, 0x30, 0xf2, 0x70, 0x5a, 0x80, 0xb0, 0x58, 0x8a, 0x00, 0, 0, 0, 0, 0, 0x1e,
    ]);
    checksum(&mut b);
    b
}
/// Make a block sum to zero.
pub fn checksum(b: &mut [u8; 128]) {
    b[127] = b[..127].iter().fold(0u8, |s, v| s.wrapping_sub(*v));
}
/// Lane count from a number.
#[must_use]
pub fn lanes(n: u8) -> Option<Lanes> {
    Lanes::parse(n).ok()
}
