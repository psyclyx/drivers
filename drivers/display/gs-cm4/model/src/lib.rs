//! CM4 DDIC target with access-key checks, address selection and OPR.
#![forbid(unsafe_code)]
use dsi::{Channel, Message, dcs, ty};
use dsi_model::{Panel, Target, TargetBus};
use gs_cm4::power::{Rail, Rails};
use hw::Kind;
use std::collections::BTreeMap;
/// Panel IC model with DCS state and an indexed vendor register file.
pub struct Glass {
    /// Standard DCS state.
    pub panel: Panel,
    /// Indexed DDIC parameters keyed by command and byte offset.
    pub params: BTreeMap<(u8, u16), Vec<u8>>,
    /// Manufacturer register access.
    pub unlocked: bool,
    /// All pixels off command, independent of the brightness register.
    pub blank: bool,
    /// Readable 10-bit on-pixel ratio.
    pub ratio: u16,
    /// One byte each from DA, DB, DC, A1 in wire order.
    pub extension: [u8; 4],
    /// Manufacturing serial bytes.
    pub id: [u8; 5],
    /// Current ACL command value.
    pub acl: u8,
    /// Frequency triggers received.
    pub applied: usize,
    /// Explicit frame insertions.
    pub inserted: usize,
    next: Option<(u8, u16)>,
}
impl Default for Glass {
    fn default() -> Self {
        Self {
            panel: Panel::default(),
            params: BTreeMap::new(),
            unlocked: false,
            blank: false,
            ratio: 0,
            extension: [0x51, 0xa0, 0x82, 0x46],
            id: [3, 5, 7, 11, 13],
            acl: 0,
            applied: 0,
            inserted: 0,
            next: None,
        }
    }
}
impl Glass {
    /// Attach a modeled panel.
    pub fn bus(ch: Channel) -> TargetBus {
        TargetBus::default().with(ch, Self::default())
    }
    /// Last fixed TE rising edge since the start of a stable scan.
    /// Decodes the programmed B9 drive, active operation speed and AOD.
    /// The caller starts a fresh epoch for a new mode. Changeable TE
    /// needs an external frame source and yields no prediction here.
    pub fn latest_te(&self, epoch: hw::Instant, now: hw::Instant) -> Option<hw::Instant> {
        if now < epoch || !self.panel.display || self.panel.sleeping || !self.panel.tearing {
            return None;
        }
        let hz = match self.param(0xb9, 0)? {
            [0x61] => 240,
            [0x51] if self.panel.control & 4 != 0 => 30,
            [0x51]
                if self.param(0xb9, 2) == Some(&[1])
                    || matches!(self.param(0x60, 0), Some([0x18..=0x1f])) =>
            {
                60
            }
            [0x51] => 120,
            _ => return None,
        };
        let period = 1_000_000_000u64 / hz;
        let elapsed = now.as_nanos() - epoch.as_nanos();
        Some(hw::Instant::from_nanos(now.as_nanos() - elapsed % period))
    }
    /// Last write to one selected address.
    pub fn param(&self, cmd: u8, offset: u16) -> Option<&[u8]> {
        self.params.get(&(cmd, offset)).map(Vec::as_slice)
    }
    fn selected(&mut self, reg: u8) -> Result<u16, Kind> {
        if !self.unlocked {
            return Err(Kind::Device);
        }
        let (target, offset) = self.next.take().unwrap_or((reg, 0));
        if target != reg {
            return Err(Kind::Device);
        }
        Ok(offset)
    }
}
impl Target for Glass {
    fn transfer(&mut self, m: Message<'_>, rx: &mut [u8]) -> Result<usize, Kind> {
        if m.kind == ty::PPS {
            if !self.panel.compression || m.bytes.len() != 128 {
                return Err(Kind::Device);
            }
            let pps = m.bytes;
            let pair = |i: usize| u16::from_be_bytes([pps[i], pps[i + 1]]);
            if !matches!(
                (pair(6), pair(8), pair(10), pair(12), pair(18)),
                (2856, 1280, 42, 640, 577) | (2142, 960, 42, 480, 496)
            ) {
                return Err(Kind::Device);
            }
        }
        if m.kind == ty::DCS_READ {
            match m.bytes {
                [code @ (0xda..=0xdc | 0xa1)] => {
                    let index = if *code == 0xa1 {
                        3
                    } else {
                        usize::from(*code - 0xda)
                    };
                    *rx.first_mut().ok_or(Kind::Invalid)? = self.extension[index];
                    return Ok(1);
                }
                [0xd6] => {
                    self.selected(0xd6)?;
                    rx.get_mut(..5)
                        .ok_or(Kind::Invalid)?
                        .copy_from_slice(&self.id);
                    return Ok(5);
                }
                [0x91] => {
                    if self.selected(0x91)? != 0xe7 {
                        return Err(Kind::Device);
                    }
                    rx.get_mut(..2)
                        .ok_or(Kind::Invalid)?
                        .copy_from_slice(&self.ratio.to_be_bytes());
                    return Ok(2);
                }
                _ => {}
            }
        }
        if matches!(m.kind, ty::DCS_SHORT | ty::DCS_PARAM | ty::DCS_LONG) {
            match m.bytes {
                [0xf0, 0x5a, 0x5a] => self.unlocked = true,
                [0xf0, 0xa5, 0xa5] => {
                    self.unlocked = false;
                    self.next = None;
                }
                [0xb0, hi, lo, cmd] if self.unlocked => {
                    self.next = Some((*cmd, u16::from_be_bytes([*hi, *lo])));
                }
                [0x22] => self.blank = true,
                [dcs::NORMAL] => self.blank = false,
                [0x55, v] => self.acl = *v,
                [dcs::DISPLAY_ON]
                    if self.panel.sleeping || self.panel.pps.is_none() || self.unlocked =>
                {
                    return Err(Kind::Device);
                }
                [
                    reg @ (0xf7 | 0xb9 | 0xbd | 0xf2 | 0x60 | 0xc5 | 0xc3 | 0x63 | 0x67 | 0x68
                    | 0x69 | 0xb1 | 0x92),
                    tail @ ..,
                ] => {
                    let offset = self.selected(*reg)?;
                    self.params.insert((*reg, offset), tail.to_vec());
                    if m.bytes == [0xf7, 0x0f] {
                        self.applied += 1;
                    }
                    if m.bytes == [0xf7, 2] {
                        self.inserted += 1;
                    }
                }
                [0xb0 | 0xf0, ..] => return Err(Kind::Device),
                _ => {}
            }
        }
        self.panel.transfer(m, rx)
    }
}
/// Supply and reset line events. `fail` is the next failing supply index.
#[derive(Default)]
pub struct Power {
    /// Rail votes.
    pub votes: Vec<(Rail, bool)>,
    /// Physical GPIO levels.
    pub levels: Vec<bool>,
    /// Reject a supplied transition index.
    pub fail: Option<usize>,
    /// Reject reset writes.
    pub reset_failure: bool,
}
impl Rails for Power {
    fn set(&mut self, rail: Rail, level: bool) -> Result<(), Kind> {
        if Some(self.votes.len()) == self.fail {
            return Err(Kind::Device);
        }
        self.votes.push((rail, level));
        Ok(())
    }
}
impl gpio::Gpio for Power {
    type Pin = ();
    type Error = Kind;
    fn get(&self, (): ()) -> Result<bool, Kind> {
        Ok(self.levels.last().copied().unwrap_or_default())
    }
    fn set(&mut self, (): (), high: bool) -> Result<(), Kind> {
        if self.reset_failure {
            return Err(Kind::Gone);
        }
        self.levels.push(high);
        Ok(())
    }
}
