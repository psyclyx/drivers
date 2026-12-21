//! CM4 indexed vendor commands. A [Group] contains DCS packets between
//! an F0 unlock and lock pair. Build the complete update before sending
//! any packet. linux: cm4_init_cmds, cm4_set_panel_feat, cm4_set_lp_mode,
//! cm4_te2_setting and cm4_update_ffc.
use crate::{
    Error, Hbm, Idle, Insertion, Invalid, LaneRate, Mode, Operation, Rate, Resolution, Result,
    Revision, Scan, Settings, Te, Te2,
};

pub(crate) const UNLOCK: &[u8] = &[0xf0, 0x5a, 0x5a];
pub(crate) const LOCK: &[u8] = &[0xf0, 0xa5, 0xa5];
const APPLY: &[u8] = &[0xf7, 0x0f];
const SIZE: usize = 256;
const FULL: Error = Error::Invalid(Invalid::Sequence);
/// Bounded, prevalidated DCS sequence. The iterator yields command bytes
/// including the DCS opcode, excluding length tags and access keys.
pub struct Group {
    data: [u8; SIZE],
    len: usize,
}
impl Group {
    pub(crate) const fn empty() -> Self {
        Self {
            data: [0; SIZE],
            len: 0,
        }
    }
    pub(crate) fn add(&mut self, packet: &[u8]) -> Result<()> {
        let len = u8::try_from(packet.len()).map_err(|_| FULL)?;
        if len == 0 {
            return Err(FULL);
        }
        let end = self.len + packet.len() + 1;
        let out = self.data.get_mut(self.len..end).ok_or(FULL)?;
        out[0] = len;
        out[1..].copy_from_slice(packet);
        self.len = end;
        Ok(())
    }
    pub(crate) fn select(&mut self, offset: u16, cmd: u8) -> Result<()> {
        let [hi, lo] = offset.to_be_bytes();
        self.add(&[0xb0, hi, lo, cmd])
    }
    pub(crate) fn at(&mut self, offset: u16, b: &[u8]) -> Result<()> {
        self.select(offset, *b.first().ok_or(FULL)?)?;
        self.add(b)
    }
    /// Visit each encoded command.
    pub fn packets(&self) -> impl Iterator<Item = &[u8]> {
        let mut rest = &self.data[..self.len];
        core::iter::from_fn(move || {
            let (&n, data) = rest.split_first()?;
            let (cmd, next) = data.split_at(usize::from(n));
            rest = next;
            Some(cmd)
        })
    }
    /// Set common wake defaults for frequency compensation and DBI.
    pub fn init() -> Result<Self> {
        let mut g = Self::empty();
        let mut cmd = [0; 37];
        cmd[..2].copy_from_slice(&[0xc5, 0x10]);
        cmd[2..].copy_from_slice(&ffc(LaneRate::Standard)[1..]);
        g.at(0x36, &cmd)?;
        g.at(0x1d, &[0x63, 2, 0x18])?;
        g.at(0x13, &[0xb1, 0x80])?;
        g.add(APPLY)?;
        Ok(g)
    }
    /// Switch the internal image scaler.
    pub fn scaler(res: Resolution) -> Result<Self> {
        let mut g = Self::empty();
        let fhd = res == Resolution::Fhd;
        g.add(&[0xc3, if fhd { 0x0d } else { 0x0c }])?;
        g.at(1, &[0xf2, if fhd { 0x81 } else { 1 }])?;
        Ok(g)
    }
    /// Configure the auxiliary TE output and its 12-bit edge offsets.
    pub fn te2(output: Te2, rise: u16, fall: u16) -> Result<Self> {
        if rise >= fall || fall > 4095 {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let mut g = Self::empty();
        g.at(0x42, &[0xf2, 0x0d])?;
        let option = match output {
            Te2::Fixed(Te::Hz120) => 0x51,
            Te2::Fixed(Te::Hz240) => 0x41,
            Te2::Changeable => 4,
        };
        g.at(1, &[0xb9, option])?;
        let [hi, lo] = rise.to_be_bytes();
        let [end_hi, end_lo] = fall.to_be_bytes();
        g.at(0x1e, &[0xb9, hi, lo, end_hi, end_lo])?;
        g.at(
            0x22,
            &[0xb9, hi, lo, end_hi, end_lo, hi, lo, end_hi, end_lo],
        )?;
        g.at(0x2e, &[0xb9, 0, 0x21, 0, 0x35, 5, 0x7b])?;
        Ok(g)
    }
    fn te(&mut self, s: Settings, rev: Revision) -> Result<()> {
        let normal = s.features.operation == Operation::Normal;
        let fixed = s.features.early_exit || matches!(s.mode.scan, Scan::Variable(_));
        let edge = if normal {
            0x0a60u16
        } else if rev >= Revision::Evt1 {
            0x0b1e
        } else {
            0x0b0e
        };
        let [hi, lo] = edge.to_be_bytes();
        if !fixed || s.features.changeable_te {
            self.add(&[0xb9, 4])?;
            self.at(4, &[0xb9, hi, lo, 0, 0x1f])?;
        } else if s.mode.scan == Scan::Variable(Te::Hz240) {
            self.add(&[0xb9, 0x61])?;
            self.at(8, &[0xb9, 0x0b, 0x1f, 0, 0x1f, 5, 0x6f, 0, 0x1f])?;
        } else {
            self.add(&[0xb9, 0x51])?;
            self.at(8, &[0xb9, hi, lo, 0, 0x1f, hi, lo, 0, 0x1f])?;
            // linux: cm4_set_panel_feat_te programs this only for fixed single TE.
            self.at(2, &[0xb9, u8::from(!normal && s.mode.rate() == Rate::Hz60)])?;
        }
        Ok(())
    }
    fn irc(&mut self, rev: Revision, hbm: Hbm) -> Result<()> {
        let flat = hbm == Hbm::FlatZ;
        if rev <= Revision::Dvt1 {
            self.at(0x19b, &[0x92, 0x27])?;
        }
        self.at(
            0x200,
            if flat {
                &[0x92, 0x70, 0x26, 0xff, 0xdc]
            } else {
                &[0x92, 0, 0, 0xff, 0xd0]
            },
        )?;
        if rev >= Revision::Dvt1 {
            let table = match (rev >= Revision::Pvt, flat) {
                (false, true) => [0x68, 0x77, 0x77, 0x86, 0xe1, 0xe1, 0xf0],
                (false, false) => [0x68, 0x11, 0x1a, 0x13, 0x18, 0x21, 0x18],
                (true, true) => [0x68, 0x79, 0x78, 0x8a, 0xe2, 0xe1, 0xf4],
                (true, false) => [0x68, 0x10, 0x18, 0x13, 0x18, 0x20, 0x18],
            };
            self.at(0x2f3, &table)?;
        }
        Ok(())
    }
    fn auto(&mut self, idle: Idle, normal: bool, rate: Rate) -> Result<()> {
        let sixty = rate == Rate::Hz60;
        if normal {
            self.at(0xc, &[0xbd, 0, 0])?;
        } else {
            self.at(0x92, &[0xbd, 0, if sixty { 2 } else { 0 }])?;
        }
        let (delay, steps) = auto(idle, normal, sixty);
        self.at(0x12, &[0xbd, 0, 0, delay])?;
        self.at(
            0x9e,
            if normal {
                &[0xbd, 0, 4, 0, 0x14, 0, 0]
            } else {
                &[0xbd, 0, 2, 0, 6, 0, 0x16]
            },
        )?;
        self.at(0xae, &[0xbd, steps[0], steps[1], steps[2]])?;
        self.add(&[0xbd, 0xa3])
    }
    fn frequency(&mut self, s: Settings) -> Result<()> {
        let normal = s.features.operation == Operation::Normal;
        if let Insertion::Auto(idle) = s.features.insertion {
            self.auto(idle, normal, s.mode.rate())?;
        } else {
            if let Scan::Variable(te) = s.mode.scan {
                self.add(&[0xbd, 0x21, if te == Te::Hz240 { 0x41 } else { 1 }])?;
            } else {
                self.add(&[0xbd, 0x21])?;
            }
            self.add(&[0x60, manual(s.refresh(), normal)?])?;
        }
        self.add(APPLY)
    }
    /// Reconcile coupled drive fields. Use None for a full configuration.
    pub fn features(s: Settings, rev: Revision, prior: Option<Settings>) -> Result<Self> {
        s.validate()?;
        if s.mode.low_power() {
            return Err(Error::Invalid(Invalid::Mode));
        }
        let mut g = Self::empty();
        let f = s.features;
        let previous = prior.map(|p| p.features);
        let speed = previous.is_none_or(|p| p.operation != f.operation);
        if speed
            || prior.is_none_or(|p| {
                p.mode.scan != s.mode.scan
                    || p.features.early_exit != f.early_exit
                    || p.features.changeable_te != f.changeable_te
            })
        {
            g.te(s, rev)?;
        }
        if previous.is_none_or(|p| p.hbm != f.hbm) {
            g.irc(rev, f.hbm)?;
        }
        if speed {
            g.add(&[0xf2, 1])?;
            g.add(&[
                0x60,
                if f.operation == Operation::Normal {
                    0x18
                } else {
                    0
                },
            ])?;
        }
        let vrr = matches!(s.mode.scan, Scan::Variable(_));
        let early = vrr || f.early_exit;
        g.at(
            1,
            &[
                0xbd,
                if early && s.refresh() != Rate::Hz80 {
                    1
                } else {
                    0x81
                },
            ],
        )?;
        if !vrr {
            let value = if early { 0x22 } else { 0 };
            g.at(0x10, &[0xbd, value])?;
            g.at(0x82, &[0xbd, value, value, value, value])?;
        }
        if vrr
            && prior.is_none_or(|p| {
                !matches!(p.mode.scan, Scan::Variable(_)) || p.features.insertion != f.insertion
            })
        {
            let fi = matches!(f.insertion, Insertion::Manual(_));
            let v = if fi { 0x33 } else { 0 };
            g.at(0x10, &[0xbd, v])?;
            g.at(0x82, &[0xbd, v, v])?;
            if !fi {
                g.at(0x80, &[0xbd, 0x16])?;
            }
        }
        if prior.is_none() {
            g.at(0x3c, &[0xb9, 0x19, 9])?;
            g.at(5, &[0xf2, 0xd0])?;
            g.at(0x41, &[0xb9, 2])?;
        }
        if matches!(f.insertion, Insertion::Auto(_)) || s.refresh() == Rate::Hz120 {
            g.at(0x67, &[0x69, 60])?;
        }
        g.frequency(s)?;
        Ok(g)
    }
    pub(crate) fn peak(mode: Mode, operation: Operation) -> Result<Self> {
        let mut g = Self::empty();
        g.add(&[0xbd, 0x21])?;
        if mode.low_power() {
            g.at(1, &[0x60, 0])?;
        } else {
            g.add(&[
                0x60,
                if operation == Operation::Normal {
                    0x18
                } else {
                    0
                },
            ])?;
        }
        g.add(APPLY)?;
        Ok(g)
    }
    pub(crate) fn aod(enable: bool) -> Result<Self> {
        let mut g = Self::empty();
        g.add(&[0x53, if enable { 0x24 } else { 0x20 }])?;
        if enable {
            g.add(&[0xb9, 0x51])?;
            g.at(0xe8, &[0xbd, 0])?;
            g.at(0x10, &[0xbd, 0x22])?;
            g.at(0x82, &[0xbd, 0x22, 0x22, 0x22, 0x22])?;
            g.add(APPLY)?;
        }
        Ok(g)
    }
    pub(crate) fn low_power(insertion: Insertion) -> Result<Self> {
        let mut g = Self::empty();
        if let Insertion::Auto(idle) = insertion {
            g.at(
                0x18,
                &[0xbd, 4, 0, if idle == Idle::Hz10 { 8 } else { 0x74 }],
            )?;
            g.at(0xb8, &[0xbd, 0, 8])?;
            g.at(0xc8, &[0xbd, 3])?;
            g.add(&[0xbd, 0xa7])?;
        } else {
            g.add(&[0xbd, 0x21])?;
            g.at(1, &[0x60, 0])?;
        }
        g.add(APPLY)?;
        Ok(g)
    }
}
/// Program the operating speed and manual refresh.
pub const fn manual(rate: Rate, normal: bool) -> Result<u8> {
    Ok(match (normal, rate) {
        (false, Rate::Hz1) => 7,
        (false, Rate::Hz10) => 3,
        (false, Rate::Hz30) => 2,
        (false, Rate::Hz60) => 1,
        (false, Rate::Hz80) => 4,
        (false, Rate::Hz120) => 0,
        (true, Rate::Hz1) => 0x1f,
        (true, Rate::Hz10) => 0x1b,
        (true, Rate::Hz30) => 0x19,
        (true, Rate::Hz60) => 0x18,
        (true, _) => return Err(Error::Invalid(Invalid::Mode)),
    })
}
/// Automatic idle delay and transition step counters.
pub const fn auto(idle: Idle, normal: bool, sixty: bool) -> (u8, [u8; 3]) {
    match (normal, sixty, idle) {
        (true, _, Idle::Hz30) => (4, [0, 0, 0]),
        (true, _, Idle::Hz10) => (0x14, [1, 0, 0]),
        (true, _, Idle::Hz1) => (0xec, [1, 3, 0]),
        (_, true, Idle::Hz30) => (6, [1, 0, 0]),
        (_, true, Idle::Hz10) => (0x16, [1, 1, 0]),
        (_, true, Idle::Hz1) => (0xee, [1, 1, 3]),
        (_, _, Idle::Hz30) => (6, [0, 0, 0]),
        (_, _, Idle::Hz10) => (0x16, [0, 3, 0]),
        (_, _, Idle::Hz1) => (0xee, [0, 1, 3]),
    }
}
/// C5h frequency compensation for four data lanes, starting at offset 37h.
pub fn ffc(rate: LaneRate) -> [u8; 36] {
    let pair = match rate {
        LaneRate::Standard => [0x4d, 0x31],
        LaneRate::Alternate => [0x51, 0xfd],
    };
    let mut data = [0; 36];
    data[..4].copy_from_slice(&[0xc5, 0x10, 0x50, 5]);
    for lane in data[4..].as_chunks_mut::<8>().0 {
        lane.copy_from_slice(&[pair[0], pair[1], 0x40, 0, 0x40, 0, 0x40, 0]);
    }
    data
}
