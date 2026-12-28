//! Who kept the system from sleeping. linux: drivers/soc/qcom/sys_pm_vx.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    error::fault,
    regs::{VX_FLAGS, VX_LOG, VX_MODE, VxFlags, VxMode},
};
use hw::{Diag, Mmio, Sleep};
use rpmh::aoss::Aoss;

/// Words of the log behind the header.
const WORDS: usize = 254;
/// Most clients of a log.
pub const DRIVERS: usize = 28;

/// Names for [`Mode::Cxpc`] and [`Mode::Ddr`]. linux: drv_names_canoe.
const CXPC: [&str; 28] = [
    "TZ",
    "L3",
    "HLOS",
    "HYP",
    "SECPROC",
    "AUDIO",
    "AUDIO CESTA",
    "AOP",
    "DEBUG",
    "GPU",
    "DISPLAY",
    "DISPLAY CESTA",
    "COMPUTE_DSP",
    "TME_HW",
    "TME_SW",
    "MDM SW",
    "MDM HW",
    "MDM Q6 CESTA",
    "WLAN RF",
    "WLAN BB",
    "CAM_IFE0 CESTA",
    "CAM_IFE1",
    "CAM_IFE2",
    "PCI0 CESTA",
    "MM CESTA",
    "SOCCP",
    "DDR AUX",
    "ARC CPRF",
];
/// Names for [`Mode::Aoss`].
const AOSS: [&str; 16] = [
    "APPS", "SP", "AUDIO", "AOP", "DEBUG", "GPU", "DISPLAY", "COMPUTE", "TME", "MODEM", "WLAN RF",
    "WLAN BB", "CAM", "PCIE", "MM", "SOCCP",
];
/// The sleep a log is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Always-on subsystem. linux: MODE_AOSS.
    Aoss,
    /// Collapse of the CX rail. linux: MODE_CXPC.
    Cxpc,
    /// DDR. linux: MODE_DDR.
    Ddr,
}
impl Mode {
    /// Names of the clients, in the order of [`Line::votes`].
    #[must_use]
    pub const fn names(self) -> &'static [&'static str] {
        match self {
            Self::Aoss => &AOSS,
            Self::Cxpc | Self::Ddr => &CXPC,
        }
    }
    // Words of a line. Clients come four to a word.
    pub(crate) const fn stride(self) -> usize {
        1 + self.names().len().div_ceil(4)
    }
}
/// What the firmware shall watch. linux: sys_pm_vx_send_msg.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Watch {
    /// Nothing more.
    Off,
    /// Clients in the way of a collapse of the CX rail.
    Cxpc,
    /// Clients in the way of a sleep of the always-on subsystem.
    Aoss,
}
/// Header of a log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Log {
    /// The sleep it is about.
    pub mode: Mode,
    /// Room in lines. The log can end earlier.
    pub lines: u8,
    /// Milliseconds between lines.
    pub interval: u16,
    /// Bits the timestamps have lost.
    pub shift: u8,
    /// Lines gathered before they are written out.
    pub flush: u8,
}
impl Log {
    /// Lines that can be there: the header may promise more than the
    /// window holds, where Linux reads on.
    pub(crate) fn room(self) -> usize {
        usize::from(self.lines).min(WORDS / self.mode.stride())
    }
}
/// One line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Line {
    /// Ticks.
    pub at: u64,
    /// Not zero for each client that objects. All zero while asleep.
    pub votes: [u8; DRIVERS],
}

/// The log.
pub struct Violators<M> {
    m: M,
}
impl<M: Mmio> Violators<M> {
    /// Attach without an access. There is nothing to start.
    pub const fn new(m: M) -> Self {
        Self { m }
    }
    /// Choose what is watched during the next sleep.
    pub async fn watch<H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
        what: Watch,
    ) -> Result<()> {
        let text: &[u8] = match what {
            Watch::Off => b"{class: lpm_mon, type: cxpc, dur: 1000, flush: 1, log_once: 1}",
            Watch::Cxpc => b"{class: lpm_mon, type: cxpc, dur: 1000, flush: 5, ts_adj: 1}",
            Watch::Aoss => b"{class: lpm_mon, type: rbsc, dur: 1000, flush: 5, ts_adj: 1}",
        };
        aoss.send(h, text).await.map_err(fault)
    }
    fn header(&self) -> Result<VxMode> {
        match self.m.read(VX_MODE) {
            VxMode(u32::MAX) => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// The log, if there is one. linux: read_vx_data.
    pub fn log(&self) -> Result<Option<Log>> {
        let v = self.header()?;
        if v.0 == 0 {
            return Ok(None);
        }
        let mode = match v.get(VxMode::TYPE) as u8 {
            0xaa => Mode::Aoss,
            0xcc => Mode::Cxpc,
            0xdd => Mode::Ddr,
            t => return Err(Unsupported::Mode(t).into()),
        };
        let f = self.m.read(VX_FLAGS);
        self.header()?;
        if f.0 == 0 {
            return Ok(None);
        }
        let shift = f.get(VxFlags::SHIFT) as u8;
        if shift > 32 {
            return Err(Unsupported::Shift(shift).into());
        }
        Ok(Some(Log {
            mode,
            lines: v.get(VxMode::LINES) as u8,
            interval: f.get(VxFlags::DURATION) as u16,
            shift,
            flush: f.get(VxFlags::FLUSH) as u8,
        }))
    }
    /// A line of the log, or none behind its end.
    pub fn line(&self, log: &Log, i: u8) -> Result<Option<Line>> {
        let i = usize::from(i);
        if i >= usize::from(log.lines) || log.shift > 32 {
            return Err(Invalid::Line.into());
        }
        if i >= log.room() {
            return Ok(None);
        }
        let first = i * log.mode.stride();
        let at = self.m.read(VX_LOG.at(first, 4));
        if at == 0 {
            return Ok(None);
        }
        let mut votes = [0; DRIVERS];
        let used = log.mode.names().len();
        for (k, four) in votes[..used].chunks_mut(4).enumerate() {
            let v = self.m.read(VX_LOG.at(first + 1 + k, 4)).to_le_bytes();
            four.copy_from_slice(&v[..four.len()]);
        }
        self.header()?;
        Ok(Some(Line {
            at: u64::from(at) << log.shift,
            votes,
        }))
    }
    /// One bit for each client that objected in every line.
    /// linux: vx_check_drv.
    pub fn blockers(&self, log: &Log) -> Result<u32> {
        let mut all = None;
        for i in 0..log.lines {
            let Some(line) = self.line(log, i)? else {
                break;
            };
            let bits = line
                .votes
                .iter()
                .enumerate()
                .fold(0, |b, (k, v)| b | u32::from(*v != 0) << k);
            all = Some(all.unwrap_or(u32::MAX) & bits);
        }
        Ok(all.unwrap_or(0))
    }
}
