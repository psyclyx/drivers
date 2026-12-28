//! NT36672C, ILI7807S and OnePlus 15 command pages behind a simulated DSI link.
#![forbid(unsafe_code)]
use dsi::{Message, dcs, ty};
use dsi_model::{CHANNEL, Panel, Target, TargetBus};
use hw::error::Kind;
use mdss_panel::{Check, Config, Dialect, Set, Step};

/// Page select protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// FF, page. Standard commands live on page 10h.
    Nt36672c,
    /// FF, 78h, 07h, page. Standard commands live on page zero.
    Ili7807s,
    /// FF, 5Ah, A5h, page. Standard commands live on page zero.
    Paged5aa5,
}
impl Chip {
    const fn standard(self) -> u8 {
        match self {
            Self::Nt36672c => 0x10,
            Self::Ili7807s | Self::Paged5aa5 => 0,
        }
    }
}
/// Panel IC accepting page-select writes in generic or DCS packets.
pub struct Glass {
    /// Command protocol.
    pub chip: Chip,
    /// Current page.
    pub page: u8,
    /// Standard register state.
    pub panel: Panel,
    /// CABC register on the standard page.
    pub cabc: u8,
    /// Writes to vendor pages.
    pub vendor: Vec<(u8, Vec<u8>)>,
}
impl Glass {
    /// At power-up, the display sleeps.
    pub fn new(chip: Chip) -> Self {
        Self {
            chip,
            page: chip.standard(),
            panel: Panel::default(),
            cabc: 0,
            vendor: Vec::new(),
        }
    }
}
impl Target for Glass {
    fn transfer(&mut self, m: Message<'_>, rx: &mut [u8]) -> Result<usize, Kind> {
        if m.read() && self.page != self.chip.standard() {
            return Err(Kind::Device);
        }
        if m.read() || matches!(m.kind, ty::MAX_RETURN | ty::PPS | ty::COMPRESS) {
            return self.panel.transfer(m, rx);
        }
        match (self.chip, m.bytes) {
            (Chip::Nt36672c, [255, p])
            | (Chip::Ili7807s, [255, 0x78, 7, p])
            | (Chip::Paged5aa5, [255, 0x5a, 0xa5, p]) => self.page = *p,
            _ if self.page != self.chip.standard() => {
                self.vendor.push((self.page, m.bytes.to_vec()));
            }
            (_, [dcs::CABC, v]) => self.cabc = *v,
            _ => self.panel.command(m.bytes),
        }
        Ok(0)
    }
}
/// Panel on channel zero.
pub fn bus(chip: Chip) -> TargetBus {
    TargetBus::default().with(CHANNEL, Glass::new(chip))
}
/// Track physical reset levels.
#[derive(Default)]
pub struct Reset {
    /// Edge log.
    pub levels: Vec<bool>,
    /// Fail at a selected write.
    pub fail: Option<usize>,
}
impl gpio::Gpio for Reset {
    type Pin = ();
    type Error = ();
    fn set(&mut self, (): (), value: bool) -> Result<(), ()> {
        if self.fail == Some(self.levels.len()) {
            return Err(());
        }
        self.levels.push(value);
        Ok(())
    }
    fn get(&self, (): ()) -> Result<bool, ()> {
        Ok(self.levels.last().copied().unwrap_or_default())
    }
}
impl<B: ?Sized> gpio::Output<B> for Reset {
    type Pin = ();
    type Error = Kind;
    fn drive<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        (): (),
        high: bool,
    ) -> impl Future<Output = Result<(), Kind>> {
        core::future::ready(gpio::Gpio::set(self, (), high).map_err(|()| Kind::Device))
    }
}
/// Low-power descriptor sequence.
pub const fn lp(bytes: &[u8]) -> Set<'_> {
    Set {
        lp: true,
        bytes,
        dialect: Dialect::Last,
    }
}
/// High-speed descriptor sequence.
pub const fn hs(bytes: &[u8]) -> Set<'_> {
    Set {
        lp: false,
        bytes,
        dialect: Dialect::Last,
    }
}
/// Low-power sequence with the batch flag of newer descriptions.
pub const fn batch(bytes: &[u8]) -> Set<'_> {
    Set {
        lp: true,
        bytes,
        dialect: Dialect::Batch,
    }
}
/// Synthetic status test.
pub const POWER: Check<'static> = Check {
    request: hs(&[6, 1, 0, 1, 0, 0, 1, 10]),
    expected: &[0x9c],
    mask: &[],
};
/// Synthetic command program for regression tests.
pub fn config() -> Config<'static> {
    let mut c = Config::new(
        lp(&[5, 1, 0, 0, 4, 0, 2, 17, 0, 5, 1, 0, 0, 1, 0, 1, 41]),
        lp(&[5, 1, 0, 0, 1, 0, 1, 40, 5, 1, 0, 0, 4, 0, 1, 16]),
    );
    c.reset = &[
        Step {
            asserted: true,
            hold_ms: 2,
        },
        Step {
            asserted: false,
            hold_ms: 3,
        },
    ];
    c.cabc[1] = lp(&[0x29, 1, 0, 0, 0, 0, 2, 0x55, 1]);
    c.checks = &[POWER];
    c.light_delay = hw::time::ms(6);
    c
}
