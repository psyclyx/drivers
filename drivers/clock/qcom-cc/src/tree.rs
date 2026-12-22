//! Hardware descriptors shared by the Holi clock providers.
use crate::{Error, Invalid, Result, dispcc, gcc, gpucc};
/// Holi clock provider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// Global clock controller.
    Gcc,
    /// Display clock controller.
    Dispcc,
    /// Graphics clock controller.
    Gpucc,
}

impl Block {
    /// Descriptors including holes in the binding ABI.
    pub const fn clocks(self) -> &'static [Descriptor] {
        match self {
            Self::Gcc => &gcc::CLOCKS,
            Self::Dispcc => &dispcc::CLOCKS,
            Self::Gpucc => &gpucc::CLOCKS,
        }
    }
    /// Decode a binding. Holes do not imply the presence of hardware.
    pub fn clock(self, id: u16) -> Result<&'static Descriptor> {
        self.clocks()
            .get(usize::from(id))
            .filter(|c| !matches!(c.kind, Kind::Unused))
            .ok_or(Error::Invalid(Invalid::Clock(id)))
    }
    /// Highest nominal frequency at most `max_hz` on a static table root
    /// or its direct output branch. This is a pure lookup for consumers
    /// such as SDCC that must avoid rounding up. It rejects DFS-capable
    /// roots, variable ratios and requests below the lowest table rate.
    ///
    /// Keep the output quiescent, vote for the result via
    /// [`clock::Demand::Rate`] and check [`crate::Controller::rate`] against
    /// the limit before starting the peripheral. Shared requests and
    /// the physical PLL may change the frequency delivered.
    pub fn table_floor(self, id: u16, max_hz: u32) -> Result<u32> {
        let kind = match self.clock(id)?.kind {
            Kind::Branch(Branch {
                parent: Some(root), ..
            }) => self.clock(root)?.kind,
            other => other,
        };
        match kind {
            Kind::Root(Root {
                mode: Mode::Table,
                dfs: false,
                rates,
                ..
            }) => crate::wire::floor(rates, max_hz),
            _ => Err(Error::Invalid(Invalid::Clock(id))),
        }
    }

    /// Reset registers in binding order.
    pub const fn resets(self) -> &'static [usize] {
        match self {
            Self::Gcc => &gcc::RESETS,
            Self::Dispcc => &dispcc::RESETS,
            Self::Gpucc => &gpucc::RESETS,
        }
    }
}
/// External clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// Crystal.
    Xo,
    /// Always-on crystal.
    XoAlways,
    /// Sleep source.
    Sleep,
    /// PLL test input.
    Test,
    /// GCC display PLL divider.
    GccDisp,
    /// DSI PHY pixel source.
    Dsi,
    /// DSI PHY byte source.
    Byte,
    /// GCC GPLL0 branch to the graphics controller.
    GpuGpll0,
    /// GCC divided GPLL0 branch to the graphics controller.
    GpuGpll0Div,
}

/// External rates in hertz. Zero indicates an absent optional source.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Inputs {
    /// Sleep oscillator.
    pub sleep: u32,
    /// Test source.
    pub test: u32,
    /// Enabled GCC display source.
    pub gcc_disp: u32,
    /// Enabled DSI pixel source.
    pub dsi: u32,
    /// Enabled DSI byte source.
    pub byte: u32,
    /// Enabled GCC_GPU_GPLL0_CLK_SRC rate.
    pub gpu_gpll0: u32,
    /// Enabled GCC_GPU_GPLL0_DIV_CLK_SRC rate.
    pub gpu_gpll0_div: u32,
}

impl Inputs {
    /// Reference frequency used by the Holi integer and fractional tables.
    pub const XO: u32 = 19_200_000;
    /// Return the current rate or an error for an unprovided input.
    pub const fn rate(self, input: Input) -> Result<u32> {
        let hz = match input {
            Input::Xo | Input::XoAlways => Self::XO,
            Input::GccDisp => self.gcc_disp,
            Input::Dsi => self.dsi,
            Input::Byte => self.byte,
            Input::GpuGpll0 => self.gpu_gpll0,
            Input::GpuGpll0Div => self.gpu_gpll0_div,
            Input::Test => self.test,
            Input::Sleep => self.sleep,
        };
        if hz == 0 {
            Err(Error::Invalid(Invalid::Input))
        } else {
            Ok(hz)
        }
    }
}
/// Mux parent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// External source.
    Input(Input),
    /// Clock in this block.
    Local(u16),
}

/// (Hardware mux encoding, parent).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mux(pub u8, pub Source);
/// Voltage rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Rail {
    /// Core.
    Cx,
    /// Memory.
    Mx,
    /// Graphics core, the parent of the GX domain switch.
    Gx,
}

/// Maximum frequency per performance level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Rail to raise before enabling.
    pub supply: Rail,
    /// Ordered (maximum Hz, RPM level) pairs.
    pub levels: &'static [(u32, u16)],
}

impl Limits {
    pub(crate) const NONE: Self = Self::new(Rail::Cx, &[]);
    pub(crate) const fn new(supply: Rail, levels: &'static [(u32, u16)]) -> Self {
        Self { supply, levels }
    }
    /// Lowest sufficient performance level. None means the rate exceeds the table.
    pub fn select(self, hz: u32) -> Option<u16> {
        if self.levels.is_empty() || hz == 0 {
            Some(0)
        } else {
            self.levels
                .iter()
                .find_map(|&(max, level)| (hz <= max).then_some(level))
        }
    }
}
/// Branch status protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halt {
    /// Poll CLK_OFF in both directions.
    Poll,
    /// Shared gate with asynchronous shutdown.
    Voted,
    /// No status bit.
    Delay,
    /// No wait.
    Skip,
}

/// Branch clock and voting register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Branch {
    /// Enable or vote register.
    pub offset: usize,
    /// Gate bit in that register.
    pub bit: u8,
    /// Status register.
    pub halt: usize,
    /// Halt protocol.
    pub check: Halt,
    /// Bit 1 of status selects automatic gating.
    pub hwcg: bool,
    /// Keep enabled.
    pub critical: bool,
    /// Parent binding for rate propagation.
    pub parent: Option<u16>,
}

/// PLL initial calibration and analog trim.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Init {
    /// Integer multiplier.
    pub l: u32,
    /// Fraction.
    pub alpha: u16,
    /// Calibration L.
    pub cal: u32,
    /// Configuration.
    pub config: u32,
    /// Upper configuration.
    pub config_hi: u32,
    /// Test setting.
    pub test: u32,
    /// Upper test.
    pub test_hi: u32,
    /// Outputs and post-divider.
    pub user: u32,
    /// Upper user setting.
    pub user_hi: u32,
}

/// Local alpha PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pll {
    /// Mode register.
    pub base: usize,
    /// APCS vote bit if firmware has selected FSM mode.
    pub vote: Option<u8>,
    /// Agera layout, otherwise Fabia.
    pub agera: bool,
    /// Supports set_rate.
    pub variable: bool,
    /// Holi nominal frequency.
    pub nominal: u32,
    /// Local configuration, absent for firmware-provisioned PLLs.
    pub init: Option<&'static Init>,
}

/// Post-divider or fixed output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Post {
    /// Local PLL.
    pub parent: u16,
    /// Nominal divisor.
    pub div: u8,
    /// User control field shift.
    pub shift: Option<u8>,
    /// User control field width.
    pub width: u8,
}

/// Linear divider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Divider {
    /// Register.
    pub offset: usize,
    /// Parent binding.
    pub parent: u16,
    /// Field width.
    pub width: u8,
    /// Retain hardware divider.
    pub read_only: bool,
}

/// Root clock selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Discrete frequency table.
    Table,
    /// DSI byte clock.
    Byte,
    /// DSI pixel ratio.
    Pixel,
}

/// One supported output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frequency {
    /// Output frequency.
    pub hz: u32,
    /// Mux selection.
    pub sel: u8,
    /// Twice the pre-divider minus one.
    pub hid: u8,
    /// Fraction numerator.
    pub m: u16,
    /// Fraction denominator.
    pub n: u16,
}

impl Frequency {
    pub(crate) const fn new(hz: u32, sel: u8, hid: u8, m: u16, n: u16) -> Self {
        Self { hz, sel, hid, m, n }
    }
    /// Park on the crystal.
    pub const XO: Self = Self::new(Inputs::XO, 0, 1, 0, 0);
}
/// RCG2 root generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Root {
    /// Per-controller setting index.
    pub(crate) slot: u8,
    /// Command offset.
    pub cmd: usize,
    /// Fractional counter width.
    pub mnd: u8,
    /// Park on the crystal before disabling.
    pub safe: bool,
    /// Serial engine can own frequency selection.
    pub dfs: bool,
    /// Propagate rate to parent.
    pub propagate: bool,
    /// Input choices.
    pub mux: &'static [Mux],
    /// Rate selection.
    pub mode: Mode,
    /// Table in ascending order.
    pub rates: &'static [Frequency],
}

impl Root {
    /// Resolve a hardware selector to a source.
    pub fn parent(self, sel: u8) -> Result<Source> {
        self.mux
            .iter()
            .find(|m| m.0 == sel)
            .map(|m| m.1)
            .ok_or(Error::Device(crate::Fault::Parent))
    }
}
/// Hardware function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Unimplemented binding.
    Unused,
    /// Alpha PLL.
    Pll(Pll),
    /// PLL post-divider.
    Post(Post),
    /// Root clock generator.
    Root(Root),
    /// Linear divider.
    Divider(Divider),
    /// Branch gate.
    Branch(Branch),
}

/// One binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    /// Binding index.
    pub id: u16,
    /// Hardware symbol.
    pub name: &'static str,
    /// Hardware function.
    pub kind: Kind,
    /// Voltage requirements.
    pub limits: Limits,
}
