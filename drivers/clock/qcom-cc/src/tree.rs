//! Hardware descriptors shared by the Holi and canoe clock providers.
use crate::{Error, Invalid, Result, canoe, dispcc, gcc, gpucc};
/// Clock provider. The unprefixed names are Holi (SM4350), the others
/// canoe (SM8850).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// Global clock controller.
    Gcc,
    /// Display clock controller.
    Dispcc,
    /// Graphics clock controller.
    Gpucc,
    /// Canoe global clock controller.
    CanoeGcc,
    /// Canoe reference clock switches of the PCIe, UFS and USB PHYs.
    CanoeTcsrcc,
    /// Canoe display clock controller.
    CanoeDispcc,
    /// Canoe display oscillator. It shares the window of
    /// [`Self::CanoeDispcc`] and none of its registers, and only needs MX.
    CanoeDispccMx,
    /// Canoe graphics management clock controller.
    CanoeGpucc,
    /// Canoe video clock controller, second silicon revision.
    CanoeVideocc,
    /// Canoe camera clock controller.
    CanoeCamcc,
    /// Canoe camera sensor master clock controller.
    CanoeCambistmclkcc,
    /// Canoe computer vision clock controller.
    CanoeEvacc,
}
/// One register write a vendor probe makes beside the clock tree.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Poke {
    /// Register.
    pub offset: usize,
    /// Bits replaced. All ones writes the word without reading it.
    pub mask: u32,
    /// Their value.
    pub value: u32,
}
/// Memory power handshake of a branch, both ways before the gate moves.
/// The request is active low.
/// linux: clk_branch2_mem_ops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    /// Request register.
    pub offset: usize,
    /// Request bits, cleared to power the memory.
    pub mask: u32,
    /// Acknowledge register.
    pub ack: usize,
    /// Any of these set means powered.
    pub ack_mask: u32,
}
/// What sets one controller apart from the others, beside its tables.
pub(crate) struct Profile {
    pub clocks: &'static [Descriptor],
    pub resets: &'static [usize],
    /// Resets that use bit 2 of a branch word instead of bit 0.
    pub ares: &'static [u16],
    /// Shared PLL enable votes.
    pub votes: usize,
    /// Writes of the vendor probe, after the PLLs are configured.
    pub probe: &'static [Poke],
    /// Branches with a memory handshake.
    pub mem: &'static [(u16, Memory)],
    /// Branches Linux opens and never closes, clk_branch2_aon_ops.
    pub kept: &'static [u16],
    /// Clocks the clock and resource manager hardware runs. Linux votes
    /// for them there and never writes their registers.
    pub crm: &'static [u16],
    /// Bytes of register window.
    pub window: usize,
    /// Second generation blocks: parked roots are under hardware clock
    /// control and an opening gate may report idle through its NoC state.
    pub canoe: bool,
}
const fn holi(clocks: &'static [Descriptor], resets: &'static [usize], window: usize) -> Profile {
    Profile {
        clocks,
        resets,
        ares: &[],
        votes: crate::regs::APCS_PLL_ENA_VOTE.offset,
        probe: &[],
        mem: &[],
        kept: &[],
        crm: &[],
        window,
        canoe: false,
    }
}
static HOLI_GCC: Profile = holi(&gcc::CLOCKS, &gcc::RESETS, 0xc_7004);
static HOLI_DISPCC: Profile = holi(&dispcc::CLOCKS, &dispcc::RESETS, 0x1_0004);
static HOLI_GPUCC: Profile = holi(&gpucc::CLOCKS, &gpucc::RESETS, 0x9000);
static CANOE: [Profile; 9] = [
    canoe::gcc::PROFILE,
    canoe::tcsrcc::PROFILE,
    canoe::dispcc::PROFILE,
    canoe::dispcc_mx::PROFILE,
    canoe::gpucc::PROFILE,
    canoe::videocc::PROFILE,
    canoe::camcc::PROFILE,
    canoe::cambistmclkcc::PROFILE,
    canoe::evacc::PROFILE,
];
/// Does a short list hold this binding?
const fn listed(list: &[u16], id: u16) -> bool {
    let mut i = 0;
    while i < list.len() {
        if list[i] == id {
            return true;
        }
        i += 1;
    }
    false
}

impl Block {
    /// The canoe controllers in the order their drivers probe.
    pub const CANOE: [Self; 9] = [
        Self::CanoeGcc,
        Self::CanoeTcsrcc,
        Self::CanoeDispcc,
        Self::CanoeDispccMx,
        Self::CanoeGpucc,
        Self::CanoeVideocc,
        Self::CanoeCamcc,
        Self::CanoeCambistmclkcc,
        Self::CanoeEvacc,
    ];
    pub(crate) const fn profile(self) -> &'static Profile {
        match self {
            Self::Gcc => &HOLI_GCC,
            Self::Dispcc => &HOLI_DISPCC,
            Self::Gpucc => &HOLI_GPUCC,
            Self::CanoeGcc => &CANOE[0],
            Self::CanoeTcsrcc => &CANOE[1],
            Self::CanoeDispcc => &CANOE[2],
            Self::CanoeDispccMx => &CANOE[3],
            Self::CanoeGpucc => &CANOE[4],
            Self::CanoeVideocc => &CANOE[5],
            Self::CanoeCamcc => &CANOE[6],
            Self::CanoeCambistmclkcc => &CANOE[7],
            Self::CanoeEvacc => &CANOE[8],
        }
    }
    /// Descriptors including holes in the binding ABI.
    pub const fn clocks(self) -> &'static [Descriptor] {
        self.profile().clocks
    }
    /// Bytes of register window the controller is mapped with.
    pub const fn window(self) -> usize {
        self.profile().window
    }
    /// Register of the shared PLL enable votes.
    pub const fn pll_votes(self) -> usize {
        self.profile().votes
    }
    /// Writes made once at start beside the clock tree: clocks that stay
    /// on without a binding, memory retention and hardware gating.
    pub const fn probe(self) -> &'static [Poke] {
        self.profile().probe
    }
    /// Memory power handshake of one branch.
    pub fn memory(self, id: u16) -> Option<Memory> {
        let list = self.profile().mem;
        list.iter().find(|m| m.0 == id).map(|m| m.1)
    }
    /// Is this a branch that stays open once opened?
    pub const fn kept(self, id: u16) -> bool {
        listed(self.profile().kept, id)
    }
    /// Does the clock and resource manager hardware run this clock? Such a
    /// root or PLL takes no rate here. Its ordinary branches still gate.
    pub const fn managed(self, id: u16) -> bool {
        listed(self.profile().crm, id)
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
        self.profile().resets
    }
    /// The assertion bit within a reset register.
    pub const fn reset_bit(self, id: u16) -> u8 {
        if listed(self.profile().ares, id) {
            2
        } else {
            0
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
    /// Second DSI PHY pixel source.
    Dsi1,
    /// Second DSI PHY byte source.
    Byte1,
    /// Display oscillator PLL of the other display controller.
    DispPll2,
    /// DisplayPort PHY link clock, 0 to 3.
    DpLink(u8),
    /// DisplayPort PHY divided VCO, 0 to 3.
    DpVco(u8),
    /// PCIe PHY pipe clock.
    PciePipe,
    /// UFS PHY receive symbol clock, lane 0.
    UfsRx0,
    /// UFS PHY receive symbol clock, lane 1.
    UfsRx1,
    /// UFS PHY transmit symbol clock, lane 0.
    UfsTx0,
    /// USB PHY pipe clock.
    UsbPipe,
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
    /// Enabled pixel source of the second DSI PHY.
    pub dsi1: u32,
    /// Enabled byte source of the second DSI PHY.
    pub byte1: u32,
    /// Enabled DISP_CC_PLL2 rate.
    pub disp_pll2: u32,
    /// Enabled DisplayPort link clocks.
    pub dp_link: [u32; 4],
    /// Enabled DisplayPort divided VCO clocks.
    pub dp_vco: [u32; 4],
    /// Enabled PCIe pipe clock.
    pub pcie_pipe: u32,
    /// Enabled UFS receive symbol clocks.
    pub ufs_rx: [u32; 2],
    /// Enabled UFS transmit symbol clock.
    pub ufs_tx: u32,
    /// Enabled USB pipe clock.
    pub usb_pipe: u32,
}

impl Inputs {
    /// Reference frequency used by the integer and fractional tables.
    pub const XO: u32 = 19_200_000;
    /// No optional source present.
    pub const NONE: Self = Self {
        sleep: 0,
        test: 0,
        gcc_disp: 0,
        dsi: 0,
        byte: 0,
        gpu_gpll0: 0,
        gpu_gpll0_div: 0,
        dsi1: 0,
        byte1: 0,
        disp_pll2: 0,
        dp_link: [0; 4],
        dp_vco: [0; 4],
        pcie_pipe: 0,
        ufs_rx: [0; 2],
        ufs_tx: 0,
        usb_pipe: 0,
    };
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
            Input::Dsi1 => self.dsi1,
            Input::Byte1 => self.byte1,
            Input::DispPll2 => self.disp_pll2,
            Input::DpLink(n) => self.dp_link[(n & 3) as usize],
            Input::DpVco(n) => self.dp_vco[(n & 3) as usize],
            Input::PciePipe => self.pcie_pipe,
            Input::UfsRx0 => self.ufs_rx[0],
            Input::UfsRx1 => self.ufs_rx[1],
            Input::UfsTx0 => self.ufs_tx,
            Input::UsbPipe => self.usb_pipe,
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
    /// Multimedia core.
    Mmcx,
    /// Multimedia memory.
    Mxc,
}
impl Rail {
    /// Number of rails.
    pub const COUNT: usize = 5;
}

/// Maximum frequency per performance level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Rail to raise before enabling.
    pub supply: Rail,
    /// Rails raised to the same level with it.
    pub also: &'static [Rail],
    /// Ordered (maximum Hz, RPM level) pairs.
    pub levels: &'static [(u32, u16)],
}

impl Limits {
    pub(crate) const NONE: Self = Self::new(Rail::Cx, &[]);
    pub(crate) const fn new(supply: Rail, levels: &'static [(u32, u16)]) -> Self {
        Self {
            supply,
            also: &[],
            levels,
        }
    }
    pub(crate) const fn with(self, also: &'static [Rail]) -> Self {
        Self { also, ..self }
    }
    /// Every rail this clock needs at one level.
    pub fn rails(self) -> impl Iterator<Item = Rail> {
        core::iter::once(self.supply).chain(self.also.iter().copied())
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

/// Configuration of the PLL types canoe uses. The register order is the
/// vendor's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trim {
    /// Integer multiplier.
    pub l: u32,
    /// Calibration multiplier.
    pub cal: u32,
    /// Fraction.
    pub alpha: u32,
    /// Configuration words.
    pub config: [u32; 4],
    /// Outputs and post-dividers.
    pub user: [u32; 2],
    /// Test words.
    pub test: [u32; 5],
    /// Hold in reset while off. linux: DISABLE_TO_OFF.
    pub off: bool,
    /// Vote the calibration level at each enable. linux: ENABLE_IN_PREPARE.
    pub boost: bool,
}
/// PLL register layout and sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Holi local PLLs.
    Fabia,
    /// Holi fixed PLLs.
    Agera,
    /// Canoe fractional PLL. Without a trim the firmware set it up.
    Taycan(Option<&'static Trim>),
    /// Canoe integer PLL.
    Rivian(&'static Trim),
    /// Canoe low power PLL multiplying the sleep clock.
    Pongo(&'static Trim),
}
/// Local alpha PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pll {
    /// Mode register.
    pub base: usize,
    /// APCS vote bit if firmware has selected FSM mode.
    pub vote: Option<u8>,
    /// Registers and sequence.
    pub layout: Layout,
    /// Supports set_rate.
    pub variable: bool,
    /// Nominal frequency, zero if the source names none.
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

/// Two bit mux with no divider. Follows the consumer's choice of parent,
/// or the input nearest a demanded rate.
/// linux: clk_regmap_mux_closest_ops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selector {
    pub(crate) slot: u8,
    /// Register.
    pub offset: usize,
    /// Input choices.
    pub mux: &'static [Mux],
}
impl Selector {
    /// Selection field.
    pub const MASK: u32 = 3;
    /// Resolve a selection to a source.
    pub fn parent(self, sel: u8) -> Result<Source> {
        resolve(self.mux, sel)
    }
}
fn resolve(mux: &[Mux], sel: u8) -> Result<Source> {
    mux.iter()
        .find(|m| m.0 == sel)
        .map(|m| m.1)
        .ok_or(Error::Device(crate::Fault::Parent))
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
    /// DisplayPort stream clock, the nearest ratio the counter holds.
    Dp,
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
        resolve(self.mux, sel)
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
    /// Input selector.
    Mux(Selector),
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
