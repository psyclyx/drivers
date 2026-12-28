//! Power domains of the canoe (SM8850) clock controllers, in the binding
//! order of each controller. Offsets are relative to that controller's
//! window.
//! linux: gcc-canoe.c, dispcc-canoe.c, gpucc-canoe.c, videocc-canoe.c for
//! silicon revision 2, camcc-canoe.c and evacc-canoe.c.
use crate::{Ballot, Config, Control, Handoff, Layout, Timeouts};
use Supply::{Cx, Gfx, Mmcx, MmcxMxc, Mx};
/// Parent supply of a domain. Vote for it from before the domain powers up
/// until after it is down, across [`crate::Controller::start`] and
/// [`crate::Controller::restore`] too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Supply {
    /// Core.
    Cx,
    /// Memory.
    Mx,
    /// Multimedia core.
    Mmcx,
    /// Multimedia core and memory together.
    MmcxMxc,
    /// Graphics core.
    Gfx,
}
/// One domain and what it depends on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// Vendor name without the `_gdsc` ending.
    pub name: &'static str,
    /// Settings for [`crate::Controller::new`].
    pub config: Config,
    /// Parent supply.
    pub supply: Option<Supply>,
    /// Domain of the same list that has to be on first and off last.
    pub parent: Option<u8>,
    /// Needs a bandwidth vote from the cameras to memory while on.
    pub memory_path: bool,
}
const CONFIG: Config = Config {
    retain: true,
    ramp: Some([2, 2]),
    handoff: Handoff::Power,
    timeouts: Timeouts::CANOE,
    ..Config::DIRECT
};
const fn domain(
    name: &'static str,
    gdscr: usize,
    clock_wait: u8,
    supply: Option<Supply>,
) -> Domain {
    Domain {
        name,
        config: Config {
            clock_wait: Some(clock_wait),
            layout: Layout {
                gdscr,
                complete: true,
                ..Layout::SINGLE
            },
            ..CONFIG
        },
        supply,
        parent: None,
        memory_path: false,
    }
}
impl Domain {
    const fn vote(mut self, bit: u8) -> Self {
        self.config.voted = true;
        self.config.layout.vote = Some(Ballot {
            offset: 0x5_214c,
            mask: 1 << bit,
        });
        self
    }
    const fn trigger(mut self) -> Self {
        self.config.trigger = true;
        self
    }
    const fn control(mut self, control: Control) -> Self {
        self.config.control = control;
        self
    }
    const fn under(mut self, parent: u8) -> Self {
        self.parent = Some(parent);
        self
    }
}
/// Global controller. The two PCIe domains share a vote word with each
/// other: serialize them.
pub const GCC: [Domain; 6] = [
    domain("gcc_pcie_0", 0x6_b004, 15, Some(Cx)).vote(0),
    domain("gcc_pcie_0_phy", 0x6_c000, 2, Some(Mx)).vote(2),
    domain("gcc_ufs_mem_phy", 0x9_e000, 2, Some(Mx)),
    domain("gcc_ufs_phy", 0x7_7004, 15, Some(Cx)),
    domain("gcc_usb30_prim", 0x3_9004, 15, None),
    domain("gcc_usb3_phy", 0x5_0018, 2, Some(Mx)),
];
/// Display controller. Neither domain is ever switched off again.
pub const DISPCC: [Domain; 2] = [
    domain("disp_cc_mdss_core", 0x9000, 15, Some(Mmcx))
        .trigger()
        .control(Control::Sticky),
    domain("disp_cc_mdss_core_int2", 0xb000, 15, Some(Mmcx))
        .trigger()
        .control(Control::Sticky),
];
/// Graphics management controller. Linux also registers the switch for the
/// SMMU and for the management unit, as children of this one. Here each
/// takes its own [`crate::Vote`]. The kernel polls the status word twice
/// before it gives up on it.
pub const GPUCC: [Domain; 1] = [Domain {
    name: "gpu_cc_cx",
    config: Config {
        voted: true,
        clock_wait: Some(8),
        timeouts: Timeouts {
            power: hw::Bound::new(hw::time::us(4000), hw::time::us(1)),
            ..Timeouts::CANOE
        },
        layout: Layout {
            gdscr: 0x9080,
            status: Some(0x9094),
            ..Layout::SINGLE
        },
        ..CONFIG
    },
    supply: Some(Cx),
    parent: None,
    memory_path: false,
}];
/// Graphics core, in a window of its own. The management unit's firmware
/// powers it. Its registers need the domain of [`GPUCC`].
pub const GXCLKCTL: [Domain; 1] =
    [domain("gx_clkctl_gx", 0, 15, Some(Gfx)).control(Control::Firmware)];
/// Video controller, second silicon revision.
pub const VIDEOCC: [Domain; 5] = [
    domain("video_cc_mvs0a", 0x807c, 15, Some(MmcxMxc)).trigger(),
    domain("video_cc_mvs0", 0x80a8, 6, Some(MmcxMxc))
        .trigger()
        .under(4),
    domain("video_cc_mvs0_vpp1", 0x80f4, 15, Some(MmcxMxc)).trigger(),
    domain("video_cc_mvs0_vpp0", 0x8120, 15, Some(MmcxMxc)).trigger(),
    domain("video_cc_mvs0c", 0x814c, 6, Some(MmcxMxc)),
];
/// Camera controller.
pub const CAMCC: [Domain; 6] = [
    domain("cam_cc_ipe_0", 0x2_0174, 15, Some(MmcxMxc))
        .trigger()
        .under(5),
    domain("cam_cc_ofe", 0x2_00c8, 15, Some(MmcxMxc))
        .trigger()
        .under(5),
    domain("cam_cc_tfe_0", 0x2_1004, 15, Some(MmcxMxc)).under(5),
    domain("cam_cc_tfe_1", 0x2_1080, 15, Some(MmcxMxc)).under(5),
    domain("cam_cc_tfe_2", 0x2_10e4, 15, Some(MmcxMxc)).under(5),
    Domain {
        memory_path: true,
        ..domain("cam_cc_titan_top", 0x2_1334, 15, Some(MmcxMxc))
    },
];
/// Vision controller.
pub const EVACC: [Domain; 2] = [
    domain("eva_cc_mvs0", 0x8068, 6, Some(MmcxMxc))
        .trigger()
        .under(1),
    domain("eva_cc_mvs0c", 0x8034, 6, Some(MmcxMxc)),
];
