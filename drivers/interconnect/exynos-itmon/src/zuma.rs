// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
//! Zuma ITMON v2 topology. Node, route and client tables adapted from
//! [zuma-itmon.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/zuma-itmon.c).
//! The group order is the interrupt order. A caller supplies the MMIO
//! mapping for each group.
/// Independent error identifier space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Data transfer.
    Data,
    /// Register access.
    Config,
}

/// Hardware monitor bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Group {
    /// NOCL1A_D.
    Nocl1aData,
    /// NOCL1B_D.
    Nocl1bData,
    /// NOCL2AA_D.
    Nocl2aaData,
    /// NOCL2AB_D.
    Nocl2abData,
    /// NOCL0_D.
    Nocl0Data,
    /// NOCL1A_P.
    Nocl1aConfig,
    /// NOCL1B_P.
    Nocl1bConfig,
    /// NOCL2AA_P.
    Nocl2aaConfig,
    /// NOCL2AB_P.
    Nocl2abConfig,
    /// NOCL0_P.
    Nocl0Config,
}

/// All monitor banks.
pub const GROUPS: [Group; 10] = [
    Group::Nocl1aData,
    Group::Nocl1bData,
    Group::Nocl2aaData,
    Group::Nocl2abData,
    Group::Nocl0Data,
    Group::Nocl1aConfig,
    Group::Nocl1bConfig,
    Group::Nocl2aaConfig,
    Group::Nocl2abConfig,
    Group::Nocl0Config,
];
/// Maximum physical nodes in one group.
pub const MAX_NODES: usize = 20;

/// One physical detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    /// Register bank.
    pub group: Group,
    /// IP name.
    pub name: &'static str,
    /// Enable bit.
    pub id: u8,
    /// Error-log identifier.
    pub eid: u8,
    /// Protocol control register index.
    pub check: u8,
    /// Timeout control register index.
    pub timeout: Option<u8>,
}

impl Node {
    const fn new(
        group: Group,
        name: &'static str,
        id: u8,
        eid: u8,
        check: u8,
        timeout: Option<u8>,
    ) -> Self {
        Self {
            group,
            name,
            id,
            eid,
            check,
            timeout,
        }
    }
    /// Initiators and targets have separate protocol banks.
    #[must_use]
    pub const fn initiator(self) -> bool {
        self.eid < 128
    }
    /// Local error reporting bit.
    #[must_use]
    pub const fn mask(self) -> u32 {
        if self.id < 32 { 1 << self.id } else { 0 }
    }
}
impl Group {
    /// Error identifier space.
    #[must_use]
    pub const fn path(self) -> Path {
        if (self as u8) < 5 {
            Path::Data
        } else {
            Path::Config
        }
    }
    /// SoC signal for the shared non-maskable interrupt.
    #[must_use]
    pub const fn nmi_mask(self) -> u32 {
        match self {
            Group::Nocl1aData | Group::Nocl1aConfig => 1 << 2,
            Group::Nocl1bData | Group::Nocl1bConfig => 1 << 3,
            Group::Nocl2aaData | Group::Nocl2aaConfig => 1 << 4,
            Group::Nocl2abData | Group::Nocl2abConfig => 1 << 5,
            Group::Nocl0Data | Group::Nocl0Config => 1 << 1,
        }
    }
    /// Nodes in enable-bit order.
    #[must_use]
    pub const fn nodes(self) -> &'static [Node] {
        match self {
            Group::Nocl1aData => NOCL1A_D,
            Group::Nocl1bData => NOCL1B_D,
            Group::Nocl2aaData => NOCL2AA_D,
            Group::Nocl2abData => NOCL2AB_D,
            Group::Nocl0Data => NOCL0_D,
            Group::Nocl1aConfig => NOCL1A_P,
            Group::Nocl1bConfig => NOCL1B_P,
            Group::Nocl2aaConfig => NOCL2AA_P,
            Group::Nocl2abConfig => NOCL2AB_P,
            Group::Nocl0Config => NOCL0_P,
        }
    }
    /// Local node by enable bit.
    pub fn node(self, id: u8) -> Option<&'static Node> {
        self.nodes().get(usize::from(id))
    }
    /// Look up an exact IP name within a network.
    pub fn named(self, name: &str) -> Option<&'static Node> {
        self.nodes().iter().find(|n| n.name == name)
    }
    /// Node owning a particular timeout register.
    pub fn timer(self, slot: u8) -> Option<&'static Node> {
        self.nodes().iter().find(|n| n.timeout == Some(slot))
    }
    /// Implemented reporting bits.
    #[must_use]
    pub const fn mask(self) -> u32 {
        (1 << self.nodes().len()) - 1
    }
}
impl Path {
    /// The source and detector may belong to different groups.
    #[inline]
    pub fn lookup(self, eid: u8) -> Option<&'static Node> {
        GROUPS
            .into_iter()
            .filter(|g| g.path() == self)
            .flat_map(Group::nodes)
            .find(|n| n.eid == eid)
    }
    /// Decode a frozen request's return path. The configuration path
    /// uses only the low two bits.
    pub fn port(self, id: u32, dest: &str) -> Option<&'static str> {
        let dest = if self == Self::Config {
            "CONFIGURATION"
        } else {
            dest
        };
        ROUTES
            .iter()
            .find(|&&(value, _, prefix, bits)| {
                u32::from(value) == id & u32::from(bits) && dest.starts_with(prefix)
            })
            .map(|&(_, name, _, _)| match name {
                "HIS1" => "HSI1",
                n => n,
            })
    }
}
/// Resolve the AXI USER selector using the initiator name. The route
/// and client tables use historical aliases for a few initiators.
pub fn client(port: &str, user: u32) -> Option<&'static str> {
    let key = match port {
        "CSSYS" => "CS",
        "TNR3" => "TMR3",
        "TNR5" => "TMR5",
        other => other,
    };
    CLIENTS
        .iter()
        .find(|&&(name, value, _, bits)| name == key && u32::from(value) == user & u32::from(bits))
        .map(|&(_, _, client, _)| client)
}

static NOCL1A_D: &[Node] = &[
    Node::new(Group::Nocl1aData, "AUR0", 0, 4, 0, None),
    Node::new(Group::Nocl1aData, "AUR1", 1, 5, 1, None),
    Node::new(Group::Nocl1aData, "BW", 2, 6, 2, None),
    Node::new(Group::Nocl1aData, "G3DMMU", 3, 7, 3, None),
    Node::new(Group::Nocl1aData, "G3D0", 4, 8, 4, None),
    Node::new(Group::Nocl1aData, "G3D1", 5, 9, 5, None),
    Node::new(Group::Nocl1aData, "G3D2", 6, 10, 6, None),
    Node::new(Group::Nocl1aData, "G3D3", 7, 11, 7, None),
    Node::new(Group::Nocl1aData, "TPU0", 8, 12, 8, None),
    Node::new(Group::Nocl1aData, "TPU1", 9, 13, 9, None),
    Node::new(Group::Nocl1aData, "NOCL1A_S0", 10, 69, 10, None),
    Node::new(Group::Nocl1aData, "NOCL1A_S1", 11, 70, 11, None),
    Node::new(Group::Nocl1aData, "NOCL1A_S2", 12, 71, 12, None),
    Node::new(Group::Nocl1aData, "NOCL1A_S3", 13, 72, 13, None),
    Node::new(Group::Nocl1aData, "NOCL1A_M0", 14, 193, 0, None),
    Node::new(Group::Nocl1aData, "NOCL1A_M1", 15, 194, 1, None),
    Node::new(Group::Nocl1aData, "NOCL1A_M2", 16, 195, 2, None),
    Node::new(Group::Nocl1aData, "NOCL1A_M3", 17, 196, 3, None),
];
static NOCL1B_D: &[Node] = &[
    Node::new(Group::Nocl1bData, "ALIVE", 0, 47, 0, None),
    Node::new(Group::Nocl1bData, "AOC", 1, 48, 1, None),
    Node::new(Group::Nocl1bData, "CSSYS", 2, 49, 2, None),
    Node::new(Group::Nocl1bData, "GSA", 3, 50, 3, None),
    Node::new(Group::Nocl1bData, "HSI0", 4, 51, 4, None),
    Node::new(Group::Nocl1bData, "HSI1", 5, 52, 5, None),
    Node::new(Group::Nocl1bData, "NOCL1B_M0", 6, 192, 0, None),
];
static NOCL2AA_D: &[Node] = &[
    Node::new(Group::Nocl2aaData, "DPUF0", 0, 14, 0, None),
    Node::new(Group::Nocl2aaData, "DPUF1", 1, 15, 1, None),
    Node::new(Group::Nocl2aaData, "HSI2", 2, 16, 2, None),
    Node::new(Group::Nocl2aaData, "ISPFE0", 3, 17, 3, None),
    Node::new(Group::Nocl2aaData, "ISPFE1", 4, 18, 4, None),
    Node::new(Group::Nocl2aaData, "ISPFE2", 5, 19, 5, None),
    Node::new(Group::Nocl2aaData, "ISPFE3", 6, 20, 6, None),
    Node::new(Group::Nocl2aaData, "MFC0", 7, 21, 7, None),
    Node::new(Group::Nocl2aaData, "MFC1", 8, 22, 8, None),
    Node::new(Group::Nocl2aaData, "RGBP0", 9, 23, 9, None),
    Node::new(Group::Nocl2aaData, "RGBP1", 10, 24, 10, None),
    Node::new(Group::Nocl2aaData, "RGBP2", 11, 25, 11, None),
    Node::new(Group::Nocl2aaData, "RGBP3", 12, 26, 12, None),
    Node::new(Group::Nocl2aaData, "RGBP4", 13, 27, 13, None),
    Node::new(Group::Nocl2aaData, "RGBP5", 14, 28, 14, None),
    Node::new(Group::Nocl2aaData, "RGBP6", 15, 29, 15, None),
    Node::new(Group::Nocl2aaData, "NOCL2AA_M0", 16, 197, 0, None),
    Node::new(Group::Nocl2aaData, "NOCL2AA_M1", 17, 198, 1, None),
];
static NOCL2AB_D: &[Node] = &[
    Node::new(Group::Nocl2abData, "GDC0", 0, 30, 0, None),
    Node::new(Group::Nocl2abData, "GDC1", 1, 31, 1, None),
    Node::new(Group::Nocl2abData, "GDC2", 2, 32, 2, None),
    Node::new(Group::Nocl2abData, "GSE", 3, 33, 3, None),
    Node::new(Group::Nocl2abData, "G2D0", 4, 34, 4, None),
    Node::new(Group::Nocl2abData, "G2D1", 5, 35, 5, None),
    Node::new(Group::Nocl2abData, "G2D2", 6, 36, 6, None),
    Node::new(Group::Nocl2abData, "MCSC0", 7, 37, 7, None),
    Node::new(Group::Nocl2abData, "MCSC1", 8, 38, 8, None),
    Node::new(Group::Nocl2abData, "MISC", 9, 39, 9, None),
    Node::new(Group::Nocl2abData, "TNR0", 10, 40, 10, None),
    Node::new(Group::Nocl2abData, "TNR1", 11, 41, 11, None),
    Node::new(Group::Nocl2abData, "TNR2", 12, 42, 12, None),
    Node::new(Group::Nocl2abData, "TNR3", 13, 43, 13, None),
    Node::new(Group::Nocl2abData, "TNR4", 14, 44, 14, None),
    Node::new(Group::Nocl2abData, "TNR5", 15, 45, 15, None),
    Node::new(Group::Nocl2abData, "YUVP", 16, 46, 16, None),
    Node::new(Group::Nocl2abData, "NOCL2AB_M0", 17, 199, 0, None),
    Node::new(Group::Nocl2abData, "NOCL2AB_M1", 18, 200, 1, None),
];
static NOCL0_D: &[Node] = &[
    Node::new(Group::Nocl0Data, "CPU0", 0, 0, 0, None),
    Node::new(Group::Nocl0Data, "CPU1", 1, 1, 1, None),
    Node::new(Group::Nocl0Data, "CPU2", 2, 2, 2, None),
    Node::new(Group::Nocl0Data, "CPU3", 3, 3, 3, None),
    Node::new(Group::Nocl0Data, "NOCL0_S0", 4, 65, 4, None),
    Node::new(Group::Nocl0Data, "NOCL0_S1", 5, 66, 5, None),
    Node::new(Group::Nocl0Data, "NOCL0_S2", 6, 67, 6, None),
    Node::new(Group::Nocl0Data, "NOCL0_S3", 7, 68, 7, None),
    Node::new(Group::Nocl0Data, "NOCL0_S4", 8, 64, 8, None),
    Node::new(Group::Nocl0Data, "NOCL0_IO0", 9, 128, 0, None),
    Node::new(Group::Nocl0Data, "NOCL0_IO1", 10, 129, 1, None),
    Node::new(Group::Nocl0Data, "NOCL0_DP", 11, 130, 2, Some(0)),
    Node::new(Group::Nocl0Data, "NOCL0_M0", 12, 131, 3, Some(1)),
    Node::new(Group::Nocl0Data, "NOCL0_M1", 13, 132, 4, Some(2)),
    Node::new(Group::Nocl0Data, "NOCL0_M2", 14, 133, 5, Some(3)),
    Node::new(Group::Nocl0Data, "NOCL0_M3", 15, 134, 6, Some(4)),
];
static NOCL1A_P: &[Node] = &[
    Node::new(Group::Nocl1aConfig, "P_NOCL1A_S0", 0, 64, 0, None),
    Node::new(Group::Nocl1aConfig, "AUR", 1, 140, 0, Some(0)),
    Node::new(Group::Nocl1aConfig, "BW", 2, 141, 1, Some(1)),
    Node::new(Group::Nocl1aConfig, "G3D", 3, 142, 2, Some(2)),
    Node::new(Group::Nocl1aConfig, "TPU", 4, 143, 3, Some(3)),
    Node::new(Group::Nocl1aConfig, "P_NOCL1A_M0", 5, 144, 4, Some(4)),
];
static NOCL1B_P: &[Node] = &[
    Node::new(Group::Nocl1bConfig, "P_NOCL1B_S0", 0, 65, 0, None),
    Node::new(Group::Nocl1bConfig, "AOC", 1, 145, 0, Some(0)),
    Node::new(Group::Nocl1bConfig, "GSA", 2, 146, 1, Some(1)),
    Node::new(Group::Nocl1bConfig, "HSI0", 3, 147, 2, Some(2)),
    Node::new(Group::Nocl1bConfig, "HSI1", 4, 148, 3, Some(3)),
    Node::new(Group::Nocl1bConfig, "P_NOCL1B_M0", 5, 149, 4, Some(4)),
];
static NOCL2AA_P: &[Node] = &[
    Node::new(Group::Nocl2aaConfig, "P_NOCL2AA_S0", 0, 66, 0, None),
    Node::new(Group::Nocl2aaConfig, "DPUB", 1, 150, 0, Some(0)),
    Node::new(Group::Nocl2aaConfig, "DPUF0", 2, 151, 1, Some(1)),
    Node::new(Group::Nocl2aaConfig, "DPUF1", 3, 152, 2, Some(2)),
    Node::new(Group::Nocl2aaConfig, "HSI2", 4, 165, 3, Some(3)),
    Node::new(Group::Nocl2aaConfig, "ISPFE", 5, 153, 4, Some(4)),
    Node::new(Group::Nocl2aaConfig, "MFC", 6, 154, 5, Some(5)),
    Node::new(Group::Nocl2aaConfig, "RGBP", 7, 155, 6, Some(6)),
    Node::new(Group::Nocl2aaConfig, "P_NOCL2AA_M0", 8, 156, 7, Some(7)),
];
static NOCL2AB_P: &[Node] = &[
    Node::new(Group::Nocl2abConfig, "P_NOCL2AB_S0", 0, 67, 0, None),
    Node::new(Group::Nocl2abConfig, "GDC", 1, 157, 0, Some(0)),
    Node::new(Group::Nocl2abConfig, "GSE", 2, 158, 1, Some(1)),
    Node::new(Group::Nocl2abConfig, "G2D", 3, 159, 2, Some(2)),
    Node::new(Group::Nocl2abConfig, "MCSC", 4, 160, 3, Some(3)),
    Node::new(Group::Nocl2abConfig, "TNR", 5, 161, 4, Some(4)),
    Node::new(Group::Nocl2abConfig, "YUVP", 6, 162, 5, Some(5)),
    Node::new(Group::Nocl2abConfig, "P_NOCL2AB_M0", 7, 163, 6, Some(6)),
];
static NOCL0_P: &[Node] = &[
    Node::new(Group::Nocl0Config, "BOOKER", 0, 0, 0, None),
    Node::new(Group::Nocl0Config, "CSSYS", 1, 1, 1, None),
    Node::new(Group::Nocl0Config, "NOCL0_DP", 2, 2, 2, None),
    Node::new(Group::Nocl0Config, "ALIVE", 3, 164, 0, Some(0)),
    Node::new(Group::Nocl0Config, "CPUCL0", 4, 128, 1, Some(1)),
    Node::new(Group::Nocl0Config, "EH", 5, 129, 2, Some(2)),
    Node::new(Group::Nocl0Config, "GIC", 6, 130, 3, Some(3)),
    Node::new(Group::Nocl0Config, "MIF0", 7, 131, 4, Some(4)),
    Node::new(Group::Nocl0Config, "MIF1", 8, 132, 5, Some(5)),
    Node::new(Group::Nocl0Config, "MIF2", 9, 133, 6, Some(6)),
    Node::new(Group::Nocl0Config, "MIF3", 10, 134, 7, Some(7)),
    Node::new(Group::Nocl0Config, "MISC", 11, 135, 8, Some(8)),
    Node::new(Group::Nocl0Config, "PERIC0", 12, 136, 9, Some(9)),
    Node::new(Group::Nocl0Config, "PERIC1", 13, 137, 10, Some(10)),
    Node::new(Group::Nocl0Config, "P_NOCL0_M0", 14, 138, 11, Some(11)),
    Node::new(Group::Nocl0Config, "P_NOCL0_M1", 15, 192, 12, None),
    Node::new(Group::Nocl0Config, "P_NOCL0_M2", 16, 193, 13, None),
    Node::new(Group::Nocl0Config, "P_NOCL0_M3", 17, 194, 14, None),
    Node::new(Group::Nocl0Config, "P_NOCL0_M4", 18, 195, 15, None),
    Node::new(Group::Nocl0Config, "SLC", 19, 139, 16, Some(12)),
];

// Return path ID, source port, destination prefix, ID mask.
static ROUTES: &[(u8, &str, &str, u8)] = &[
    (0, "AUR0", "NOCL0_IO0", 0x3f),
    (1, "AUR1", "NOCL0_IO0", 0x3f),
    (2, "BW", "NOCL0_IO0", 0x3f),
    (3, "TPU0", "NOCL0_IO0", 0x3f),
    (4, "TPU1", "NOCL0_IO0", 0x3f),
    (5, "G3DMMU", "NOCL0_IO0", 0x3f),
    (6, "G3D0", "NOCL0_IO0", 0x3f),
    (6, "G3D1", "NOCL0_IO1", 0x3f),
    (7, "DPUF0", "NOCL0_IO0", 0x3f),
    (8, "DPUF1", "NOCL0_IO0", 0x3f),
    (9, "ISPFE0", "NOCL0_IO0", 0x3f),
    (10, "ISPFE1", "NOCL0_IO0", 0x3f),
    (11, "ISPFE2", "NOCL0_IO0", 0x3f),
    (12, "ISPFE3", "NOCL0_IO0", 0x3f),
    (13, "RGBP2", "NOCL0_IO0", 0x3f),
    (14, "HSI2", "NOCL0_IO0", 0x3f),
    (15, "MFC0", "NOCL0_IO0", 0x3f),
    (16, "MFC1", "NOCL0_IO0", 0x3f),
    (17, "RGBP0", "NOCL0_IO0", 0x3f),
    (18, "RGBP1", "NOCL0_IO0", 0x3f),
    (19, "RGBP3", "NOCL0_IO0", 0x3f),
    (20, "RGBP4", "NOCL0_IO0", 0x3f),
    (21, "RGBP5", "NOCL0_IO0", 0x3f),
    (22, "RGBP6", "NOCL0_IO0", 0x3f),
    (23, "GDC0", "NOCL0_IO0", 0x3f),
    (24, "GDC1", "NOCL0_IO0", 0x3f),
    (25, "GDC2", "NOCL0_IO0", 0x3f),
    (26, "G2D0", "NOCL0_IO0", 0x3f),
    (27, "G2D1", "NOCL0_IO0", 0x3f),
    (28, "G2D2", "NOCL0_IO0", 0x3f),
    (29, "GSE", "NOCL0_IO0", 0x3f),
    (30, "MCSC0", "NOCL0_IO0", 0x3f),
    (31, "MCSC1", "NOCL0_IO0", 0x3f),
    (32, "MISC", "NOCL0_IO0", 0x3f),
    (33, "YUVP", "NOCL0_IO0", 0x3f),
    (34, "TNR0", "NOCL0_IO0", 0x3f),
    (35, "TNR1", "NOCL0_IO0", 0x3f),
    (36, "TNR2", "NOCL0_IO0", 0x3f),
    (37, "TNR3", "NOCL0_IO0", 0x3f),
    (38, "TNR4", "NOCL0_IO0", 0x3f),
    (39, "TNR5", "NOCL0_IO0", 0x3f),
    (40, "AUR0", "NOCL0_IO1", 0x3f),
    (41, "AUR1", "NOCL0_IO1", 0x3f),
    (42, "BW", "NOCL0_IO1", 0x3f),
    (43, "TPU0", "NOCL0_IO1", 0x3f),
    (44, "TPU1", "NOCL0_IO1", 0x3f),
    (45, "G3DMMU", "NOCL0_IO1", 0x3f),
    (46, "G3D2", "NOCL0_IO0", 0x3f),
    (46, "G3D3", "NOCL0_IO1", 0x3f),
    (47, "DPUF0", "NOCL0_IO1", 0x3f),
    (48, "DPUF1", "NOCL0_IO1", 0x3f),
    (49, "ISPFE0", "NOCL0_IO1", 0x3f),
    (50, "ISPFE1", "NOCL0_IO1", 0x3f),
    (51, "ISPFE2", "NOCL0_IO1", 0x3f),
    (52, "ISPFE3", "NOCL0_IO1", 0x3f),
    (53, "RGBP2", "NOCL0_IO1", 0x3f),
    (54, "HSI2", "NOCL0_IO1", 0x3f),
    (55, "MFC0", "NOCL0_IO1", 0x3f),
    (56, "MFC1", "NOCL0_IO1", 0x3f),
    (57, "RGBP0", "NOCL0_IO1", 0x3f),
    (58, "RGBP1", "NOCL0_IO1", 0x3f),
    (59, "RGBP3", "NOCL0_IO1", 0x3f),
    (60, "RGBP4", "NOCL0_IO1", 0x3f),
    (61, "RGBP5", "NOCL0_IO1", 0x3f),
    (62, "RGBP6", "NOCL0_IO1", 0x3f),
    (63, "GDC0", "NOCL0_IO1", 0x3f),
    (64, "GDC1", "NOCL0_IO1", 0x3f),
    (65, "GDC2", "NOCL0_IO1", 0x3f),
    (66, "G2D0", "NOCL0_IO1", 0x3f),
    (67, "G2D1", "NOCL0_IO1", 0x3f),
    (68, "G2D2", "NOCL0_IO1", 0x3f),
    (69, "GSE", "NOCL0_IO1", 0x3f),
    (70, "MCSC0", "NOCL0_IO1", 0x3f),
    (71, "MCSC1", "NOCL0_IO1", 0x3f),
    (72, "MISC", "NOCL0_IO1", 0x3f),
    (73, "YUVP", "NOCL0_IO1", 0x3f),
    (74, "TNR0", "NOCL0_IO1", 0x3f),
    (75, "TNR1", "NOCL0_IO1", 0x3f),
    (76, "TNR2", "NOCL0_IO1", 0x3f),
    (77, "TNR3", "NOCL0_IO1", 0x3f),
    (78, "TNR4", "NOCL0_IO1", 0x3f),
    (79, "TNR5", "NOCL0_IO1", 0x3f),
    (80, "ALIVE", "NOCL0_IO", 0x3f),
    (81, "AOC", "NOCL0_IO", 0x3f),
    (82, "CSSYS", "NOCL0_IO", 0x3f),
    (83, "GSA", "NOCL0_IO", 0x3f),
    (84, "HSI0", "NOCL0_IO", 0x3f),
    (85, "HIS1", "NOCL0_IO", 0x3f),
    (0, "CPU0", "NOCL0_M0", 0x3f),
    (0, "CPU1", "NOCL0_M1", 0x3f),
    (0, "CPU2", "NOCL0_M2", 0x3f),
    (0, "CPU3", "NOCL0_M3", 0x3f),
    (1, "AUR0", "NOCL0_M", 0x3f),
    (2, "AUR1", "NOCL0_M", 0x3f),
    (3, "BW", "NOCL0_M", 0x3f),
    (4, "TPU0", "NOCL0_M", 0x3f),
    (5, "TPU1", "NOCL0_M", 0x3f),
    (6, "G3DMMU", "NOCL0_M", 0x3f),
    (7, "G3D0", "NOCL0_M0", 0x3f),
    (7, "G3D1", "NOCL0_M1", 0x3f),
    (7, "G3D2", "NOCL0_M2", 0x3f),
    (7, "G3D3", "NOCL0_M3", 0x3f),
    (8, "DPUF0", "NOCL0_M", 0x3f),
    (9, "DPUF1", "NOCL0_M", 0x3f),
    (10, "ISPFE0", "NOCL0_M", 0x3f),
    (11, "ISPFE1", "NOCL0_M", 0x3f),
    (12, "ISPFE2", "NOCL0_M", 0x3f),
    (13, "ISPFE3", "NOCL0_M", 0x3f),
    (14, "RGBP2", "NOCL0_M", 0x3f),
    (15, "HSI2", "NOCL0_M", 0x3f),
    (16, "MFC0", "NOCL0_M", 0x3f),
    (17, "MFC1", "NOCL0_M", 0x3f),
    (18, "RGBP0", "NOCL0_M", 0x3f),
    (19, "RGBP1", "NOCL0_M", 0x3f),
    (20, "RGBP3", "NOCL0_M", 0x3f),
    (21, "RGBP4", "NOCL0_M", 0x3f),
    (22, "RGBP5", "NOCL0_M", 0x3f),
    (23, "RGBP6", "NOCL0_M", 0x3f),
    (24, "GDC0", "NOCL0_M", 0x3f),
    (25, "GDC1", "NOCL0_M", 0x3f),
    (26, "GDC2", "NOCL0_M", 0x3f),
    (27, "G2D0", "NOCL0_M", 0x3f),
    (28, "G2D1", "NOCL0_M", 0x3f),
    (29, "G2D2", "NOCL0_M", 0x3f),
    (30, "GSE", "NOCL0_M", 0x3f),
    (31, "MCSC0", "NOCL0_M", 0x3f),
    (32, "MCSC1", "NOCL0_M", 0x3f),
    (33, "MISC", "NOCL0_M", 0x3f),
    (34, "YUVP", "NOCL0_M", 0x3f),
    (35, "TNR0", "NOCL0_M", 0x3f),
    (36, "TNR1", "NOCL0_M", 0x3f),
    (37, "TNR2", "NOCL0_M", 0x3f),
    (38, "TNR3", "NOCL0_M", 0x3f),
    (39, "TNR4", "NOCL0_M", 0x3f),
    (40, "TNR5", "NOCL0_M", 0x3f),
    (41, "ALIVE", "NOCL0_M", 0x3f),
    (42, "AOC", "NOCL0_M", 0x3f),
    (43, "CSSYS", "NOCL0_M", 0x3f),
    (44, "GSA", "NOCL0_M", 0x3f),
    (45, "HSI0", "NOCL0_M", 0x3f),
    (46, "HIS1", "NOCL0_M", 0x3f),
    (0, "AUR0", "NOCL0_DP", 0x3f),
    (1, "AUR1", "NOCL0_DP", 0x3f),
    (2, "BW", "NOCL0_DP", 0x3f),
    (3, "TPU0", "NOCL0_DP", 0x3f),
    (4, "TPU1", "NOCL0_DP", 0x3f),
    (5, "G3DMMU", "NOCL0_DP", 0x3f),
    (6, "G3D0", "NOCL0_DP", 0x3f),
    (7, "DPUF0", "NOCL0_DP", 0x3f),
    (8, "DPUF1", "NOCL0_DP", 0x3f),
    (9, "ISPFE0", "NOCL0_DP", 0x3f),
    (10, "ISPFE1", "NOCL0_DP", 0x3f),
    (11, "ISPFE2", "NOCL0_DP", 0x3f),
    (12, "ISPFE3", "NOCL0_DP", 0x3f),
    (13, "RGBP2", "NOCL0_DP", 0x3f),
    (14, "HSI2", "NOCL0_DP", 0x3f),
    (15, "MFC0", "NOCL0_DP", 0x3f),
    (16, "MFC1", "NOCL0_DP", 0x3f),
    (17, "RGBP0", "NOCL0_DP", 0x3f),
    (18, "RGBP1", "NOCL0_DP", 0x3f),
    (19, "RGBP3", "NOCL0_DP", 0x3f),
    (20, "RGBP4", "NOCL0_DP", 0x3f),
    (21, "RGBP5", "NOCL0_DP", 0x3f),
    (22, "RGBP6", "NOCL0_DP", 0x3f),
    (23, "GDC0", "NOCL0_DP", 0x3f),
    (24, "GDC1", "NOCL0_DP", 0x3f),
    (25, "GDC2", "NOCL0_DP", 0x3f),
    (26, "G2D0", "NOCL0_DP", 0x3f),
    (27, "G2D1", "NOCL0_DP", 0x3f),
    (28, "G2D2", "NOCL0_DP", 0x3f),
    (29, "GSE", "NOCL0_DP", 0x3f),
    (30, "MCSC0", "NOCL0_DP", 0x3f),
    (31, "MCSC1", "NOCL0_DP", 0x3f),
    (32, "MISC", "NOCL0_DP", 0x3f),
    (33, "YUVP", "NOCL0_DP", 0x3f),
    (34, "TNR0", "NOCL0_DP", 0x3f),
    (35, "TNR1", "NOCL0_DP", 0x3f),
    (36, "TNR2", "NOCL0_DP", 0x3f),
    (37, "TNR3", "NOCL0_DP", 0x3f),
    (38, "TNR4", "NOCL0_DP", 0x3f),
    (39, "TNR5", "NOCL0_DP", 0x3f),
    (40, "ALIVE", "NOCL0_DP", 0x3f),
    (41, "AOC", "NOCL0_DP", 0x3f),
    (42, "CSSYS", "NOCL0_DP", 0x3f),
    (43, "GSA", "NOCL0_DP", 0x3f),
    (44, "HSI0", "NOCL0_DP", 0x3f),
    (45, "HIS1", "NOCL0_DP", 0x3f),
    (0, "BOOKER", "CONFIGURATION", 0x3),
    (1, "CSSYS", "CONFIGURATION", 0x3),
    (2, "NOCL0_DP", "CONFIGURATION", 0x3),
];
// Source port, USER comparison, client, mask.
static CLIENTS: &[(&str, u8, &str, u8)] = &[
    ("AUR0", 0x0, "AUR_M0", 0x0),
    ("AUR1", 0x0, "AUR_M1", 0x1),
    ("AUR1", 0x1, "SYSMMU_S0_AUR", 0x1),
    ("BW", 0x0, "BW M0", 0x1),
    ("BW", 0x1, "SYSMMU_S0_BW", 0x1),
    ("G3D0", 0x0, "GPU M0", 0x0),
    ("G3D1", 0x0, "GPU M1", 0x0),
    ("G3D2", 0x0, "GPU M2", 0x0),
    ("G3D3", 0x0, "GPU M3", 0x0),
    ("G3DMMU", 0x0, "SYSMMU_S0_G3D", 0x0),
    ("TPU0", 0x0, "TPU_M0", 0x0),
    ("TPU1", 0x0, "TPU_M1", 0x1),
    ("TPU1", 0x1, "SYSMMU_S0_TPU", 0x1),
    ("GSA", 0x1, "SYSMMU_S0_GSA_ZM", 0x1),
    ("GSA", 0x6, "uGME", 0x7),
    ("GSA", 0x2, "CA32_GSACORE", 0x1f),
    ("GSA", 0xa, "SC_GSACORE", 0x1f),
    ("GSA", 0x12, "DMA_GSACORE", 0x1f),
    ("GSA", 0x1a, "DAP", 0x1f),
    ("GSA", 0x0, "CA32_GSACORE_BAAW", 0xf),
    ("GSA", 0x4, "SC_GSACORE_BAAW", 0xf),
    ("GSA", 0x8, "DMA_GSACORE_BAAW", 0xf),
    ("GSA", 0xc, "DAP_BAAW", 0xf),
    ("ALIVE", 0x1, "SYSMMU_S0_ALIVE (S2)", 0x1),
    ("ALIVE", 0x0, "APM", 0x7),
    ("ALIVE", 0x2, "GREBE_DBGCORE", 0x7),
    ("ALIVE", 0x4, "APM_DMA", 0x7),
    ("ALIVE", 0x6, "PMU", 0x7),
    ("HSI0", 0x1, "SYSMMU_S0_HSI0", 0x1),
    ("HSI0", 0x0, "USB32DRD", 0x1),
    ("HSI1", 0x1, "SYSMMU_S0_HSI1", 0x1),
    ("HSI1", 0x0, "PCIE_GEN3_0", 0x1),
    ("CS", 0x2, "SYSMMU_S0_CPUCL0", 0x3),
    ("CS", 0x0, "CORESIGHT (AXI-M1)", 0x3),
    ("CS", 0x1, "CORESIGHT (AXI-M0)", 0x3),
    ("AOC", 0x1, "SYSMMU_S0_AOC", 0x1),
    ("AOC", 0x0, "AOC", 0x1),
    ("DPUF0", 0x1, "DPUF1_DMA_TOP (M0)", 0x1),
    ("DPUF0", 0x0, "DPUF0_DMA_TOP (M0)", 0x1),
    ("DPUF1", 0x0, "DPUF0_DMA_TOP (M1)", 0x3),
    ("DPUF1", 0x1, "SYSMMU_S0_DPUF0", 0x3),
    ("DPUF1", 0x2, "DPUF1_DMA_TOP (M1)", 0x7),
    ("DPUF1", 0x6, "SYSMMU_S0_DPUF1", 0x7),
    ("HSI2", 0x0, "SYSMMU_S0_HSI2", 0x1),
    ("HSI2", 0x1, "PCIE_GEN3A_1", 0x7),
    ("HSI2", 0x3, "PCIE_GEN3B_1", 0x7),
    ("HSI2", 0x5, "UFS_EMBD", 0x7),
    ("HSI2", 0x7, "MMC_CARD", 0x7),
    ("ISPFE0", 0x0, "ISPFE (M0)", 0x0),
    ("ISPFE1", 0x0, "ISPFE (M1)", 0x1),
    ("ISPFE1", 0x1, "SYSMMU_S0_ISPFE", 0x1),
    ("ISPFE2", 0x0, "ISPFE (M2)", 0x1),
    ("ISPFE2", 0x1, "SYSMMU_S1_ISPFE", 0x1),
    ("ISPFE3", 0x0, "ISPFE (M3)", 0x1),
    ("ISPFE3", 0x1, "SYSMMU_S2_ISPFE", 0x1),
    ("MFC0", 0x0, "MFC (M0)", 0x0),
    ("MFC1", 0x0, "MFC (M1)", 0x1),
    ("MFC1", 0x1, "SYSMMU_S0_MFC", 0x1),
    ("RGBP0", 0x0, "RGBP (M2)", 0x1),
    ("RGBP0", 0x1, "RGBP (M4)", 0x1),
    ("RGBP1", 0x1, "SYSMMU_S0_RGBP", 0x1),
    ("RGBP1", 0x0, "RGBP (M1)", 0x7),
    ("RGBP1", 0x2, "RGBP (M3)", 0x7),
    ("RGBP1", 0x4, "RGBP (M5)", 0x7),
    ("RGBP1", 0x6, "RGBP (M7)", 0x7),
    ("RGBP2", 0x0, "MCFP (M0/1)", 0x0),
    ("RGBP3", 0x0, "MCFP (M2)", 0x0),
    ("RGBP4", 0x0, "MCFP (M3)", 0x0),
    ("RGBP5", 0x0, "MCFP (M4)", 0x3),
    ("RGBP5", 0x1, "MCFP (M5)", 0x3),
    ("RGBP5", 0x2, "MCFP (M11)", 0x3),
    ("RGBP6", 0x1, "SYSMMU_S1_RGBP", 0x1),
    ("RGBP6", 0x0, "MCFP (M6)", 0xf),
    ("RGBP6", 0x2, "MCFP (M7)", 0xf),
    ("RGBP6", 0x4, "MCFP (M8)", 0xf),
    ("RGBP6", 0x6, "MCFP (M9)", 0xf),
    ("RGBP6", 0x8, "MCFP (M10)", 0xf),
    ("GDC0", 0x0, "GDC0 (M0)", 0x3),
    ("GDC0", 0x1, "GDC0 (M2)", 0x3),
    ("GDC0", 0x2, "GDC0 (M4)", 0x3),
    ("GDC1", 0x1, "SYSMMU_S0_GDC", 0x1),
    ("GDC1", 0x0, "GDC1 (M0)", 0x7),
    ("GDC1", 0x2, "GDC1 (M2)", 0x7),
    ("GDC1", 0x4, "GDC1 (M4)", 0x7),
    ("GDC1", 0x6, "RGBP (M0)", 0x7),
    ("GDC2", 0x0, "LME", 0x0),
    ("GSE", 0x1, "SYSMMU_S0_GSE", 0x1),
    ("GSE", 0x0, "GSE (M0)", 0x7),
    ("GSE", 0x2, "GSE (M1)", 0x7),
    ("GSE", 0x4, "GSE (M2)", 0x7),
    ("G2D0", 0x0, "SYSMMU_TNR0 (S2)", 0x0),
    ("G2D1", 0x0, "SYSMMU_TNR0 (S1)", 0x0),
    ("G2D2", 0x1, "SYSMMU_S0_G2D", 0x1),
    ("G2D2", 0x0, "JPEG", 0x1),
    ("MCSC0", 0x1, "MCSC (M0)", 0x3),
    ("MCSC0", 0x2, "MCSC (M2)", 0x3),
    ("MCSC0", 0x0, "MCSC (M3)", 0x3),
    ("MCSC1", 0x1, "SYSMMU_S0_MCSC", 0x1),
    ("MCSC1", 0x0, "MCSC (M1)", 0x7),
    ("MCSC1", 0x2, "MCSC (M4)", 0x7),
    ("MCSC1", 0x4, "MCSC (M5)", 0x7),
    ("MCSC1", 0x6, "MCSC (M6)", 0x7),
    ("MISC", 0x1, "SYSMMU_S0_MISC", 0x1),
    ("MISC", 0x0, "SC", 0xf),
    ("MISC", 0x2, "RTIC", 0xf),
    ("MISC", 0x4, "SPDMA0", 0xf),
    ("MISC", 0x6, "PDMA0", 0xf),
    ("MISC", 0x8, "DIT", 0xf),
    ("MISC", 0xa, "SPDMA1", 0xf),
    ("MISC", 0xc, "PDMA1", 0xf),
    ("TNR0", 0x0, "GTNR_MERGE (M0)", 0x1),
    ("TNR0", 0x1, "GTNR_MERGE (M1)", 0x1),
    ("TNR1", 0x1, "SYSMMU_S0_TNR", 0x1),
    ("TNR1", 0x0, "GTNR_MERGE (M2)", 0x3),
    ("TNR1", 0x2, "GTNR_MERGE (M8)", 0x3),
    ("TNR2", 0x1, "SYSMMU_S1_TNR", 0x1),
    ("TNR2", 0x0, "GTNR_MERGE (M3)", 0x3),
    ("TNR2", 0x2, "GTNR_MERGE (M9)", 0x3),
    ("TMR3", 0x0, "GTNR_MERGE (M4)", 0x1),
    ("TMR3", 0x1, "GTNR_MERGE (M5)", 0x1),
    ("TNR4", 0x0, "GTNR_MERGE (M6)", 0x1),
    ("TNR4", 0x1, "GTNR_MERGE (M7)", 0x1),
    ("TMR5", 0x1, "SYSMMU_S2_TNR", 0x1),
    ("TMR5", 0x0, "GTNR_ALIGN_M0", 0x3),
    ("TMR5", 0x2, "GTNR_ALIGN_M1", 0x3),
    ("YUVP", 0x1, "SYSMMU_S0_YUVP", 0x1),
    ("YUVP", 0x0, "YUVP (M0)", 0x7),
    ("YUVP", 0x2, "YUVP (M1)", 0x7),
    ("YUVP", 0x4, "YUVP (M4)", 0x7),
];
