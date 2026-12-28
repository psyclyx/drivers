//! IPA 5.5 hardware tables. Mainline has other resource counts for the same
//! version, so these follow the downstream driver that runs on the SM8850.
//! linux: ipa3_rsrc_src_grp_config, ipa3_rsrc_dst_grp_config and
//! ipa3_ep_mapping in the downstream ipa_utils.c.
use crate::{
    Bus, Limit,
    regs::v5::{
        DST_RSRC_GRP_01_RSRC_TYPE, DST_RSRC_GRP_23_RSRC_TYPE, DST_RSRC_GRP_45_RSRC_TYPE,
        DST_RSRC_GRP_67_RSRC_TYPE, SRC_RSRC_GRP_01_RSRC_TYPE, SRC_RSRC_GRP_23_RSRC_TYPE,
        SRC_RSRC_GRP_45_RSRC_TYPE, SRC_RSRC_GRP_67_RSRC_TYPE,
    },
};
use hw::{Mmio, Reg};
/// Uplink resource group.
pub const UPLINK: u8 = 0;
/// Downlink resource group.
pub const DOWNLINK: u8 = 1;
/// Low-latency resource group.
pub const URGENT: u8 = 4;
/// First word of [`crate::Area::Events`], which tells the microcontroller
/// that local memory is initialized. linux: _ipa_init_sram_v3.
pub const EVENTS: u32 = 0xabcd_ef01;
/// DDR and PCIe masters. Zero writes means no limit. The downstream driver
/// asks for 16 DDR writes, which its four-bit field stores as zero.
pub const MASTERS: [Bus; 2] = [
    Bus {
        writes: 0,
        reads: 12,
        beats: 0,
    },
    Bus {
        writes: 0,
        reads: 8,
        beats: 0,
    },
];
const fn limit(min: u8, max: u8) -> Limit {
    Limit { min, max }
}
const NONE: Limit = limit(0, 0);
const ANY: Limit = limit(0, 63);
const SOME: Limit = limit(1, 63);
/// Packet contexts, descriptor lists, descriptor buffers, HPS DMA and ACK
/// entries of the eight groups toward IPA.
pub const SOURCE: [[Limit; 8]; 5] = [
    [limit(3, 9), limit(4, 10), NONE, NONE, SOME, ANY, NONE, NONE],
    [
        Limit::fixed(9),
        Limit::fixed(12),
        NONE,
        NONE,
        Limit::fixed(10),
        NONE,
        NONE,
        NONE,
    ],
    [
        Limit::fixed(9),
        Limit::fixed(24),
        NONE,
        NONE,
        Limit::fixed(20),
        NONE,
        NONE,
        NONE,
    ],
    [ANY, ANY, ANY, ANY, SOME, ANY, NONE, NONE],
    [
        Limit::fixed(22),
        Limit::fixed(16),
        NONE,
        NONE,
        Limit::fixed(16),
        NONE,
        NONE,
        NONE,
    ],
];
/// Data sectors, DPS DMA and segmentation contexts of the eight groups away
/// from IPA.
pub const DESTINATION: [[Limit; 8]; 3] = [
    [
        Limit::fixed(6),
        Limit::fixed(5),
        NONE,
        NONE,
        NONE,
        NONE,
        Limit::fixed(39),
        NONE,
    ],
    [limit(0, 3), limit(0, 3), NONE, NONE, NONE, NONE, NONE, NONE],
    [ANY, ANY, NONE, NONE, NONE, NONE, NONE, NONE],
];
const SOURCES: [Reg<u32>; 4] = [
    SRC_RSRC_GRP_01_RSRC_TYPE,
    SRC_RSRC_GRP_23_RSRC_TYPE,
    SRC_RSRC_GRP_45_RSRC_TYPE,
    SRC_RSRC_GRP_67_RSRC_TYPE,
];
const DESTINATIONS: [Reg<u32>; 4] = [
    DST_RSRC_GRP_01_RSRC_TYPE,
    DST_RSRC_GRP_23_RSRC_TYPE,
    DST_RSRC_GRP_45_RSRC_TYPE,
    DST_RSRC_GRP_67_RSRC_TYPE,
];
fn table(m: &impl Mmio, sets: &[[Limit; 8]], regs: [Reg<u32>; 4]) {
    for (i, set) in sets.iter().enumerate() {
        for (pair, reg) in set.as_chunks::<2>().0.iter().zip(regs) {
            let [x, y] = pair.map(|v| v.word().unwrap_or_default());
            m.write(reg.at(i, 32), x | (y << 16));
        }
    }
}
/// linux: ipa3_set_resorce_groups_min_max_limits.
pub(crate) fn resources(m: &impl Mmio) {
    table(m, &SOURCE, SOURCES);
    table(m, &DESTINATION, DESTINATIONS);
}
/// Transmitter that serves a consumer, zero for the uplink one. Fixed per
/// endpoint in the downstream table, which has no register to read it from.
pub const fn transmitter(id: u8) -> u8 {
    !matches!(id, 16 | 17 | 19..=22) as u8
}
