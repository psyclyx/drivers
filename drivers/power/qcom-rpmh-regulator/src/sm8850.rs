//! Rails of the OnePlus 15, boards 24831 and 24863. From the children of
//! `rsc@18900000` in the production device tree. The comments give the
//! regulator behind each rail.
use crate::rail::{Class, Kind, Mode, Rail, Vrm};

const fn arc(name: &'static str, initial: u16, min: u16) -> Rail {
    Rail::new(name, Kind::Arc { initial, min })
}
const fn vrm(name: &'static str, v: Vrm) -> Rail {
    Rail::new(name, Kind::Vrm(v))
}
/// The description of one rail.
pub fn rail(name: &str) -> Option<Rail> {
    RAILS.into_iter().find(|r| r.name == name)
}
/// Every rail, once.
pub const RAILS: [Rail; 83] = [
    arc("mss.lvl", 16, 16),                                   // pmh0110_d_s1_level
    arc("nsp.lvl", 16, 16),                                   // pmh0110_d_s2_level
    arc("nsp2.lvl", 16, 16),                                  // pmh0110_d_s4_level
    arc("gfx.lvl", 16, 16),                                   // pmh0110_f_s1_level
    arc("gmxc.lvl", 16, 16),                                  // pmh0110_f_s10_level
    arc("cx.lvl", 384, 16),                                   // pmh0110_g_s5_level
    arc("mmcx.lvl", 384, 56),                                 // pmh0110_d_s7_level
    arc("mxc.lvl", 384, 16),                                  // pmh0110_f_s9_level
    arc("lcx.lvl", 16, 16),                                   // pmh0110_g_s8_level
    arc("ebi.lvl", 16, 16),                                   // pmh0110_i_s1_level
    arc("mx.lvl", 384, 16),                                   // pmh0110_i_s10_level
    arc("lmx.lvl", 16, 16),                                   // pmh0110_i_l1_level
    vrm("B1B_E0", Vrm::new(3_008_000, 4_000_000, 3_296_000)), // pmh0101_bob1
    vrm("B2B_E0", Vrm::new(2_704_000, 3_552_000, 2_720_000)), // pmh0101_bob2
    vrm(
        "L1B_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l1
    vrm(
        "L2B_E0",
        Vrm::new(3_008_000, 3_048_000, 3_008_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            20_000,
            Mode::Auto,
        ),
    ), // pmh0101_l2
    vrm(
        "L4B_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l4
    vrm(
        "L5B_E0",
        Vrm::new(3_100_000, 3_148_000, 3_104_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            10_000,
            Mode::Auto,
        ),
    ), // pmh0101_l5
    vrm(
        "L6B_E0",
        Vrm::new(1_800_000, 3_008_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            20_000,
            Mode::Auto,
        ),
    ), // pmh0101_l6
    vrm(
        "L7B_E0",
        Vrm::new(1_800_000, 3_008_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            20_000,
            Mode::Auto,
        ),
    ), // pmh0101_l7
    vrm(
        "L8B_E0",
        Vrm::new(1_800_000, 3_008_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            10_000,
            Mode::Auto,
        ),
    ), // pmh0101_l8
    vrm(
        "L9B_E0",
        Vrm::new(3_200_000, 3_200_000, 3_200_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            80_000,
            Mode::High,
        ),
    ), // pmh0101_l9
    vrm(
        "L10B_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l10
    vrm(
        "L11B_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l11
    vrm(
        "L12B_E0",
        Vrm::new(1_200_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l12
    vrm(
        "L13B_E0",
        Vrm::new(3_000_000, 3_000_000, 3_000_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            10_000,
            Mode::Auto,
        ),
    ), // pmh0101_l13
    vrm(
        "L14B_E0",
        Vrm::new(3_200_000, 3_200_000, 3_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            10_000,
            Mode::Auto,
        ),
    ), // pmh0101_l14
    vrm(
        "L15B_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l15
    vrm(
        "L16B_E0",
        Vrm::new(3_300_000, 3_300_000, 3_300_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l16
    vrm(
        "L17B_E0",
        Vrm::new(2_504_000, 2_504_000, 2_504_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            80_000,
            Mode::High,
        ),
    ), // pmh0101_l17
    vrm(
        "L18B_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0101_l18
    Rail::new("LS1B_E0", Kind::Xob),                          // pmh0101_ls1
    Rail::new("LS2B_E0", Kind::Xob),                          // pmh0101_ls2
    Rail::new("LS3B_E0", Kind::Xob),                          // pmh0101_ls3
    Rail::new("LS4B_E0", Kind::Xob),                          // pmh0101_ls4
    vrm("S10D_E0", Vrm::new(1_000_000, 1_100_000, 1_052_000)), // pmh0110_d_s10
    vrm(
        "L1D_E0",
        Vrm::new(1_200_000, 1_256_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_d_l1
    vrm(
        "L2D_E0",
        Vrm::new(912_000, 958_000, 912_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_d_l2
    vrm(
        "L3D_E0",
        Vrm::new(880_000, 880_000, 880_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_d_l3
    vrm(
        "L4D_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_d_l4
    vrm("S6F_E0", Vrm::new(300_000, 570_000, 500_000)),       // pmh0110_f_s6
    vrm(
        "S7F_E0",
        Vrm::new(1_224_000, 1_372_000, 1_256_000).modes(
            Class::FtSmps,
            Mode::Retention,
            Mode::High,
            100_000,
            Mode::Retention,
        ),
    ), // pmh0110_f_s7
    vrm("S8F_E0", Vrm::new(1_800_000, 2_000_000, 1_856_000)), // pmh0110_f_s8
    vrm(
        "L1F_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_f_l1
    vrm(
        "L2F_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Retention,
            Mode::Low,
            30_000,
            Mode::Low,
        ),
    ), // pmh0110_f_l2
    vrm(
        "L3F_E0",
        Vrm::new(880_000, 936_000, 880_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_f_l3
    vrm(
        "L4F_E0",
        Vrm::new(880_000, 912_000, 880_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_f_l4
    vrm("S7G_E0", Vrm::new(800_000, 1_100_000, 800_000)),     // pmh0110_g_s7
    vrm("S9G_E0", Vrm::new(1_000_000, 1_100_000, 1_052_000)), // pmh0110_g_s9
    vrm(
        "L1G_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Retention,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_g_l1
    vrm(
        "L2G_E0",
        Vrm::new(1_800_000, 1_800_000, 1_800_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_g_l2
    vrm(
        "L3G_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_g_l3
    vrm(
        "L4G_E0",
        Vrm::new(912_000, 912_000, 912_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_g_l4
    vrm("S7I_E0", Vrm::new(900_000, 972_000, 904_000)),       // pmh0110_i_s7
    vrm(
        "L2I_E0",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo7,
            Mode::Retention,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_i_l2
    vrm(
        "L3I_E0",
        Vrm::new(880_000, 920_000, 880_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_i_l3
    vrm(
        "L4I_E0",
        Vrm::new(1_048_000, 1_048_000, 1_048_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::Auto,
            30_000,
            Mode::Auto,
        ),
    ), // pmh0110_i_l4
    vrm("S1J_E1", Vrm::new(400_000, 1_000_000, 852_000)),     // pmh0104_s1
    vrm("S2J_E1", Vrm::new(500_000, 1_100_000, 852_000)),     // pmh0104_s2
    vrm("S3J_E1", Vrm::new(1_200_000, 1_300_000, 1_224_000)), // pmh0104_s3
    vrm("S4J_E1", Vrm::new(300_000, 1_000_000, 752_000)),     // pmh0104_s4
    vrm(
        "L1K_E1",
        Vrm::new(300_000, 1_100_000, 856_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l1
    vrm(
        "L2K_E1",
        Vrm::new(700_000, 1_000_000, 700_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l2
    vrm(
        "L3K_E1",
        Vrm::new(1_200_000, 1_200_000, 1_200_000).modes(
            Class::Ldo5,
            Mode::Pass,
            Mode::High,
            25,
            Mode::High,
        ),
    ), // pmr735d_l3
    vrm(
        "L4K_E1",
        Vrm::new(1_000_000, 1_200_000, 1_000_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l4
    vrm(
        "L5K_E1",
        Vrm::new(700_000, 1_000_000, 700_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l5
    vrm(
        "L6K_E1",
        Vrm::new(1_700_000, 2_000_000, 1_700_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l6
    vrm(
        "L7K_E1",
        Vrm::new(700_000, 848_000, 700_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            30_000,
            Mode::High,
        ),
    ), // pmr735d_l7
    vrm(
        "L1M_E1",
        Vrm::new(1_000_000, 1_100_000, 1_000_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            100_000,
            Mode::High,
        ),
    ), // pm8010_m_l1
    vrm(
        "L2M_E1",
        Vrm::new(1_100_000, 1_200_000, 1_100_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            100_000,
            Mode::High,
        ),
    ), // pm8010_m_l2
    vrm("L3M_E1", Vrm::new(2_800_000, 2_900_000, 2_800_000)), // pm8010_m_l3
    vrm("L4M_E1", Vrm::new(2_800_000, 2_800_000, 2_800_000)), // pm8010_m_l4
    vrm("L5M_E1", Vrm::new(1_200_000, 1_800_000, 1_800_000)), // pm8010_m_l5
    vrm("L6M_E1", Vrm::new(1_800_000, 2_200_000, 1_800_000)), // pm8010_m_l6
    vrm("L7M_E1", Vrm::new(2_800_000, 2_800_000, 2_800_000)), // pm8010_m_l7
    vrm(
        "L1N_E1",
        Vrm::new(1_096_000, 1_200_000, 1_096_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            100_000,
            Mode::High,
        ),
    ), // pm8010_n_l1
    vrm(
        "L2N_E1",
        Vrm::new(800_000, 1_200_000, 800_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::High,
            100_000,
            Mode::High,
        ),
    ), // pm8010_n_l2
    vrm("L3N_E1", Vrm::new(1_800_000, 1_800_000, 1_800_000)), // pm8010_n_l3
    vrm("L4N_E1", Vrm::new(1_800_000, 1_800_000, 1_800_000)), // pm8010_n_l4
    vrm("L5N_E1", Vrm::new(2_800_000, 2_800_000, 2_800_000)), // pm8010_n_l5
    vrm("L6N_E1", Vrm::new(2_800_000, 2_800_000, 2_800_000)), // pm8010_n_l6
    vrm("L7N_E1", Vrm::new(3_304_000, 3_304_000, 3_304_000)), // pm8010_n_l7
    Rail::new("vrm.wcal", Kind::Pbs),                         // pmk8850_wcal_pbs
];
