//! Canoe (SM8850) mux geometry in GPIO order. Each string lists the
//! alternate names by selector, '-' marking a hole. A closing `egpio`
//! marks a pad that another processor can own, see [`super::pins::EGPIO`].
//! The other column is the PDC input. Source:
//! linux: pinctrl-canoe.c, canoe_groups and canoe_pdc_map (vendor 6.12).
//! Mainline's pinctrl-kaanapali.c has the same geometry. It joins the
//! per-lane names, and gives PDC input 87 to GPIO 213 instead of 198.
use crate::pins::NONE;

pub(crate) const PINS: [(&str, u8); 217] = [
    ("qup2_se0_l0 ibi_i3c egpio", 89),                         // 0
    ("qup2_se0_l1 ibi_i3c egpio", NONE),                       // 1
    ("qup2_se0_l2 egpio", NONE),                               // 2
    ("qup2_se0_l3 egpio", 97),                                 // 3
    ("qup2_se1_l0 ibi_i3c egpio", 90),                         // 4
    ("qup2_se1_l1 ibi_i3c egpio", NONE),                       // 5
    ("qup2_se1_l2 egpio", NONE),                               // 6
    ("qup2_se1_l3 egpio", 91),                                 // 7
    ("qup3_se1_l0 ibi_i3c", 92),                               // 8
    ("qup3_se1_l1 ibi_i3c", NONE),                             // 9
    ("qup3_se1_l2 cci_async_in1 - tsense_pwm2", NONE),         // 10
    ("qup3_se1_l3 cci_async_in2", 93),                         // 11
    ("qup3_se2_l0 ibi_i3c qup3_se1_l6", 101),                  // 12
    ("qup3_se2_l1 ibi_i3c qup3_se1_l4", NONE),                 // 13
    ("qup3_se2_l2", NONE),                                     // 14
    ("qup3_se2_l3 cci_async_in0 qup3_se1_l5", 115),            // 15
    ("qup3_se3_l0", NONE),                                     // 16
    ("qup3_se3_l1", 125),                                      // 17
    ("wcn_sw_ctrl qup3_se3_l2", 127),                          // 18
    ("wcn_sw qup3_se3_l3", 96),                                // 19
    ("qup3_se4_l0", NONE),                                     // 20
    ("qup3_se4_l1", NONE),                                     // 21
    ("qup3_se4_l2", NONE),                                     // 22
    ("qup3_se4_l3 qup3_se4_l6", 99),                           // 23
    ("qup3_se5_l0", 100),                                      // 24
    ("qup3_se5_l1", NONE),                                     // 25
    ("qup3_se5_l2", NONE),                                     // 26
    ("qup3_se5_l3 qdss_cti", 102),                             // 27
    ("qup4_se1_l0 ibi_i3c egpio", 103),                        // 28
    ("qup4_se1_l1 ibi_i3c egpio", NONE),                       // 29
    ("qup4_se1_l2", NONE),                                     // 30
    ("qup4_se1_l3 qdss_cti", 111),                             // 31
    ("qup4_se2_l0 ibi_i3c", 109),                              // 32
    ("qup4_se2_l1 ibi_i3c", NONE),                             // 33
    ("qup4_se2_l2", NONE),                                     // 34
    ("qup4_se2_l3", 85),                                       // 35
    ("qup1_se4_l0 uim1_data_mirb ibi_i3c", 110),               // 36
    ("qup1_se4_l1 uim1_clk_mirb ibi_i3c", NONE),               // 37
    ("qup1_se4_l2 qdss_gpio_tracedata0", NONE),                // 38
    ("qup1_se4_l3 uim1_reset_mirb qdss_gpio_tracedata1", 112), // 39
    (
        "qup1_se2_l0 cmu_rng0 ddr_bist_fail - qdss_gpio_tracedata6 gnss_adc0",
        NONE,
    ), // 40
    (
        "qup1_se2_l1 cmu_rng1 ddr_bist_start - qdss_gpio_tracedata7 gnss_adc0",
        NONE,
    ), // 41
    (
        "qup1_se2_l2 cmu_rng2 dbg_out_clk qdss_gpio_tracedata8 gnss_adc1",
        NONE,
    ), // 42
    ("qup1_se2_l3 cmu_rng3 - qdss_gpio_tracedata9 ddr_pxi2", 113), // 43
    ("qup1_se3_l0 ddr_bist_complete ddr_pxi1", NONE),          // 44
    ("qup1_se3_l1 ddr_bist_stop ddr_pxi1", NONE),              // 45
    ("qup1_se3_l2 ddr_pxi3", NONE),                            // 46
    ("qup1_se3_l3 dp_hot", 138),                               // 47
    ("qup4_se0_l0 ibi_i3c egpio", 114),                        // 48
    ("qup4_se0_l1 ibi_i3c egpio", NONE),                       // 49
    ("qup4_se0_l2 egpio", NONE),                               // 50
    ("qup4_se0_l3 egpio", 98),                                 // 51
    ("qup1_se5_l0 ddr_pxi2", NONE),                            // 52
    ("qup1_se5_l1 - ddr_pxi3", NONE),                          // 53
    ("qup1_se5_l2 uim1_data_mirc ddr_pxi0", NONE),             // 54
    ("qup1_se5_l3 uim1_clk_mirc ddr_pxi0", 88),                // 55
    ("qup1_se6_l0 uim1_reset_mirc", NONE),                     // 56
    ("qup1_se6_l1", 120),                                      // 57
    ("qup1_se6_l2", NONE),                                     // 58
    ("qup1_se6_l3 usb_phy vsense_trigger_mirnat", 121),        // 59
    ("qup1_se7_l0 usb_phy ibi_i3c", 122),                      // 60
    ("qup1_se7_l1 ibi_i3c", NONE),                             // 61
    ("qup1_se7_l2 qdss_gpio_tracedata4", NONE),                // 62
    ("qup1_se7_l3 qdss_gpio_tracedata5", 108),                 // 63
    ("qup3_se0_l0 qup3_se0_l2 prng_rosc1 tmess_prng1", 94),    // 64
    ("qup3_se0_l1 qup3_se0_l3 prng_rosc2 tmess_prng2", 107),   // 65
    ("i2chub0_se0_l0 prng_rosc3 tmess_prng3", NONE),           // 66
    ("i2chub0_se0_l1", 116),                                   // 67
    ("i2chub0_se2_l0 qdss_gpio_tracedata2", 129),              // 68
    ("i2chub0_se2_l1 qdss_gpio_tracedata3", 130),              // 69
    ("i2chub0_se3_l0 uim1_data_mird - atest_usb00", NONE),     // 70
    ("i2chub0_se3_l1 uim1_clk_mird - atest_usb01", NONE),      // 71
    (
        "i2chub0_se4_l0 uim1_reset_mird qdss_cti - atest_usb02",
        NONE,
    ), // 72
    ("i2chub0_se4_l1 qdss_cti jitter_bist atest_usb03", NONE), // 73
    ("qup1_se1_l0 aoss_cti", NONE),                            // 74
    ("qup1_se1_l1 aoss_cti", 135),                             // 75
    ("qup1_se1_l2 aoss_cti", NONE),                            // 76
    ("qup1_se1_l3 aoss_cti gnss_adc1", 123),                   // 77
    ("i2chub0_se1_l0", 119),                                   // 78
    ("i2chub0_se1_l1 usb0_hs", 131),                           // 79
    ("qup1_se0_l0 sdc40 qspi0", 139),                          // 80
    ("qup1_se0_l3 sdc42 qspi2", 132),                          // 81
    ("qup1_se0_l2 sdc43 qdss_cti qspi3", NONE),                // 82
    ("qup1_se0_l1 sdc4_clk qdss_cti qspi_clk", NONE),          // 83
    ("qup4_se3_l1 qup4_se3_l3", 118),                          // 84
    ("sd_write_protect prng_rosc0 tmess_prng0", 133),          // 85
    ("mdp_vsync mdp_vsync0_out mdp_vsync1_out gcc_gp2", 140),  // 86
    (
        "mdp_vsync mdp_vsync2_out mdp_vsync3_out mdp_vsync5_out gcc_gp3 - tsense_pwm1",
        141,
    ), // 87
    ("mdp_vsync_e mdp_esync0_out tb_trig_sdc2", 142),          // 88
    ("cam_mclk", NONE),                                        // 89
    ("cam_mclk", NONE),                                        // 90
    ("cam_asc_mclk2", NONE),                                   // 91
    ("cam_mclk", NONE),                                        // 92
    ("cam_asc_mclk4", NONE),                                   // 93
    ("cam_mclk pll_clk_aux", NONE),                            // 94
    ("cam_mclk", 143),                                         // 95
    ("cam_mclk", 144),                                         // 96
    ("mdp_vsync tsense_pwm3", 117),                            // 97
    ("mdp_vsync", 134),                                        // 98
    ("sys_throttle tsense_pwm4", 95),                          // 99
    ("mdp_esync1_out", NONE),                                  // 100
    ("", 145),                                                 // 101
    ("", 146),                                                 // 102
    ("pcie0_clk_req_n", 147),                                  // 103
    ("pll_bist_sync", 148),                                    // 104
    ("cci_timer0 tsense_pwm5", NONE),                          // 105
    ("cci_timer1 tsense_pwm6", NONE),                          // 106
    ("cci_timer4 cci_i2c_sda3", NONE),                         // 107
    ("cci_i2c_sda4", NONE),                                    // 108
    ("cci_i2c_sda0", NONE),                                    // 109
    ("cci_i2c_scl0", NONE),                                    // 110
    ("cci_i2c_sda1", NONE),                                    // 111
    ("cci_i2c_scl1", NONE),                                    // 112
    ("cci_i2c_sda2", NONE),                                    // 113
    ("cci_i2c_scl2", NONE),                                    // 114
    ("cci_i2c_sda5", NONE),                                    // 115
    ("cci_i2c_scl5", NONE),                                    // 116
    ("i2s1_sck qup2_se2_l0 phase_flag26", NONE),               // 117
    ("i2s1_data0 qup2_se2_l1 phase_flag27", NONE),             // 118
    ("i2s1_ws qup2_se2_l2 phase_flag25", NONE),                // 119
    ("i2s1_data1 qup2_se2_l3 audio_ext_mclk1 audio_ref_clk", 149), // 120
    ("audio_ext_mclk0 qup4_se3_l0 qup4_se3_l2", NONE),         // 121
    ("i2s0_sck qup2_se3_l0", NONE),                            // 122
    ("i2s0_data0 qup2_se3_l1 - phase_flag17", NONE),           // 123
    ("i2s0_data1 qup2_se3_l2 - phase_flag22", NONE),           // 124
    ("i2s0_ws qup2_se3_l3 phase_flag13", 150),                 // 125
    ("uim0_data qdss_gpio_tracedata15 atest_char3", NONE),     // 126
    ("uim0_clk qdss_gpio_tracectl atest_char2", NONE),         // 127
    ("uim0_reset qdss_gpio_traceclk atest_char1", NONE),       // 128
    (
        "uim0_present qdss_gpio_tracedata14 atest_usb0 atest_char0",
        137,
    ), // 129
    (
        "uim1_data_mira qup1_se2_l4 gcc_gp1 qdss_gpio_tracedata10",
        NONE,
    ), // 130
    (
        "uim1_clk_mira qup1_se2_l5 gcc_gp2 qdss_gpio_tracedata11",
        NONE,
    ), // 131
    (
        "uim1_reset_mira qup1_se2_l6 gcc_gp3 qdss_gpio_tracedata12",
        NONE,
    ), // 132
    ("uim1_present qdss_gpio_tracedata13 atest_char_start", 84), // 133
    ("", NONE),                                                // 134
    ("", NONE),                                                // 135
    ("", NONE),                                                // 136
    ("", NONE),                                                // 137
    ("", NONE),                                                // 138
    ("", NONE),                                                // 139
    ("", NONE),                                                // 140
    ("", NONE),                                                // 141
    ("", NONE),                                                // 142
    ("", NONE),                                                // 143
    ("coex_uart1_rx cmu_rng0", 151),                           // 144
    ("coex_uart1_tx cmu_rng1", NONE),                          // 145
    ("- vfr_0 coex_uart2_rx cmu_rng2 tb_trig_sdc4 qspi_cs", 152), // 146
    ("- coex_uart2_tx cmu_rng3 sdc41 qspi1", NONE),            // 147
    ("nav_gpio2 - sdc4_cmd qspi_cs", NONE),                    // 148
    ("cci_i2c_scl4", NONE),                                    // 149
    ("nav_gpio0 nav_gpio3", NONE),                             // 150
    ("nav_gpio1 vfr_1", 153),                                  // 151
    ("qlink_little_request", 154),                             // 152
    ("qlink_little_enable", NONE),                             // 153
    ("qlink_wmss", NONE),                                      // 154
    ("qlink_big_request qdss_cti", 106),                       // 155
    ("qlink_big_enable", NONE),                                // 156
    ("", NONE),                                                // 157
    ("qdss_cti gcc_gp1", 104),                                 // 158
    ("cci_timer2 tsense_pwm7", NONE),                          // 159
    ("cci_timer3 cci_i2c_scl3", NONE),                         // 160
    ("qup4_se4_l0 qup4_se4_l2", NONE),                         // 161
    ("qup4_se4_l1 qup4_se4_l3", 126),                          // 162
    ("egpio", NONE),                                           // 163
    ("egpio", 155),                                            // 164
    ("egpio", NONE),                                           // 165
    ("egpio", NONE),                                           // 166
    ("egpio", 156),                                            // 167
    ("egpio", NONE),                                           // 168
    ("phase_flag7 egpio", 157),                                // 169
    ("phase_flag12 egpio", 158),                               // 170
    ("phase_flag6 egpio", NONE),                               // 171
    ("phase_flag11 egpio", 159),                               // 172
    ("phase_flag10 egpio", NONE),                              // 173
    ("egpio", 160),                                            // 174
    ("phase_flag16 egpio", 161),                               // 175
    ("phase_flag9 egpio", NONE),                               // 176
    ("egpio", NONE),                                           // 177
    ("egpio", NONE),                                           // 178
    ("phase_flag1 egpio", 162),                                // 179
    ("phase_flag15 egpio", 163),                               // 180
    ("phase_flag8 egpio", NONE),                               // 181
    ("egpio", NONE),                                           // 182
    ("egpio", 164),                                            // 183
    ("phase_flag14 egpio", NONE),                              // 184
    ("phase_flag31 egpio", NONE),                              // 185
    ("egpio", 165),                                            // 186
    ("egpio", NONE),                                           // 187
    ("egpio", 128),                                            // 188
    ("egpio", 166),                                            // 189
    ("egpio", 105),                                            // 190
    ("egpio", 167),                                            // 191
    ("phase_flag30 egpio", NONE),                              // 192
    ("egpio", NONE),                                           // 193
    ("egpio", 168),                                            // 194
    ("egpio", 169),                                            // 195
    ("phase_flag3 egpio", 170),                                // 196
    ("phase_flag29 egpio", 171),                               // 197
    ("phase_flag4 egpio", 87),                                 // 198
    ("phase_flag19 egpio", 136),                               // 199
    ("egpio", 86),                                             // 200
    ("egpio", 172),                                            // 201
    ("egpio", 173),                                            // 202
    ("egpio", 174),                                            // 203
    ("phase_flag20 egpio", NONE),                              // 204
    ("egpio", 124),                                            // 205
    ("phase_flag23 egpio", NONE),                              // 206
    ("phase_flag28 egpio", NONE),                              // 207
    ("qup2_se4_l0 qup2_se4_l2 phase_flag24 egpio", NONE),      // 208
    ("qup2_se4_l1 qup2_se4_l3 egpio", 175),                    // 209
    ("phase_flag2 egpio", NONE),                               // 210
    ("phase_flag0 egpio", NONE),                               // 211
    ("egpio", NONE),                                           // 212
    ("egpio", NONE),                                           // 213
    ("phase_flag5 egpio", NONE),                               // 214
    ("phase_flag18 egpio", NONE),                              // 215
    ("phase_flag21 egpio", 176),                               // 216
];
/// Kept for the secure world and the always-on processors.
/// linux: `qcom,gpios-reserved` of `pinctrl@f000000`, on both boards.
pub(crate) const RESERVED: [u8; 15] = [
    36, 37, 38, 39, 40, 41, 42, 43, 74, 119, 120, 144, 145, 146, 147,
];
