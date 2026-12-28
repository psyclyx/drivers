//! Pin numbers of the two SoCs, and the Holi mux geometry in GPIO order. Each string lists alternate names
//! by selector, '-' marking a hole. The other columns are the packed
//! wake bit (16 per word) and the independent MPM IRQ. Source:
//! linux: pinctrl-holi.c, holi_groups and holi_mpm_map.
use crate::{Error, Invalid, Result, Unsupported, canoe};
pub(crate) const NONE: u8 = 255;
const PINS: [(&str, u8, u8); 156] = [
    ("ibi_i3c qup00 cri_trng", 96, 84),               // 0
    ("ibi_i3c qup00 cri_trng", NONE, NONE),           // 1
    ("qup00 CCI_I2C cri_trng qdss_cti", NONE, NONE),  // 2
    ("qup00 CCI_I2C sp_cmu dbg_out qdss_cti", 97, 6), // 3
    ("qup14 qup14 sdc1_tb", 51, 7),                   // 4
    ("qup14 qup14 sdc2_tb", NONE, NONE),              // 5
    ("MDP_VSYNC qdss_cti", NONE, NONE),               // 6
    ("qdss_cti", 98, 8),                              // 7
    ("GP_PDM1 qdss_gpio", 99, 9),                     // 8
    ("qdss_gpio", 100, 10),                           // 9
    ("", NONE, NONE),                                 // 10
    ("", 52, 11),                                     // 11
    ("m_voc dp_hot - phase_flag0", 53, 13),           // 12
    ("qup10 pll_bypassnl", 54, 14),                   // 13
    ("qup10 pll_reset", NONE, NONE),                  // 14
    ("qup10", NONE, NONE),                            // 15
    ("qup10", 55, 16),                                // 16
    ("- phase_flag1 qup10", 56, 17),                  // 17
    ("- phase_flag2", 57, 18),                        // 18
    ("qup12 qup12 ddr_bist", 58, 19),                 // 19
    ("qup12 qup12 ddr_bist", NONE, NONE),             // 20
    ("gcc_gp2 ddr_bist", 59, 20),                     // 21
    ("gcc_gp3 ddr_bist", 60, 21),                     // 22
    ("MDP_VSYNC edp_lcd", 61, 23),                    // 23
    ("MDP_VSYNC", 62, 24),                            // 24
    ("qup13_f1 qup13_f2", 63, 25),                    // 25
    ("qup13_f1 qup13_f2", NONE, NONE),                // 26
    ("qup11_f1 qup11_f2 MDP_VSYNC PLL_BIST - qdss_gpio14", 64, 26), // 27
    ("qup11_f1 qup11_f2 MDP_VSYNC - qdss_gpio15", 65, 27), // 28
    ("cam_mclk", NONE, NONE),                         // 29
    ("cam_mclk", NONE, NONE),                         // 30
    ("cam_mclk", NONE, NONE),                         // 31
    ("cam_mclk", NONE, NONE),                         // 32
    ("cam_mclk", NONE, NONE),                         // 33
    ("cci_timer0 - phase_flag3 qdss_gpio12", 101, NONE), // 34
    ("cci_timer1 CCI_ASYNC - phase_flag4 qdss_gpio13", 102, NONE), // 35
    ("cci_timer2 CCI_ASYNC - phase_flag5 qdss_gpio14", 103, NONE), // 36
    ("cci_timer3 GP_PDM0 - phase_flag6 qdss_gpio15", 104, 28), // 37
    ("cci_timer4 - phase_flag7 qdss_gpio2", 105, 29), // 38
    ("CCI_I2C - phase_flag8 qdss_gpio0", NONE, NONE), // 39
    ("CCI_I2C - phase_flag9 qdss_gpio1", NONE, NONE), // 40
    ("CCI_I2C - phase_flag10 qdss_gpio2", NONE, NONE), // 41
    ("CCI_I2C - phase_flag11 qdss_gpio3", NONE, NONE), // 42
    ("CCI_I2C - phase_flag12 qdss_gpio4", NONE, NONE), // 43
    ("CCI_I2C - phase_flag13 qdss_gpio5", NONE, NONE), // 44
    ("qup02 - phase_flag14 qdss_gpio6", NONE, NONE),  // 45
    ("qup02 - phase_flag15 qdss_gpio7", NONE, NONE),  // 46
    ("mdp_vsync0 - phase_flag16 qdss_gpio3", NONE, NONE), // 47
    (
        "CCI_ASYNC mdp_vsync1 gcc_gp1 - phase_flag17 qdss_gpio8 qup02",
        106,
        30,
    ), // 48
    ("vfr_1 - phase_flag18 qdss_gpio9", NONE, NONE),  // 49
    ("- phase_flag19 qdss_gpio10", 66, 31),           // 50
    ("- phase_flag20 qdss_gpio11", 67, 32),           // 51
    ("CCI_ASYNC GP_PDM1 - phase_flag21 qdss_gpio12", 68, 33), // 52
    ("CCI_ASYNC - phase_flag22 qdss_gpio13", 69, NONE), // 53
    ("", 70, NONE),                                   // 54
    ("", 71, NONE),                                   // 55
    ("qup02 mdp_vsync2 - phase_flag23 qdss_gpio10", NONE, NONE), // 56
    (
        "qup02 mdp_vsync3 GP_PDM2 - phase_flag24 qdss_gpio11",
        107,
        34,
    ), // 57
    ("gcc_gp1", 1, NONE),                             // 58
    ("", 108, 35),                                    // 59
    ("audio_ref lpass_ext mi2s_2 - phase_flag25", 2, 37), // 60
    ("qup01 tgu_ch0 - phase_flag26 qdss_cti", 3, 38), // 61
    ("qup01 tgu_ch1 - phase_flag27 qdss_cti", 4, 39), // 62
    ("qup01 tgu_ch2 - phase_flag28 qdss_gpio", NONE, NONE), // 63
    ("qup01 tgu_ch3 - phase_flag29 qdss_gpio", 5, 40), // 64
    ("MSS_LTE - qdss_gpio0", NONE, NONE),             // 65
    ("MSS_LTE - qdss_gpio1", 6, 41),                  // 66
    ("btfm_slimbus mi2s_1 - phase_flag30", 7, 42),    // 67
    ("btfm_slimbus mi2s_1 GP_PDM0 - phase_flag31", 8, 43), // 68
    ("", 72, 44),                                     // 69
    ("", NONE, NONE),                                 // 70
    ("", NONE, NONE),                                 // 71
    ("mi2s_2", NONE, NONE),                           // 72
    ("mi2s_2", 9, NONE),                              // 73
    ("mi2s_2", NONE, NONE),                           // 74
    ("uim2_data", NONE, NONE),                        // 75
    ("uim2_clk", NONE, NONE),                         // 76
    ("uim2_reset", NONE, NONE),                       // 77
    ("uim2_present", 73, 45),                         // 78
    ("uim1_data", NONE, NONE),                        // 79
    ("uim1_clk", NONE, NONE),                         // 80
    ("uim1_reset", NONE, NONE),                       // 81
    ("uim1_present", 74, 36),                         // 82
    ("atest_usb1", 75, 47),                           // 83
    ("- atest_usb10", 76, 48),                        // 84
    ("sd_write - atest_usb11", 77, 49),               // 85
    (
        "btfm_slimbus mi2s_1 - qdss_cti atest_usb12 ddr_pxi0",
        NONE,
        NONE,
    ), // 86
    (
        "btfm_slimbus mi2s_1 adsp_ext - qdss_cti atest_usb13 ddr_pxi1",
        10,
        50,
    ), // 87
    (
        "mi2s_0 - qdss_gpio4 - atest_usb2 ddr_pxi2 tsense_pwm1 tsense_pwm2",
        11,
        51,
    ), // 88
    (
        "mi2s_0 AGERA_PLL - qdss_gpio5 - vsense_trigger atest_usb20 ddr_pxi3",
        12,
        NONE,
    ), // 89
    (
        "mi2s_0 JITTER_BIST - qdss_gpio6 - wlan1_adc0 atest_usb21 ddr_pxi0",
        13,
        NONE,
    ), // 90
    (
        "mi2s_0 - qdss_gpio7 - wlan2_adc0 atest_usb22 ddr_pxi1",
        14,
        52,
    ), // 91
    (
        "- qdss_gpio8 atest_tsens wlan1_adc1 atest_usb23 ddr_pxi2",
        15,
        NONE,
    ), // 92
    (
        "MCLK lpass_ext - qdss_gpio9 atest_tsens2 wlan2_adc1 ddr_pxi3",
        16,
        NONE,
    ), // 93
    ("", 78, 53),                                     // 94
    ("ldo_en - atest_char", 79, 54),                  // 95
    ("ldo_update - atest_char0", 80, 55),             // 96
    ("prng_rosc - atest_char1", 81, 56),              // 97
    ("- atest_char2", 82, 57),                        // 98
    ("- atest_char3", 83, 58),                        // 99
    ("", 84, 59),                                     // 100
    ("nav_gpio NAV_PPS NAV_PPS GPS_TX", NONE, NONE),  // 101
    ("nav_gpio NAV_PPS NAV_PPS GPS_TX", NONE, NONE),  // 102
    ("QLINK0_WMSS", NONE, NONE),                      // 103
    ("qlink0_request", 85, 60),                       // 104
    ("qlink0_enable", NONE, NONE),                    // 105
    ("QLINK1_WMSS", NONE, NONE),                      // 106
    ("qlink1_request GPS_TX", 86, 61),                // 107
    ("qlink1_enable GPS_TX", NONE, NONE),             // 108
    ("", NONE, NONE),                                 // 109
    ("", 87, NONE),                                   // 110
    ("", NONE, NONE),                                 // 111
    ("", 88, NONE),                                   // 112
    ("", NONE, NONE),                                 // 113
    ("", 89, NONE),                                   // 114
    ("", NONE, NONE),                                 // 115
    ("", 90, NONE),                                   // 116
    ("", NONE, NONE),                                 // 117
    ("- - pa_indicator dp_hot", 91, 62),              // 118
    ("", NONE, NONE),                                 // 119
    ("", NONE, NONE),                                 // 120
    ("", NONE, NONE),                                 // 121
    ("", 109, NONE),                                  // 122
    ("", 110, NONE),                                  // 123
    ("USB_PHY", 92, 63),                              // 124
    ("", 93, 64),                                     // 125
    ("", 94, 65),                                     // 126
    ("", NONE, NONE),                                 // 127
    ("", 17, 66),                                     // 128
    ("", 18, 67),                                     // 129
    ("", NONE, NONE),                                 // 130
    ("", 19, 69),                                     // 131
    ("", NONE, NONE),                                 // 132
    ("", 20, 70),                                     // 133
    ("", 21, 71),                                     // 134
    ("", NONE, NONE),                                 // 135
    ("", 22, 73),                                     // 136
    ("", 23, NONE),                                   // 137
    ("", 24, NONE),                                   // 138
    ("", 25, NONE),                                   // 139
    ("", 26, NONE),                                   // 140
    ("", NONE, NONE),                                 // 141
    ("", 27, 74),                                     // 142
    ("", NONE, NONE),                                 // 143
    ("", 28, NONE),                                   // 144
    ("", NONE, NONE),                                 // 145
    ("", NONE, NONE),                                 // 146
    ("", 29, NONE),                                   // 147
    ("", NONE, NONE),                                 // 148
    ("", NONE, NONE),                                 // 149
    ("", 30, 75),                                     // 150
    ("", NONE, NONE),                                 // 151
    ("", NONE, NONE),                                 // 152
    ("", 31, 76),                                     // 153
    ("", NONE, NONE),                                 // 154
    ("", 32, 77),                                     // 155
];

/// The chips whose pads this crate knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Soc {
    /// SM4350.
    Holi,
    /// SM8850, `qcom,canoe-tlmm`. Mainline calls it Kaanapali.
    Canoe,
}
/// The selector that Linux uses for "another processor owns this pad".
/// It is no mux value: bit 12 of GPIO_CFG goes to zero instead.
pub const EGPIO: u8 = 11;

/// A non-reserved pin. Dedicated SDC and UFS pads have separate APIs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    soc: Soc,
    number: u8,
}
impl Pin {
    /// A Holi pin. Check before any MMIO, including firmware reservations.
    pub const fn new(number: u8) -> Result<Self> {
        Self::on(Soc::Holi, number)
    }
    /// A pin of the given chip, checked like [`Self::new`].
    pub const fn on(soc: Soc, number: u8) -> Result<Self> {
        let (reserved, count) = match soc {
            Soc::Holi => (
                matches!(number, 13..=16 | 45 | 46 | 56 | 57),
                PINS.len() as u8,
            ),
            Soc::Canoe => (contains(&canoe::RESERVED, number), canoe::PINS.len() as u8),
        };
        if number >= count {
            return Err(Error::Invalid(Invalid::Pin(number)));
        }
        if reserved {
            return Err(Error::Unsupported(Unsupported::Reserved(number)));
        }
        Ok(Self { soc, number })
    }
    /// TLMM hardware pin number.
    pub const fn number(self) -> u8 {
        self.number
    }
    /// The chip that has this pin.
    pub const fn soc(self) -> Soc {
        self.soc
    }
    const fn functions(self) -> &'static str {
        match self.soc {
            Soc::Holi => PINS[self.number as usize].0,
            Soc::Canoe => canoe::PINS[self.number as usize].0,
        }
    }
    /// First supported function selector for an exact DT name. `"egpio"`
    /// gives [`EGPIO`] on the pads that have it.
    pub fn mux(self, function: &str) -> Result<u8> {
        if function == "gpio" {
            return Ok(0);
        }
        self.functions()
            .split_ascii_whitespace()
            .position(|f| f != "-" && f == function)
            .map(|i| {
                if function == "egpio" {
                    EGPIO
                } else {
                    i as u8 + 1
                }
            })
            .ok_or(Error::Unsupported(Unsupported::Function))
    }
    /// Word index and bit mask of the wake gate. Only Holi has separate
    /// words for it. On Canoe the gate is in the pad's interrupt register.
    pub const fn wake(self) -> Option<(usize, u32)> {
        let Soc::Holi = self.soc else {
            return None;
        };
        let bit = PINS[self.number as usize].1;
        if bit == NONE {
            None
        } else {
            Some(((bit / 16) as usize, 1 << (bit % 16)))
        }
    }
    /// Parent wake interrupt if routed through MPM.
    pub const fn mpm(self) -> Option<u8> {
        match self.soc {
            Soc::Holi => some(PINS[self.number as usize].2),
            Soc::Canoe => None,
        }
    }
    /// Input of the power domain controller (PDC), which delivers this
    /// pin's interrupt in place of the TLMM summary line, also in sleep.
    pub const fn pdc(self) -> Option<u8> {
        match self.soc {
            Soc::Holi => None,
            Soc::Canoe => some(canoe::PINS[self.number as usize].1),
        }
    }
    /// The pad's own page in the TLMM window, to lend to a virtual machine.
    /// linux: msm_gpio_get_pin_address.
    pub const fn page(self) -> core::ops::Range<usize> {
        let start = 0x10_0000 + self.number as usize * 0x1000;
        start..start + 0x1000
    }
}
const fn some(irq: u8) -> Option<u8> {
    if irq == NONE { None } else { Some(irq) }
}
const fn contains(list: &[u8], n: u8) -> bool {
    let mut i = 0;
    while i < list.len() {
        if list[i] == n {
            return true;
        }
        i += 1;
    }
    false
}
