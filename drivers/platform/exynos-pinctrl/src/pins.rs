//! Bank geometry, in hardware order, from the Zuma Pro tables in
//! pinctrl-gs.c. The bank number does not always follow its name.
//! A bank spans 32 bytes and one EINT word. Filter words pack four pins.
use crate::{Error, Invalid, Result};

/// One independently mapped 4 KiB controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Group {
    /// GPIO_ALIVE.
    Alive,
    /// GPIO_CUSTOM_ALIVE.
    CustomAlive,
    /// GPIO_FAR_ALIVE.
    FarAlive,
    /// GPIO_GSACORE0.
    Gsacore0,
    /// GPIO_GSACORE1.
    Gsacore1,
    /// GPIO_GSACORE2.
    Gsacore2,
    /// GPIO_GSACORE3.
    Gsacore3,
    /// GPIO_GSACTRL.
    Gsactrl,
    /// GPIO_HSI1.
    Hsi1,
    /// GPIO_HSI2.
    Hsi2,
    /// GPIO_HSI2UFS.
    Hsi2Ufs,
    /// GPIO_PERIC0.
    Peric0,
    /// GPIO_PERIC1.
    Peric1,
}

// (name, width, first filter word, first external wake number).
type Bank = (&'static str, u8, u8, Option<u8>);
impl Group {
    /// All Zuma Pro controllers, in DT alias order.
    pub const ALL: [Group; 13] = [
        Self::Alive,
        Self::CustomAlive,
        Self::FarAlive,
        Self::Gsacore0,
        Self::Gsacore1,
        Self::Gsacore2,
        Self::Gsacore3,
        Self::Gsactrl,
        Self::Hsi1,
        Self::Hsi2,
        Self::Hsi2Ufs,
        Self::Peric0,
        Self::Peric1,
    ];
    /// Resolve a controller resource.
    pub fn at(base: u64) -> Option<Self> {
        Self::ALL.into_iter().find(|g| g.base() == base)
    }
    /// Physical start, for identifying a mapped resource.
    pub const fn base(self) -> u64 {
        match self {
            Self::Alive => 0x154d_0000,
            Self::CustomAlive => 0x1506_0000,
            Self::FarAlive => 0x154e_0000,
            Self::Gsacore0 => 0x1628_0000,
            Self::Gsacore1 => 0x1629_0000,
            Self::Gsacore2 => 0x162a_0000,
            Self::Gsacore3 => 0x162b_0000,
            Self::Gsactrl => 0x1614_0000,
            Self::Hsi1 => 0x1204_0000,
            Self::Hsi2 => 0x1304_0000,
            Self::Hsi2Ufs => 0x1306_0000,
            Self::Peric0 => 0x1084_0000,
            Self::Peric1 => 0x10c4_0000,
        }
    }
    /// Non-AON groups have CON_PDN and PUD_PDN.
    pub const fn has_sleep(self) -> bool {
        !matches!(
            self,
            Self::Alive | Self::CustomAlive | Self::FarAlive | Self::Gsactrl
        )
    }
    const fn banks(self) -> &'static [Bank] {
        match self {
            Self::Alive => &[
                ("gpa0", 4, 0, Some(0)),
                ("gpa1", 6, 1, Some(4)),
                ("gpa2", 4, 3, Some(10)),
                ("gpa3", 4, 4, Some(14)),
                ("gpa4", 2, 5, Some(18)),
                ("gpa6", 6, 6, Some(20)),
                ("gpa7", 8, 8, Some(26)),
                ("gpa8", 4, 10, Some(34)),
                ("gpa9", 7, 11, Some(38)),
                ("gpa10", 5, 13, Some(45)),
                ("gpa11", 1, 15, None),
                ("gpa12", 2, 16, None),
            ],
            Self::CustomAlive => &[
                ("gpn0", 1, 0, Some(192)),
                ("gpn1", 1, 1, Some(193)),
                ("gpn2", 1, 2, Some(194)),
                ("gpn3", 1, 3, Some(195)),
                ("gpn4", 1, 4, Some(196)),
                ("gpn5", 1, 5, Some(197)),
                ("gpn6", 1, 6, Some(198)),
                ("gpn7", 1, 7, Some(199)),
                ("gpn8", 1, 8, Some(200)),
                ("gpn9", 1, 9, Some(201)),
            ],
            Self::FarAlive => &[("gpa5", 8, 0, Some(50))],
            Self::Gsacore0 => &[("gps0", 2, 0, None)],
            Self::Gsacore1 => &[("gps1", 4, 0, None)],
            Self::Gsacore2 => &[("gps2", 4, 0, None)],
            Self::Gsacore3 => &[("gps3", 3, 0, None)],
            Self::Gsactrl => &[("gps4", 4, 0, Some(255))],
            Self::Hsi1 => &[
                ("gph0", 4, 0, None),
                ("gph1", 8, 1, None),
                ("gph2", 4, 3, None),
            ],
            Self::Hsi2 => &[("gph3", 6, 0, None), ("gph4", 7, 2, None)],
            Self::Hsi2Ufs => &[("gph5", 2, 0, None)],
            Self::Peric0 => &[
                ("gpp0", 5, 0, None),
                ("gpp1", 4, 2, None),
                ("gpp2", 4, 3, None),
                ("gpp3", 2, 4, None),
                ("gpp4", 4, 5, None),
                ("gpp5", 2, 6, None),
                ("gpp6", 4, 7, None),
                ("gpp7", 2, 8, None),
                ("gpp8", 4, 9, None),
                ("gpp9", 2, 10, None),
                ("gpp10", 4, 11, None),
                ("gpp11", 2, 12, None),
                ("gpp12", 4, 13, None),
                ("gpp13", 2, 14, None),
                ("gpp14", 2, 15, None),
                ("gpp15", 2, 16, None),
                ("gpp17", 2, 17, None),
                ("gpp16", 4, 18, None),
            ],
            Self::Peric1 => &[
                ("gpp19", 8, 0, None),
                ("gpp20", 4, 2, None),
                ("gpp21", 8, 3, None),
                ("gpp24", 4, 5, None),
                ("gpp22", 4, 6, None),
                ("gpp23", 4, 7, None),
            ],
        }
    }
    /// Number of GPIO banks on this controller.
    pub const fn bank_count(self) -> u8 {
        self.banks().len() as u8
    }
    /// Validate hardware bank and bit coordinates.
    pub fn pin(self, bank: u8, bit: u8) -> Result<Pin> {
        if self
            .banks()
            .get(usize::from(bank))
            .is_some_and(|b| bit < b.1)
        {
            Ok(Pin {
                group: self,
                bank,
                bit,
            })
        } else {
            Err(Error::Invalid(Invalid::Pin))
        }
    }
    /// Resolve an OF bank name such as `gpp1`.
    pub fn named(self, name: &str, bit: u8) -> Result<Pin> {
        let idx = self
            .banks()
            .iter()
            .position(|b| b.0 == name)
            .ok_or(Error::Invalid(Invalid::Pin))?;
        self.pin(idx as u8, bit)
    }
}
/// Validated address, local to one controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    group: Group,
    bank: u8,
    bit: u8,
}
impl Pin {
    /// Owning register window.
    pub const fn group(self) -> Group {
        self.group
    }
    /// Zero-based hardware bank.
    pub const fn bank(self) -> u8 {
        self.bank
    }
    /// Bit number in DAT.
    pub const fn bit(self) -> u8 {
        self.bit
    }
    /// Pins implemented by this bank.
    pub const fn bank_width(self) -> u8 {
        self.group.banks()[self.bank as usize].1
    }
    /// OF bank name.
    pub const fn name(self) -> &'static str {
        self.group.banks()[self.bank as usize].0
    }
    /// External wake number. Custom lines start at 192, outside the
    /// normal PMU bitmap. GSACtrl's 0xff sentinel has no wake number.
    pub const fn wake(self) -> Option<u8> {
        match self.group.banks()[self.bank as usize].3 {
            None | Some(255) => None,
            Some(n) => Some(n + self.bit),
        }
    }
    /// Whether the bank uses the wake EINT filter-select bit.
    pub const fn wake_bank(self) -> bool {
        self.group.banks()[self.bank as usize].3.is_some()
    }
    /// EFLTCON word and byte index.
    pub const fn filter(self) -> (usize, u8) {
        let first = self.group.banks()[self.bank as usize].2;
        ((first + self.bit / 4) as usize, self.bit % 4)
    }
    pub(crate) fn check(self, owner: Group) -> Result<()> {
        if self.group == owner {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::Group))
        }
    }
}
