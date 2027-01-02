//! What the device's memory says about the device (`mvm/nvm.c`,
//! `iwl-nvm-parse.c`, the 8000 family's `IWL_NVM_EXT` layout): its
//! address, antennas, bands and channels.
//!
//! The firmware reads the memory out section by section, 2 KiB at a time
//! ([`access`], [`Chunk`]). [`Nvm::feed`] takes the pieces in any order and
//! keeps the few words that say something; no section is stored.

use super::cmd::{Writer, half, word};

/// `NVM_MAX_NUM_SECTIONS`.
pub const SECTIONS: u16 = 14;
/// `IWL_NVM_DEFAULT_CHUNK_SIZE`.
pub const CHUNK: u16 = 2 * 1024;
/// `READ_NVM_CHUNK_NOT_VALID_ADDRESS`.
pub const NOT_VALID_ADDRESS: u16 = 1;

/// `NVM_SECTION_TYPE_SW`.
const SW: u16 = 1;
/// `NVM_SECTION_TYPE_REGULATORY`.
const REGULATORY: u16 = 3;
/// `nvm_hw_section_num` of the 8000 family.
const HW: u16 = 10;
/// `NVM_SECTION_TYPE_MAC_OVERRIDE`.
const MAC_OVERRIDE: u16 = 11;
/// `NVM_SECTION_TYPE_PHY_SKU`.
const PHY_SKU: u16 = 12;

/// `iwl_ext_nvm_channels[]`: the channels the flags at the start of the
/// regulatory section are for.
pub const CHANNELS: [u8; 51] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, // 2.4 GHz
    36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 76, 80, 84, 88, 92, 96, // 5 GHz
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, //
    149, 153, 157, 161, 165, 169, 173, 177, 181,
];

/// `NVM_LAR_OFFSET` and `NVM_LAR_OFFSET_OLD` (versions before 0xE39), in
/// words.
const LAR: (usize, usize) = (0x507, 0x4C7);
/// `NVM_LAR_ENABLED`.
const LAR_ENABLED: u16 = 0x7;

/// One channel's flags (`enum iwl_nvm_channel_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ChannelFlags(pub u16);

impl ChannelFlags {
    /// `NVM_CHANNEL_VALID`.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.0 & 1 != 0
    }
    /// Only listen here: no `NVM_CHANNEL_IBSS` or no `NVM_CHANNEL_ACTIVE`
    /// (`iwl_get_channel_flags()`: `IEEE80211_CHAN_NO_IR`).
    #[must_use]
    pub const fn passive(self) -> bool {
        self.0 & (1 << 1) == 0 || self.0 & (1 << 3) == 0
    }
    /// `NVM_CHANNEL_RADAR`.
    #[must_use]
    pub const fn radar(self) -> bool {
        self.0 & (1 << 4) != 0
    }
}

/// `struct iwl_nvm_access_cmd`: read [`CHUNK`] bytes of `section` at
/// `offset`.
#[must_use]
pub fn access(section: u16, offset: u16) -> [u8; 8] {
    Writer::default()
        .u8(0)
        .u8(0)
        .u16(section)
        .u16(offset)
        .u16(CHUNK)
        .done()
}

/// The answer's head (`struct iwl_nvm_access_resp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chunk {
    /// Where the bytes are from.
    pub offset: u16,
    /// How many there are.
    pub length: u16,
    /// 0, or why there are none.
    pub status: u16,
}

impl Chunk {
    /// Where the bytes start.
    pub const DATA: usize = 8;

    /// Decode.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        Some(Self {
            offset: half(b, 0)?,
            length: half(b, 2)?,
            status: half(b, 6)?,
        })
    }
}

/// The device's own description (`struct iwl_nvm_data`), as far as read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    seen: u16,
    version: [u8; 4],
    addresses: [u8; 4],
    lar: [u8; 2],
    lar_old: [u8; 2],
    radio: [u8; 4],
    sku: [u8; 4],
    channels: [u8; 2 * CHANNELS.len()],
    address: [u8; 6],
}

impl Default for Nvm {
    fn default() -> Self {
        Self::new()
    }
}

/// Copy the part of `want` bytes at `at` that `data` (from `offset` of the
/// section) has.
fn pick(offset: usize, data: &[u8], at: usize, want: &mut [u8]) {
    for (i, w) in want.iter_mut().enumerate() {
        if let Some(b) = (at + i).checked_sub(offset).and_then(|k| data.get(k)) {
            *w = *b;
        }
    }
}

impl Nvm {
    /// Nothing read yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            seen: 0,
            version: [0; 4],
            addresses: [0; 4],
            lar: [0; 2],
            lar_old: [0; 2],
            radio: [0; 4],
            sku: [0; 4],
            channels: [0; 2 * CHANNELS.len()],
            address: [0xff; 6],
        }
    }

    /// Take `data` of `section`, which starts `offset` bytes into it.
    pub fn feed(&mut self, section: u16, offset: u16, data: &[u8]) {
        let o = usize::from(offset);
        if section < 16 {
            self.seen |= 1 << section;
        }
        match section {
            SW => {
                pick(o, data, 0, &mut self.version);
                pick(o, data, 6, &mut self.addresses);
            }
            REGULATORY => {
                pick(o, data, 0, &mut self.channels);
                pick(o, data, 2 * LAR.0, &mut self.lar);
                pick(o, data, 2 * LAR.1, &mut self.lar_old);
            }
            MAC_OVERRIDE => pick(o, data, 2, &mut self.address),
            PHY_SKU => {
                pick(o, data, 0, &mut self.radio);
                pick(o, data, 4, &mut self.sku);
            }
            _ => {}
        }
    }

    /// The first section that must be there and is not, by its name in
    /// Linux (`iwl_parse_nvm_sections()`).
    #[must_use]
    pub fn missing(&self) -> Option<&'static str> {
        let has = |s: u16| self.seen & (1 << s) != 0;
        if !has(SW) {
            Some("SW")
        } else if !has(REGULATORY) {
            Some("REGULATORY")
        } else if !has(HW) && !has(MAC_OVERRIDE) {
            Some("HW/MAC_OVERRIDE")
        } else if !has(PHY_SKU) {
            Some("PHY_SKU")
        } else {
            None
        }
    }

    /// `nvm_version`.
    #[must_use]
    pub fn version(&self) -> u32 {
        u32::from_le_bytes(self.version)
    }
    /// `n_hw_addrs`.
    #[must_use]
    pub fn addresses(&self) -> u8 {
        self.addresses[0] & 0xf
    }
    /// The firmware rules over the channels (`lar_enabled`).
    #[must_use]
    pub fn lar(&self) -> bool {
        let w = if self.version() < 0xE39 {
            self.lar_old
        } else {
            self.lar
        };
        u16::from_le_bytes(w) & LAR_ENABLED != 0
    }
    /// `valid_tx_ant` and `valid_rx_ant` (0: says nothing).
    #[must_use]
    pub fn antennas(&self) -> (u8, u8) {
        let r = u32::from_le_bytes(self.radio);
        (((r >> 24) & 0xf) as u8, ((r >> 28) & 0xf) as u8)
    }
    /// The radio's type, step and dash.
    #[must_use]
    pub fn radio(&self) -> (u16, u8, u8) {
        let r = u32::from_le_bytes(self.radio);
        (
            ((r >> 12) & 0xfff) as u16,
            ((r >> 8) & 0xf) as u8,
            ((r >> 4) & 0xf) as u8,
        )
    }
    fn sku(&self, bit: u32) -> bool {
        u32::from_le_bytes(self.sku) & (1 << bit) != 0
    }
    /// `sku_cap_band_24ghz_enable`.
    #[must_use]
    pub fn band_2(&self) -> bool {
        self.sku(0)
    }
    /// `sku_cap_band_52ghz_enable`.
    #[must_use]
    pub fn band_5(&self) -> bool {
        self.sku(1)
    }
    /// `sku_cap_11n_enable`.
    #[must_use]
    pub fn ht(&self) -> bool {
        self.sku(2)
    }
    /// `sku_cap_mimo_disabled`.
    #[must_use]
    pub fn one_stream(&self) -> bool {
        self.sku(5)
    }

    /// The channels of the bands the device has, with their flags.
    pub fn channels(&self) -> impl Iterator<Item = (u8, ChannelFlags)> + '_ {
        CHANNELS
            .iter()
            .zip(self.channels.as_chunks::<2>().0)
            .map(|(c, f)| (*c, ChannelFlags(u16::from_le_bytes([f[0], f[1]]))))
            .filter(|(c, f)| {
                f.valid()
                    && if *c <= 14 {
                        self.band_2()
                    } else {
                        self.band_5()
                    }
            })
    }

    /// The device's address (`iwl_set_hw_address_family_8000()`): the one
    /// written over it at manufacture, or the one fused into the device,
    /// whose registers hold `fuses` (`WFMP_MAC_ADDR_0`, `_1`). `None` when
    /// neither is an address.
    #[must_use]
    pub fn address(&self, fuses: [u32; 2]) -> Option<[u8; 6]> {
        // "a reserved mac address by intel": not overridden.
        const RESERVED: [u8; 6] = [0x02, 0xcc, 0xaa, 0xff, 0xee, 0x00];
        let good = |a: &[u8; 6]| a[0] & 1 == 0 && *a != [0; 6];
        if self.seen & (1 << MAC_OVERRIDE) != 0 && good(&self.address) && self.address != RESERVED {
            return Some(self.address);
        }
        // iwl_flip_hw_address()
        let (a, b) = (fuses[0].to_le_bytes(), fuses[1].to_le_bytes());
        let fused = [a[3], a[2], a[1], a[0], b[1], b[0]];
        good(&fused).then_some(fused)
    }
}

/// `WFMP_MAC_ADDR_0`, `WFMP_MAC_ADDR_1`: the fused address
/// ([`Controller::read_periphery`](crate::Controller::read_periphery)).
pub const WFMP_MAC_ADDR: [u32; 2] = [0x00a0_3080, 0x00a0_3084];

/// The flags of channel `n` in an answer to
/// [`mcc_update`](super::cmd::mcc_update), whose channel words (one per
/// entry of [`CHANNELS`]) start at [`Mcc::CHANNELS`](super::cmd::Mcc::CHANNELS)
/// (`iwl_parse_nvm_mcc_info()`).
#[must_use]
pub fn mcc_flags(answer: &[u8], index: usize) -> Option<ChannelFlags> {
    let w = word(answer, super::cmd::Mcc::CHANNELS + 4 * index)?;
    Some(ChannelFlags(w as u16))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    /// The sections of a made-up device.
    fn sections() -> Vec<(u16, Vec<u8>)> {
        let mut sw = vec![0u8; 64];
        sw[..4].copy_from_slice(&0x0a1du32.to_le_bytes());
        sw[6] = 2;
        let mut reg = vec![0u8; 0xb00];
        for i in 0..51 {
            let f: u16 = if i == 13 { 0 } else { 0xf0f };
            reg[2 * i..2 * i + 2].copy_from_slice(&f.to_le_bytes());
        }
        reg[2 * LAR.1] = 7;
        let mut sku = vec![0u8; 16];
        sku[..4].copy_from_slice(&0x3310_2140u32.to_le_bytes());
        sku[4] = 0x0f;
        vec![
            (SW, sw),
            (REGULATORY, reg),
            (HW, vec![0; 16]),
            (MAC_OVERRIDE, vec![0, 0, 2, 1, 2, 3, 4, 5]),
            (PHY_SKU, sku),
        ]
    }

    #[test]
    fn the_words_are_found() {
        let mut n = Nvm::new();
        assert_eq!(n.missing(), Some("SW"));
        for (s, d) in sections() {
            n.feed(s, 0, &d);
        }
        assert_eq!(n.missing(), None);
        assert_eq!(n.antennas(), (3, 3));
        assert!(n.band_2() && n.band_5() && n.ht() && !n.one_stream());
        assert!(n.lar());
        assert_eq!(n.addresses(), 2);
        assert_eq!(n.channels().count(), 50);
        assert!(n.channels().all(|(c, f)| c != 14 && !f.passive()));
        assert_eq!(n.address([0, 0]), Some([2, 1, 2, 3, 4, 5]));
    }

    #[test]
    fn the_fused_address_is_used_when_none_is_written() {
        let mut n = Nvm::new();
        let fuses = [0x0201_0304, 0x0000_0506];
        assert_eq!(n.address(fuses), Some([2, 1, 3, 4, 5, 6]));
        n.feed(MAC_OVERRIDE, 0, &[0, 0, 0x02, 0xcc, 0xaa, 0xff, 0xee, 0]);
        assert_eq!(n.address(fuses), Some([2, 1, 3, 4, 5, 6]));
        assert_eq!(n.address([0, 0]), None);
    }

    proptest! {
        /// However the firmware cuts a section, the same words come out.
        #[test]
        fn any_cut_reads_the_same(cut in 1usize..300) {
            let (mut whole, mut cuts) = (Nvm::new(), Nvm::new());
            for (s, d) in sections() {
                whole.feed(s, 0, &d);
                for (i, c) in d.chunks(cut).enumerate() {
                    cuts.feed(s, (i * cut) as u16, c);
                }
            }
            prop_assert_eq!(whole, cuts);
        }
    }
}
