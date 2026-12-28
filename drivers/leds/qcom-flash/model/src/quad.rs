//! Four-channel MVFLASH target.
use hw::Kind;
use qcom_flash::quad::Led;
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};

/// led-controller@ee00 of PMH0101 on the OnePlus 15.
pub const PAGE: Peripheral = Peripheral::new(1, 0xee).unwrap();
const fn led(channels: u8) -> Led {
    Led {
        channels,
        torch_ma: 500,
        flash_ma: 2000,
        max_ms: 1280,
    }
}
/// The LEDs of that node.
pub const LEDS: [Option<Led>; 4] = [
    Some(led(0b1001)),
    Some(led(0b0110)),
    Some(led(0b1111)),
    None,
];

/// The converter.
pub struct Quad {
    /// Register file with fault injection.
    pub page: Page,
    /// Die temperature: 0 is cool, 1 and 2 are above the lowest first and
    /// second trips but below the normal ones.
    pub heat: u8,
    /// Writes to the settings of a channel that was on.
    pub unsafe_changes: u32,
}
impl Quad {
    /// Revision 0.1 with firmware trips and a light left on.
    pub fn new() -> Self {
        let mut page = Page::default();
        for (offset, value) in [
            (0, 1),
            (4, 0x18),
            (5, 7),
            (0x46, 0x80),
            (0x4e, 1),
            (0x78, 6),
            (0x7a, 5),
        ] {
            page[offset] = value;
        }
        Self {
            page,
            heat: 0,
            unsafe_changes: 0,
        }
    }
    /// Channels that are lit without a strobe pin.
    pub fn lit(&self) -> u8 {
        if self.page[0x46] & 0x80 == 0 {
            return 0;
        }
        (0..4)
            .filter(|&i| self.page[0x4a + i] & 4 == 0)
            .fold(0, |on, i| on | (self.page[0x4e] & (1 << i)))
    }
    /// Sum of the lit channels in microamperes.
    pub fn current_ua(&self) -> u32 {
        (0..4)
            .filter(|&i| self.lit() & (1 << i) != 0)
            .map(|i| {
                let step = if self.page[0x49] & (1 << i) != 0 {
                    5000
                } else {
                    12_500
                };
                step * (u32::from(self.page[0x42 + i] & 0x7f) + 1)
            })
            .sum()
    }
}
impl Default for Quad {
    fn default() -> Self {
        Self::new()
    }
}
impl Target for Quad {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let channel = match offset {
            0x3e..0x42 => offset - 0x3e,
            0x42..0x46 => offset - 0x42,
            0x4a..0x4e => offset - 0x4a,
            _ => 7,
        };
        if matches!(data, Data::Write(_)) && self.page[0x4e] >> channel & 1 != 0 {
            self.unsafe_changes += 1;
        }
        let first = self.heat >= 1 && self.page[0x7a] & 7 == 3;
        let second = self.heat >= 2 && self.page[0x78].trailing_zeros() >= 3;
        self.page[7] = self.page[7] & !0x30 | u8::from(first) << 5 | u8::from(second) << 4;
        self.page.transfer(offset, data)
    }
}
/// A bus with this converter.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Quad::new())
}
