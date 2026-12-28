//! Pins, routes and triggers.
/// First shared interrupt of the GIC.
pub(crate) const SPI_BASE: u32 = 32;

/// Pins and the GIC interrupts behind them. linux: struct pdc_pin_region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// First pin.
    pub pin: u8,
    /// Its shared peripheral interrupt, from 0.
    pub spi: u16,
    /// Number of pins.
    pub count: u8,
}
const fn r(pin: u8, spi: u16, count: u8) -> Range {
    Range { pin, spi, count }
}
/// `qcom,pdc-ranges` of `interrupt-controller@b220000`.
pub(crate) const SM8850: &[Range] = &[
    r(0, 745, 38),
    r(40, 785, 11),
    r(51, 527, 4),
    r(58, 534, 2),
    r(61, 537, 20),
    r(84, 559, 14),
    r(98, 609, 32),
    r(130, 717, 12),
    r(142, 251, 5),
    r(147, 796, 16),
    r(163, 783, 2),
    r(165, 531, 2),
    r(167, 536, 1),
    r(168, 557, 2),
    r(170, 415, 1),
    r(171, 438, 1),
    r(172, 579, 1),
    r(173, 703, 1),
    r(174, 708, 1),
    r(175, 714, 1),
    r(176, 68, 1),
    r(177, 86, 1),
    r(178, 96, 1),
    r(179, 249, 1),
];

/// A pin with an interrupt of its own. From
/// [`Config::pin`](crate::Config::pin).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub(crate) index: u8,
    pub(crate) spi: u16,
}
impl Pin {
    /// Input of the PDC.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.index
    }
    /// INTID at the GIC. linux: pin_to_hwirq.
    #[must_use]
    pub const fn intid(self) -> u32 {
        SPI_BASE + self.spi as u32
    }
    /// Word and mask in the SPI configuration.
    pub(crate) const fn spi_bit(self) -> (usize, u32) {
        (self.spi as usize / 32, 1 << (self.spi % 32))
    }
    /// Word and mask in the old enable registers.
    pub(crate) const fn enable_bit(self) -> (usize, u32) {
        (self.index as usize / 32, 1 << (self.index % 32))
    }
}
/// The pin in a set of ranges.
pub(crate) fn find(ranges: &[Range], index: u8) -> Option<Pin> {
    ranges.iter().find_map(|r| {
        let i = index.checked_sub(r.pin)?;
        let spi = r.spi.checked_add(u16::from(i))?;
        (i < r.count).then_some(Pin { index, spi })
    })
}

/// What the GIC has to expect. The PDC inverts low and falling signals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parent {
    /// Level, active high.
    Level,
    /// Rising edge.
    Edge,
}
/// Trigger of a pin. linux: enum pdc_irq_config_bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trigger {
    /// Level, active low.
    Low = 0b000,
    /// Falling edge.
    Falling = 0b010,
    /// Level, active high.
    High = 0b100,
    /// Rising edge.
    Rising = 0b110,
    /// Both edges.
    Both = 0b111,
}
impl Trigger {
    /// Trigger of the interrupt behind the PDC.
    #[must_use]
    pub const fn parent(self) -> Parent {
        match self {
            Self::Low | Self::High => Parent::Level,
            Self::Falling | Self::Rising | Self::Both => Parent::Edge,
        }
    }
}
