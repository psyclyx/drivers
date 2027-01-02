//! F01: the device itself (`rmi_f01.c`).

/// Bytes of the queries that every pad has (`RMI_F01_BASIC_QUERY_LEN`).
pub const BASIC_QUERIES: usize = 21;
/// Where the product information starts in the queries.
pub const PRODUCT_INFO: u16 = 17;

/// Control 0: the power mode (`RMI_F01_CTRL0_SLEEP_MODE_MASK`).
pub const SLEEP_MODE: u8 = 0x03;
/// The mode that suspend asks for (`RMI_SLEEP_MODE_SENSOR_SLEEP`).
pub const SENSOR_SLEEP: u8 = 0x01;
/// Control 0: never sleep (`RMI_F01_CTRL0_NOSLEEP_BIT`).
pub const NO_SLEEP: u8 = 1 << 2;
/// Control 0: the host has configured the pad
/// (`RMI_F01_CTRL0_CONFIGURED_BIT`). A restart clears it.
pub const CONFIGURED: u8 = 1 << 7;

/// The device status (data 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status(pub u8);

impl Status {
    /// The pad has lost its configuration: it has restarted.
    #[must_use]
    pub const fn unconfigured(self) -> bool {
        self.0 & 0x80 != 0
    }
    /// Only its bootloader runs.
    #[must_use]
    pub const fn bootloader(self) -> bool {
        self.0 & 0x40 != 0
    }
}

/// What the basic queries say (`struct f01_basic_properties`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Properties {
    /// 1 is Synaptics.
    pub manufacturer: u8,
    /// The product's name in ASCII, padded with zeros.
    pub product: [u8; 10],
    /// Query 1: what else there is.
    pub features: u8,
}

impl Properties {
    /// Decode them.
    #[must_use]
    pub fn decode(b: &[u8; BASIC_QUERIES]) -> Self {
        let mut product = [0; 10];
        product.copy_from_slice(&b[11..21]);
        Self {
            manufacturer: b[0],
            product,
            features: b[1],
        }
    }
    /// The product's name up to what does not belong to it.
    #[must_use]
    pub fn name(&self) -> &str {
        let end = self
            .product
            .iter()
            .position(|b| !b.is_ascii_graphic())
            .unwrap_or(self.product.len());
        core::str::from_utf8(&self.product[..end]).unwrap_or("")
    }
    /// There is a register for the doze interval and one for the wake-up
    /// threshold (`RMI_F01_QRY1_HAS_ADJ_DOZE`).
    #[must_use]
    pub const fn doze(&self) -> bool {
        self.features & (1 << 5) != 0
    }
    /// There is a register for when dozing starts
    /// (`RMI_F01_QRY1_HAS_ADJ_DOZE_HOFF`).
    #[must_use]
    pub const fn holdoff(&self) -> bool {
        self.features & (1 << 6) != 0
    }
    /// `RMI_F01_QRY1_HAS_LTS`: one control register between those.
    #[must_use]
    pub const fn lts(&self) -> bool {
        self.features & (1 << 2) != 0
    }
    /// `RMI_F01_QRY1_HAS_SENSOR_ID`: one query after the basic ones.
    #[must_use]
    pub const fn sensor_id(&self) -> bool {
        self.features & (1 << 3) != 0
    }
    /// `RMI_F01_QRY1_HAS_QUERY42`: and then one about more queries.
    #[must_use]
    pub const fn query42(&self) -> bool {
        self.features & (1 << 7) != 0
    }
    /// Where the doze registers are, as offsets from the first control, for
    /// a pad with `irq_bytes` bytes of interrupt mask: the interval (the
    /// threshold follows it) and the hold-off.
    #[must_use]
    pub fn doze_offsets(&self, irq_bytes: usize) -> (Option<u16>, Option<u16>) {
        let at = 1 + irq_bytes as u16;
        let after = at + if self.doze() { 2 } else { 0 } + u16::from(self.lts());
        (self.doze().then_some(at), self.holdoff().then_some(after))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_doze_registers_follow_the_interrupt_mask() {
        let mut b = [0; BASIC_QUERIES];
        b[..2].copy_from_slice(&[1, 0b0110_0100]);
        b[11..19].copy_from_slice(b"TM0000-1");
        let p = Properties::decode(&b);
        assert_eq!(p.name(), "TM0000-1");
        assert_eq!(p.doze_offsets(1), (Some(2), Some(5)));
        b[1] = 1 << 6;
        assert_eq!(Properties::decode(&b).doze_offsets(2), (None, Some(3)));
        b[1] = 0;
        assert_eq!(Properties::decode(&b).doze_offsets(2), (None, None));
    }
}
