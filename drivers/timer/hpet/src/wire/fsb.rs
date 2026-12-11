//! The Timer FSB Interrupt Route register (HPET 1.0a §2.3.9.3): a 64-bit
//! word whose low dword is the message value and high dword the message
//! address, so a timer interrupt is delivered as an MSI write.
//!
//! Linux `hpet_msi_write()` stores `msg->data` at `HPET_Tn_ROUTE(n)` and
//! `msg->address_lo` at `HPET_Tn_ROUTE(n) + 4`; the address's high half
//! is always zero for the 0xFEE... LAPIC window.

/// An FSB (MSI) route: where the timer's interrupt message is written and
/// what it carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FsbRoute {
    /// `Tn_FSB_INT_ADDR`: the message address (`msi_msg.address_lo`).
    pub address: u32,
    /// `Tn_FSB_INT_VAL`: the message data (`msi_msg.data`).
    pub data: u32,
}

impl FsbRoute {
    /// The 64-bit register value: address high, data low.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> u64 {
        (self.address as u64) << 32 | self.data as u64
    }
    /// From the 64-bit register value.
    #[inline]
    #[must_use]
    pub const fn decode(word: u64) -> Self {
        Self {
            address: (word >> 32) as u32,
            data: word as u32,
        }
    }
    /// The two dwords in the order `hpet_msi_write()` writes them:
    /// `(HPET_Tn_ROUTE, HPET_Tn_ROUTE + 4)`.
    #[inline]
    #[must_use]
    pub const fn dwords(&self) -> (u32, u32) {
        (self.data, self.address)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn roundtrip(address: u32, data: u32) {
            let r = FsbRoute { address, data };
            prop_assert_eq!(FsbRoute::decode(r.encode()), r);
            prop_assert_eq!(r.dwords(), (data, address));
            prop_assert_eq!(r.encode() as u32, data);
            prop_assert_eq!((r.encode() >> 32) as u32, address);
        }
    }
}
