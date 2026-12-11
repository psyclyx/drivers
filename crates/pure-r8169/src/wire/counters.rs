//! The tally counter block the chip DMAs on `CounterDump` (`struct
//! rtl8169_counters`), read through [`pure_hw::ByteSource`] so the same
//! accessors run over a `DmaBuffer` and a `&[u8]`.

use pure_hw::ByteSource;

/// Size of the block: 64 bytes on 8169/8168, 192 with the fields "new since
/// RTL8125".
pub const COUNTERS_SIZE: usize = 192;
/// Alignment the counter buffer needs: the command bits live in the low
/// nibble of `CounterAddrLow`, and the vendor driver allocates 64-byte aligned.
pub const COUNTERS_ALIGN: u64 = 64;

/// The decoded counters. Fields after `tx_underrun` are only written by
/// RTL8125 and later (`rtl8169_get_eth_mac_stats()` reads them only when
/// `rtl_is_8125()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct Counters {
    pub tx_packets: u64,
    pub rx_packets: u64,
    pub tx_errors: u64,
    pub rx_errors: u32,
    pub rx_missed: u16,
    pub align_errors: u16,
    pub tx_one_collision: u32,
    pub tx_multi_collision: u32,
    pub rx_unicast: u64,
    pub rx_broadcast: u64,
    pub rx_multicast: u32,
    pub tx_aborted: u16,
    pub tx_underrun: u16,
    // new since RTL8125
    pub tx_octets: u64,
    pub rx_octets: u64,
    pub rx_multicast64: u64,
    pub tx_unicast64: u64,
    pub tx_broadcast64: u64,
    pub tx_multicast64: u64,
    pub tx_pause_on: u32,
    pub tx_pause_off: u32,
    pub tx_pause_all: u32,
    pub tx_deferred: u32,
    pub tx_late_collision: u32,
    pub tx_all_collision: u32,
    pub tx_aborted32: u32,
    pub align_errors32: u32,
    pub rx_frame_too_long: u32,
    pub rx_runt: u32,
    pub rx_pause_on: u32,
    pub rx_pause_off: u32,
    pub rx_pause_all: u32,
    pub rx_unknown_opcode: u32,
    pub rx_mac_error: u32,
    pub tx_underrun32: u32,
    pub rx_mac_missed: u32,
    pub rx_tcam_dropped: u32,
    pub tdu: u32,
    pub rdu: u32,
}

impl Counters {
    /// Decode from a block of at least [`COUNTERS_SIZE`] bytes.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            tx_packets: b.u64_at(0),
            rx_packets: b.u64_at(8),
            tx_errors: b.u64_at(16),
            rx_errors: b.u32_at(24),
            rx_missed: b.u16_at(28),
            align_errors: b.u16_at(30),
            tx_one_collision: b.u32_at(32),
            tx_multi_collision: b.u32_at(36),
            rx_unicast: b.u64_at(40),
            rx_broadcast: b.u64_at(48),
            rx_multicast: b.u32_at(56),
            tx_aborted: b.u16_at(60),
            tx_underrun: b.u16_at(62),
            tx_octets: b.u64_at(64),
            rx_octets: b.u64_at(72),
            rx_multicast64: b.u64_at(80),
            tx_unicast64: b.u64_at(88),
            tx_broadcast64: b.u64_at(96),
            tx_multicast64: b.u64_at(104),
            tx_pause_on: b.u32_at(112),
            tx_pause_off: b.u32_at(116),
            tx_pause_all: b.u32_at(120),
            tx_deferred: b.u32_at(124),
            tx_late_collision: b.u32_at(128),
            tx_all_collision: b.u32_at(132),
            tx_aborted32: b.u32_at(136),
            align_errors32: b.u32_at(140),
            rx_frame_too_long: b.u32_at(144),
            rx_runt: b.u32_at(148),
            rx_pause_on: b.u32_at(152),
            rx_pause_off: b.u32_at(156),
            rx_pause_all: b.u32_at(160),
            rx_unknown_opcode: b.u32_at(164),
            rx_mac_error: b.u32_at(168),
            tx_underrun32: b.u32_at(172),
            rx_mac_missed: b.u32_at(176),
            rx_tcam_dropped: b.u32_at(180),
            tdu: b.u32_at(184),
            rdu: b.u32_at(188),
        }
    }

    /// Encode into a block (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; COUNTERS_SIZE] {
        let mut b = [0u8; COUNTERS_SIZE];
        let mut p64 = |off: usize, v: u64| b[off..off + 8].copy_from_slice(&v.to_le_bytes());
        p64(0, self.tx_packets);
        p64(8, self.rx_packets);
        p64(16, self.tx_errors);
        p64(40, self.rx_unicast);
        p64(48, self.rx_broadcast);
        p64(64, self.tx_octets);
        p64(72, self.rx_octets);
        p64(80, self.rx_multicast64);
        p64(88, self.tx_unicast64);
        p64(96, self.tx_broadcast64);
        p64(104, self.tx_multicast64);
        let mut p32 = |off: usize, v: u32| b[off..off + 4].copy_from_slice(&v.to_le_bytes());
        p32(24, self.rx_errors);
        p32(32, self.tx_one_collision);
        p32(36, self.tx_multi_collision);
        p32(56, self.rx_multicast);
        for (i, v) in [
            self.tx_pause_on,
            self.tx_pause_off,
            self.tx_pause_all,
            self.tx_deferred,
            self.tx_late_collision,
            self.tx_all_collision,
            self.tx_aborted32,
            self.align_errors32,
            self.rx_frame_too_long,
            self.rx_runt,
            self.rx_pause_on,
            self.rx_pause_off,
            self.rx_pause_all,
            self.rx_unknown_opcode,
            self.rx_mac_error,
            self.tx_underrun32,
            self.rx_mac_missed,
            self.rx_tcam_dropped,
            self.tdu,
            self.rdu,
        ]
        .into_iter()
        .enumerate()
        {
            p32(112 + i * 4, v);
        }
        let mut p16 = |off: usize, v: u16| b[off..off + 2].copy_from_slice(&v.to_le_bytes());
        p16(28, self.rx_missed);
        p16(30, self.align_errors);
        p16(60, self.tx_aborted);
        p16(62, self.tx_underrun);
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn roundtrip(tx_packets: u64, rx_errors: u32, rx_missed: u16, tx_underrun: u16, rdu: u32, tx_octets: u64) {
            let c = Counters { tx_packets, rx_errors, rx_missed, tx_underrun, tx_octets, rdu, ..Counters::default() };
            let b = c.encode();
            prop_assert_eq!(Counters::decode(&b), c);
            let s: &[u8] = &b;
            prop_assert_eq!(Counters::decode(s), c);
        }
    }
}
