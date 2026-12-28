//! An infrared receiver on an SPI data line. It sees only light over time
//! and measures it without knowing the transmitter's arithmetic.
#![forbid(unsafe_code)]
use spi_model::Target;

/// Light separated by less than this many microseconds is one mark.
const GAP_US: u64 = 60;

/// One received mark, in SPI bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mark {
    /// First lit bit.
    pub start: usize,
    /// Carrier periods.
    pub cycles: usize,
    /// Bits between the first two rising edges, zero for one cycle.
    pub period: usize,
    /// Lit bits in the first cycle.
    pub lit: usize,
}

/// Records every bit of each message.
#[derive(Default)]
pub struct Receiver {
    /// Data line level per clock of the last message.
    pub light: Vec<bool>,
    /// Finished messages.
    pub messages: usize,
}
impl Target for Receiver {
    fn select(&mut self) {
        self.light.clear();
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        self.light.extend((0..8).rev().map(|i| byte >> i & 1 != 0));
        0xff
    }
    fn deselect(&mut self) {
        self.messages += 1;
    }
}
impl Receiver {
    /// Whether the line was left high.
    pub fn lit(&self) -> bool {
        self.light.last() == Some(&true)
    }
    /// Demodulate the last message at the given bit rate.
    pub fn marks(&self, hz: u32) -> Vec<Mark> {
        let gap = (u64::from(hz) * GAP_US / 1_000_000) as usize;
        let mut marks: Vec<Mark> = Vec::new();
        let mut last = 0;
        let mut dark = true;
        for (i, &on) in self.light.iter().enumerate() {
            if on && dark {
                match marks.last_mut() {
                    Some(m) if i - last < gap => {
                        if m.cycles == 1 {
                            m.period = i - last;
                        }
                        m.cycles += 1;
                    }
                    _ => marks.push(Mark {
                        start: i,
                        cycles: 1,
                        period: 0,
                        lit: self.light[i..].iter().take_while(|v| **v).count(),
                    }),
                }
                last = i;
            }
            dark = !on;
        }
        marks
    }
}

/// An NEC frame for the given address and command, in microseconds.
pub fn nec(address: u8, command: u8) -> Vec<u32> {
    let word = u32::from_le_bytes([address, !address, command, !command]);
    let mut pattern = vec![9000, 4500];
    for i in 0..32 {
        pattern.extend([560, if word >> i & 1 != 0 { 1690 } else { 560 }]);
    }
    pattern.push(560);
    pattern
}

/// Decode an NEC frame from received marks.
pub fn decode(marks: &[Mark], hz: u32) -> Option<(u8, u8)> {
    let us = |bits: usize| bits as u64 * 1_000_000 / u64::from(hz);
    if marks.len() != 34 || us(marks[1].start - marks[0].start).abs_diff(13_500) > 30 {
        return None;
    }
    let mut word = 0u32;
    for (i, pair) in marks[1..].windows(2).enumerate() {
        match us(pair[1].start - pair[0].start) {
            1090..=1150 => {}
            2220..=2280 => word |= 1 << i,
            _ => return None,
        }
    }
    let [address, a, command, c] = word.to_le_bytes();
    (address == !a && command == !c).then_some((address, command))
}
