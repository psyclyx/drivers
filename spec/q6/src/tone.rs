//! Dual-tone multi-frequency (DTMF) keypad used by AFE and CVD.
const LOW: [u16; 4] = [697, 770, 852, 941];
const HIGH: [u16; 4] = [1209, 1336, 1477, 1633];
const KEYPAD: &[u8; 16] = b"123A456B789C*0#D";
/// DTMF frequencies in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tone {
    /// Low group.
    pub low: u16,
    /// High group.
    pub high: u16,
}

impl Tone {
    /// Return the ASCII keypad symbol of a standard tone pair.
    pub fn symbol(self) -> Option<u8> {
        let row = LOW.iter().position(|&v| v == self.low)?;
        let column = HIGH.iter().position(|&v| v == self.high)?;
        KEYPAD.get(row * 4 + column).copied()
    }
    /// Select the tone pair for an ASCII digit, *, # or A to D.
    pub fn for_symbol(key: u8) -> Option<Self> {
        let i = KEYPAD.iter().position(|&s| s == key)?;
        Some(Self {
            low: LOW[i / 4],
            high: HIGH[i % 4],
        })
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(17)]
fn keypad_identity() {
    let key: u8 = kani::any();
    if let Some(t) = Tone::for_symbol(key) {
        assert_eq!(t.symbol(), Some(key));
    }
}
