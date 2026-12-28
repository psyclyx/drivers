//! Message framing and record layouts, all little-endian. Qualcomm
//! `qti_pmic_glink.c`, Linux `include/linux/soc/qcom/pmic_glink.h`.

/// Owner, type and opcode.
pub const HEADER: usize = 12;
/// Largest message on the PMIC_RTR channel, a UCSI 2.x read response.
pub const MAX_MESSAGE: usize = HEADER + ucsi::wire::SIZE_V2 + 4;
/// Log payload of one request on the PMIC_LOGS channel.
pub const LOG: usize = 8192;
/// Largest message on the PMIC_LOGS channel.
pub const MAX_LOG_MESSAGE: usize = HEADER + LOG;

/// Service numbers.
pub mod owner {
    /// Battery manager, and the charger log on the logs channel.
    pub const BATTERY: u32 = 32778;
    /// USB Type-C UCSI.
    pub const UCSI: u32 = 32779;
    /// USB Type-C alternate modes.
    pub const ALTMODE: u32 = 32780;
    /// Charger ADC.
    pub const ADC: u32 = 32784;
}
/// Message direction class.
pub mod kind {
    /// Request or response.
    pub const REQUEST: u32 = 1;
    /// Notification.
    pub const NOTIFY: u32 = 2;
}
/// Operation numbers.
pub mod op {
    /// Enable battery manager notifications.
    pub const SET_NOTIFY: u32 = 0x04;
    /// Battery manager notification.
    pub const NOTIFY: u32 = 0x07;
    /// UCSI mailbox read.
    pub const UCSI_READ: u32 = 0x11;
    /// UCSI mailbox write.
    pub const UCSI_WRITE: u32 = 0x12;
    /// UCSI notification.
    pub const UCSI_NOTIFY: u32 = 0x13;
    /// Alternate mode request.
    pub const ALTMODE_WRITE: u32 = 0x15;
    /// Alternate mode notification, in the low half of the opcode.
    pub const ALTMODE_NOTIFY: u32 = 0x16;
    /// Read the charger log.
    pub const LOG_GET: u32 = 0x18;
    /// Set log categories and level.
    pub const LOG_SET: u32 = 0x19;
    /// Read the log retained from start-up.
    pub const LOG_INIT: u32 = 0x23;
    /// Enter ship mode.
    pub const SHIP: u32 = 0x36;
    /// Tell the firmware that the host powers off.
    pub const SHUTDOWN: u32 = 0x47;
    /// ADC conversion.
    pub const ADC: u32 = 0x49;
    /// Telemetry snapshot.
    pub const OEM_BUFFER: u32 = 0x1_0000;
    /// Programmable supply objects.
    pub const PPS_BUFFER: u32 = 0x1_0004;
    /// UFCS objects.
    pub const UFCS_BUFFER: u32 = 0x1_0005;
}

/// Message header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Service number.
    pub owner: u32,
    /// Direction class.
    pub kind: u32,
    /// Operation.
    pub opcode: u32,
}
impl Header {
    /// Request to a service.
    pub const fn request(owner: u32, opcode: u32) -> Self {
        Self {
            owner,
            kind: kind::REQUEST,
            opcode,
        }
    }
    /// Split a message. Return none when it is shorter than a header.
    pub fn parse(b: &[u8]) -> Option<(Self, &[u8])> {
        if b.len() < HEADER {
            return None;
        }
        let (head, body) = b.split_at(HEADER);
        Some((
            Self {
                owner: word(head, 0)?,
                kind: word(head, 1)?,
                opcode: word(head, 2)?,
            },
            body,
        ))
    }
}
/// Little-endian word `i` of a record.
pub fn word(b: &[u8], i: usize) -> Option<u32> {
    let at = i.checked_mul(4)?;
    let s = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}
/// Little-endian doubleword `i` of a record.
pub fn long(b: &[u8], i: usize) -> Option<u64> {
    let low = word(b, i.checked_mul(2)?)?;
    let high = word(b, i.checked_mul(2)?.checked_add(1)?)?;
    Some(u64::from(low) | u64::from(high) << 32)
}
/// Fixed-size request under construction.
#[derive(Clone, Copy, Debug)]
pub struct Frame<const N: usize>([u8; N]);
impl<const N: usize> Frame<N> {
    /// Header followed by zeroes.
    pub fn new(h: Header) -> Self {
        let mut f = Self([0; N]);
        f.put(0, &h.owner.to_le_bytes());
        f.put(4, &h.kind.to_le_bytes());
        f.put(8, &h.opcode.to_le_bytes());
        f
    }
    /// Header followed by words.
    pub fn words(h: Header, words: &[u32]) -> Self {
        let mut f = Self::new(h);
        for (i, w) in words.iter().enumerate() {
            f.put(HEADER + i * 4, &w.to_le_bytes());
        }
        f
    }
    /// Copy bytes to an offset. Bytes past the end are dropped.
    pub fn put(&mut self, at: usize, bytes: &[u8]) {
        for (d, s) in self.0.iter_mut().skip(at).zip(bytes) {
            *d = *s;
        }
    }
    /// Encoded message.
    pub const fn bytes(&self) -> &[u8] {
        &self.0
    }
}
