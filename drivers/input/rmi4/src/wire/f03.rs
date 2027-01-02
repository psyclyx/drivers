//! F03: a PS/2 device behind the pad, usually a pointing stick
//! (`rmi_f03.c`).

/// Most bytes that the pad keeps of what the device said
/// (`RMI_F03_QUEUE_LENGTH`).
pub const MAX_QUEUE: usize = 15;
/// Bytes of one place of the queue: status, data (`RMI_F03_OB_SIZE`).
pub const PLACE: usize = 2;
/// Where the queue is in the data (`RMI_F03_OB_OFFSET`). In front of it is
/// the register that sends a byte to the device.
pub const QUEUE: u16 = 2;
/// Most bytes of the second query.
pub const MAX_QUERY2: usize = 7 * 7;

/// What the first query says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port {
    /// How many devices there are.
    pub devices: u8,
    /// Bytes of the second query; 0 on the first pads that had an F03.
    pub query2: u8,
}

impl Port {
    /// Decode it.
    #[must_use]
    pub const fn decode(query1: u8) -> Self {
        let devices = query1 & 0x07;
        Self {
            devices,
            query2: devices * ((query1 >> 4) & 0x07),
        }
    }
    /// How long the queue is, with the first byte of the second query.
    #[must_use]
    pub const fn queue(&self, query2: u8) -> u8 {
        if self.query2 == 0 { 7 } else { query2 & 0x0f }
    }
}

/// A byte from the device.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Byte {
    /// The byte.
    pub data: u8,
    /// It did not come in time (`RMI_F03_OB_FLAG_TIMEOUT`).
    pub timeout: bool,
    /// Its parity was wrong (`RMI_F03_OB_FLAG_PARITY`).
    pub parity: bool,
}

/// One place of the queue. None if nothing new is in it
/// (`RMI_F03_RX_DATA_OFB`).
#[must_use]
pub const fn place(status: u8, data: u8) -> Option<Byte> {
    if status & 0x01 == 0 {
        return None;
    }
    Some(Byte {
        data,
        timeout: status & (1 << 6) != 0,
        parity: status & (1 << 7) != 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_pads_have_no_second_query() {
        assert_eq!(Port::decode(0x00).queue(0xff), 7);
        let p = Port::decode(0x31);
        assert_eq!((p.devices, p.query2, p.queue(0xf8)), (1, 3, 8));
        assert!(usize::from(Port::decode(0xff).query2) <= MAX_QUERY2);
        assert_eq!(place(0x40, 1), None);
        assert!(place(0x41, 1).unwrap().timeout);
        assert!(place(0x81, 1).unwrap().parity);
    }
}
