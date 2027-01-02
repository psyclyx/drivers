//! The page description table: six bytes for each function, from the top of
//! each page of 256 registers downwards (`rmi_scan_pdt_page`).

/// Bytes of one entry (`RMI_PDT_ENTRY_SIZE`).
pub const ENTRY: usize = 6;
/// Where a page's first entry is (`PDT_START_SCAN_LOCATION`).
pub const FIRST: u16 = 0x00e9;
/// Where its last can be (`PDT_END_SCAN_LOCATION`).
pub const LAST: u16 = 0x0005;
/// The table's properties (`PDT_PROPERTIES_LOCATION`).
pub const PROPERTIES: u16 = 0x00ef;
/// The last page (`RMI4_MAX_PAGE`).
pub const MAX_PAGE: u8 = 0xff;
/// After this many pages without a function there are no more.
pub const EMPTY_PAGES: u8 = 2;
/// Most functions the driver keeps.
pub const MAX_FUNCTIONS: usize = 24;

/// One function (`struct rmi_function_descriptor`), and which interrupts
/// are its own.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Function {
    /// `0x01` for F01.
    pub number: u8,
    /// Its version.
    pub version: u8,
    /// Where its queries start.
    pub query: u16,
    /// Where its commands start.
    pub command: u16,
    /// Where its controls start.
    pub control: u16,
    /// Where its data starts.
    pub data: u16,
    /// How many interrupt sources it has.
    pub sources: u8,
    /// Its first one, counted over all functions.
    pub first: u8,
}

impl Function {
    /// An entry read from `page`. None at the end of the page's table
    /// (`RMI4_END_OF_PDT`).
    #[must_use]
    pub const fn decode(page: u8, b: [u8; ENTRY]) -> Option<Self> {
        if matches!(b[5], 0x00 | 0xff) {
            return None;
        }
        let start = (page as u16) << 8;
        Some(Self {
            number: b[5],
            version: (b[4] & 0x60) >> 5,
            query: start | b[0] as u16,
            command: start | b[1] as u16,
            control: start | b[2] as u16,
            data: start | b[3] as u16,
            sources: b[4] & 0x07,
            first: 0,
        })
    }
    /// As the pad stores it.
    #[must_use]
    pub const fn encode(&self) -> [u8; ENTRY] {
        [
            self.query as u8,
            self.command as u8,
            self.control as u8,
            self.data as u8,
            (self.sources & 0x07) | ((self.version & 0x03) << 5),
            self.number,
        ]
    }
    /// Its interrupts as a mask.
    #[must_use]
    pub const fn mask(&self) -> u64 {
        let all = (1u64 << (self.sources & 0x07)) - 1;
        if self.first < 64 {
            all << self.first
        } else {
            0
        }
    }
    /// Only its first interrupt.
    #[must_use]
    pub const fn first_mask(&self) -> u64 {
        if self.first < 64 { 1 << self.first } else { 0 }
    }
}

/// The address of entry `i` of `page`, or None below the last one.
#[must_use]
pub const fn address(page: u8, i: u8) -> Option<u16> {
    let down = i as u16 * ENTRY as u16;
    if down > FIRST - LAST {
        return None;
    }
    Some(((page as u16) << 8) | (FIRST - down))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries_go_down_from_the_top() {
        assert_eq!(address(0, 0), Some(0x00e9));
        assert_eq!(address(2, 1), Some(0x02e3));
        assert_eq!(address(0, 38), Some(0x0005));
        assert_eq!(address(0, 39), None);
        let f = Function::decode(3, [1, 2, 3, 4, 0x42, 0x30]).unwrap();
        assert_eq!(
            (f.query, f.command, f.control, f.data),
            (0x301, 0x302, 0x303, 0x304)
        );
        assert_eq!((f.sources, f.version, f.number), (2, 2, 0x30));
        assert_eq!(f.encode(), [1, 2, 3, 4, 0x42, 0x30]);
        assert_eq!(Function { first: 3, ..f }.mask(), 0b11000);
        assert_eq!(Function::decode(0, [0; 6]), None);
        assert_eq!(Function::decode(0, [0xff; 6]), None);
    }
}
