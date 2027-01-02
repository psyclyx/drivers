//! The mapping table of the SMBus protocol (`struct mapping_table_entry`).
//!
//! An SMBus command code is eight bits, a register address sixteen. So the
//! pad has a table of eight entries, each a register address and a count;
//! a block transfer with command code `i` moves the registers of entry `i`.
//! Entry `i` itself is written with command code `0x80 + i`.

/// Entries of the table (`RMI_SMB2_MAP_SIZE`).
pub const SIZE: usize = 8;
/// The command code that writes the first entry.
pub const TABLE: u8 = 0x80;
/// The command code that reads the protocol version, less one
/// (`SMB_PROTOCOL_VERSION_ADDRESS`).
pub const VERSION: u8 = 0xfd;
/// Most bytes of one transfer (`SMB_MAX_COUNT`).
pub const MAX_COUNT: usize = 32;
/// The entry may be written through (`RMI_SMB2_MAP_FLAGS_WE`).
pub const WRITE: u8 = 0x01;

/// One entry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Entry {
    /// The first register.
    pub address: u16,
    /// How many registers a read returns.
    pub count: u8,
    /// [`WRITE`], or 0.
    pub flags: u8,
}

impl Entry {
    /// For a transfer of `count` registers from `address`.
    #[must_use]
    pub const fn new(address: u16, count: u8, write: bool) -> Self {
        Self {
            address,
            count,
            flags: if write { WRITE } else { 0 },
        }
    }
    /// As the pad stores it.
    #[must_use]
    pub const fn encode(&self) -> [u8; 4] {
        let [lo, hi] = self.address.to_le_bytes();
        [lo, hi, self.count, self.flags]
    }
    /// From what the pad stores.
    #[must_use]
    pub const fn decode(b: [u8; 4]) -> Self {
        Self {
            address: u16::from_le_bytes([b[0], b[1]]),
            count: b[2],
            flags: b[3],
        }
    }
    /// Does it serve this transfer?
    #[must_use]
    pub const fn serves(&self, address: u16, count: u8, write: bool) -> bool {
        self.address == address
            && if write {
                self.flags & WRITE != 0
            } else {
                self.count == count
            }
    }
}

/// What the driver has put into the pad's table.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Table {
    entries: [Entry; SIZE],
    next: u8,
}

impl Table {
    /// The command code of an entry that serves this transfer.
    /// (linux: `rmi_smb_get_command_code`)
    #[must_use]
    pub fn find(&self, address: u16, count: u8, write: bool) -> Option<u8> {
        self.entries
            .iter()
            .position(|e| e.serves(address, count, write))
            .map(|i| i as u8)
    }
    /// The entry that is replaced next. Until [`set`](Self::set) it counts
    /// as empty: whether the pad has taken the new one is not known.
    pub fn take_next(&mut self) -> u8 {
        let i = self.next % SIZE as u8;
        self.next = (i + 1) % SIZE as u8;
        self.entries[usize::from(i)] = Entry::default();
        i
    }
    /// The pad has taken it.
    pub fn set(&mut self, i: u8, e: Entry) {
        if let Some(slot) = self.entries.get_mut(usize::from(i)) {
            *slot = e;
        }
    }
    /// The pad has restarted and forgotten its table
    /// (`rmi_smb_clear_state`).
    pub fn clear(&mut self) {
        self.entries = [Entry::default(); SIZE];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries_are_reused_and_replaced_in_turn() {
        let mut t = Table::default();
        assert_eq!(t.find(0, 1, false), None);
        for i in 0..9u8 {
            let at = t.take_next();
            assert_eq!(at, i % 8);
            t.set(at, Entry::new(0x100 + u16::from(i), 6, false));
        }
        assert_eq!(t.find(0x100, 6, false), None);
        assert_eq!(t.find(0x108, 6, false), Some(0));
        assert_eq!(t.find(0x108, 5, false), None);
        assert_eq!(t.find(0x108, 6, true), None);
        assert_eq!(t.take_next(), 1);
        assert_eq!(t.find(0x101, 6, false), None);
        t.clear();
        assert_eq!(t.find(0x108, 6, false), None);
        assert_eq!(Entry::new(0x1234, 3, true).encode(), [0x34, 0x12, 3, 1]);
    }
}
