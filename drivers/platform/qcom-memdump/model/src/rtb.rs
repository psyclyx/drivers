//! Firmware view of KRTB_BUF. Locate a slot by its full producer index
//! and reject zeroes, older laps and damaged sentinels.
/// One decoded register trace entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Raw event class including the NO_PC bit.
    pub kind: u8,
    /// Caller field or metadata.
    pub caller: u64,
    /// Event payload.
    pub data: u64,
    /// Scheduler timestamp.
    pub time: u64,
    /// Cycle counter.
    pub cycles: u64,
}
/// Find one record in an entire trace allocation.
pub fn read(data: &[u8], index: u32) -> Option<Record> {
    let slots = data.len() / 40;
    let count = 1usize.checked_shl(slots.checked_ilog2()?)?;
    let offset = index as usize % count * 40;
    let r = data.get(offset..offset + 40)?;
    if r[..3] != [255, 170, 255] || r[4..8] != index.to_le_bytes() {
        return None;
    }
    Some(Record {
        kind: r[3],
        caller: u64::from_le_bytes(r[8..16].try_into().ok()?),
        data: u64::from_le_bytes(r[16..24].try_into().ok()?),
        time: u64::from_le_bytes(r[24..32].try_into().ok()?),
        cycles: u64::from_le_bytes(r[32..40].try_into().ok()?),
    })
}

/// Two independent counters. Each read returns and advances one counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    /// Next event time.
    pub time: u64,
    /// Next counter sample.
    pub ticks: u64,
}
impl qcom_memdump::rtb::Counter for Counter {
    fn nanos(&mut self) -> u64 {
        let old = self.time;
        self.time = old.wrapping_add(1);
        old
    }
    fn cycles(&mut self) -> u64 {
        let old = self.ticks;
        self.ticks = old.wrapping_add(1);
        old
    }
}
