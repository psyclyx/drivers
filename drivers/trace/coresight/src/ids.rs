//! Trace identifiers. linux: coresight-trace-id.h.
use hw::TagSet;

/// Valid ATB source ID. Zero and IDs from 0x70 up are reserved.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TraceId(u8);
impl TraceId {
    /// Check a fixed firmware or hardware selection.
    #[must_use]
    pub const fn new(id: u8) -> Option<Self> {
        if id > 0 && id < 0x70 {
            Some(Self(id))
        } else {
            None
        }
    }
    /// ID for the source register and stream decoder.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
    /// Check the implemented source field width in bits.
    #[must_use]
    pub const fn fits(self, bits: u8) -> bool {
        bits >= 1 && bits <= 7 && self.0 < (1u8 << bits)
    }
}
/// One set per trace fabric. Release only after stopping the source.
pub struct Ids(TagSet<u128>);
impl Default for Ids {
    fn default() -> Self {
        Self(TagSet::with_usable((1u128 << 0x70) - 2))
    }
}
impl Ids {
    /// Reserve an exact ID. Returns false on collision.
    pub fn reserve(&mut self, id: TraceId) -> bool {
        self.0.reserve_tag(id.0)
    }
    /// Allocate the lowest free ID that fits the source field.
    pub fn allocate(&mut self, bits: u8) -> Option<TraceId> {
        if !(1..=7).contains(&bits) {
            return None;
        }
        let allowed = if bits == 7 {
            u128::MAX
        } else {
            (1u128 << (1u8 << bits)) - 1
        };
        self.0.reserve_in(allowed).and_then(TraceId::new)
    }
    /// Whether an ID is in use.
    #[must_use]
    pub fn reserved(&self, id: TraceId) -> bool {
        self.0.is_reserved(id.0)
    }
    /// Return an ID to this fabric.
    pub fn release(&mut self, id: TraceId) {
        self.0.release(id.0);
    }
}
