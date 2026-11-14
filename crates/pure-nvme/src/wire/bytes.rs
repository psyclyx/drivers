//! Reading little-endian fields out of a byte container without copying it.
//!
//! Identify data is 4 KiB and lives in a DMA buffer the driver may not hold a
//! slice into. [`ByteSource`] (from `pure-hw`) is the smallest interface that
//! lets the same accessor code run over a `&[u8]` (tests, fuzzers, packet
//! dumps) and over a [`DmaBuffer`](pure_hw::DmaBuffer) (the driver), one
//! field at a time. This module re-exports it and adds the NVMe-specific
//! string helper.

pub use pure_hw::bytes::{ByteSource, DmaBytes};

/// Trim the space padding NVMe uses in ASCII identify strings (SN, MN, FR).
/// Returns the bytes up to the last non-space, non-NUL byte.
#[must_use]
pub fn trim_ascii(field: &[u8]) -> &[u8] {
    let mut end = field.len();
    while end > 0 && matches!(field[end - 1], b' ' | 0) {
        end -= 1;
    }
    &field[..end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trim() {
        assert_eq!(trim_ascii(b"ABC   "), b"ABC");
        assert_eq!(trim_ascii(b"ABC\0\0"), b"ABC");
        assert_eq!(trim_ascii(b"    "), b"");
        assert_eq!(trim_ascii(b"A B"), b"A B");
    }
}
