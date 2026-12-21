//! Byte-wide corrected ROM. linux: drivers/nvmem/qfprom.c.
hw::regs! {
/// QFPROM corrected read aperture.
pub map QFPROM {
/// Fuse byte at an arbitrary offset.
CORR:u8=0,region,unordered;
}
}

hw::regs! {
/// Word-wide view of the corrected OEM status cells.
pub map OEM {
/// Aligned OEM configuration word, indexed by byte offset.
CONFIG:u32=0,region,unordered;
}
}
