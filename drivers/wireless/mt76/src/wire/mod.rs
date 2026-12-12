//! On-the-wire data, pure: usable without the driver (a trace reader, a
//! fuzzer, a firmware tool).
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`desc`] | the WFDMA descriptor and its fill/read rules | `dma.h`, `dma.c` |
//! | [`mcu`] | command ids, sequence, the connac2 command descriptor, the event header, response matching | `mt76_connac_mcu.h`, `mt76_connac2_mac.h`, `mt76_connac_mcu.c`, `mt7921/mcu.c`, `mt7915/mcu.c` |
//! | [`fw`] | ROM patch and RAM code file formats and their download plans | `mt76_connac_mcu.h`, `mt76_connac_mcu.c` |
//! | [`cbpatch`] | MT7928's CBMCU patch file and its downloads | `mt76_connac_mcu.h`, `mt76_connac3_load_cb_patch()` |
//! | [`coredump`] | collecting a firmware core dump | `mt7921/mac.c` |

pub mod cbpatch;
pub mod coredump;
pub mod desc;
pub mod fw;
pub mod mcu;

pub use desc::{DESC_SHIFT, DESC_SIZE, Desc};
pub use fw::{FwError, Patch, Ram};
pub use mcu::{Cmd, Rxd, Txd};
