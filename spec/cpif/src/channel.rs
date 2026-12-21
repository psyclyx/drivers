//! Channel classes from `dt-bindings/soc/google/exynos-cpif.h` and
//! the class tests in `include/{exynos_ipc,sipc5}.h`.

/// Link protocol number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Protocol {
    /// Version 5 of Samsung IPC.
    Sipc5 = 0,
    /// Samsung Exynos IPC.
    Sit = 1,
}
/// Shared memory operating mode. Some protocols use one token for
/// several states and need the control-plane state to distinguish them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Loader channel.
    Boot,
    /// Runtime IPC.
    Ipc,
    /// Fatal peer state.
    Crash,
    /// Dump channel.
    Dump,
}
/// Transport routing category.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Formatted IPC.
    Formatted,
    /// OEM IPC.
    Oem,
    /// First Wi-Fi calling channel.
    Wfs0,
    /// Remote file service.
    File,
    /// Raw IP bearer.
    Packet,
    /// Boot channel.
    Boot,
    /// Dump channel.
    Dump,
    /// GNSS firmware delivery.
    GnssBoot,
    /// GNSS dump channel.
    GnssDump,
    /// Generic raw IPC.
    Raw,
}
impl Kind {
    /// Uses the formatted legacy ring on the host-to-modem direction.
    /// linux: link_device.c xmit_ipc.
    pub const fn formatted(self) -> bool {
        matches!(self, Self::Formatted | Self::Oem | Self::Wfs0)
    }
    /// CP loader and dump channels operate outside the IPC epoch.
    pub const fn bootdump(self) -> bool {
        matches!(self, Self::Boot | Self::Dump)
    }
}
impl Protocol {
    /// Shared magic word used by this protocol and stage.
    pub const fn magic(self, mode: Mode) -> u32 {
        match (self, mode) {
            (_, Mode::Ipc) => 0xaa,
            (Self::Sit, _) => 0xbdbd,
            (Self::Sipc5, Mode::Boot) => 0x424f_4f54,
            (Self::Sipc5, Mode::Crash) => 0xdead_dead,
            (Self::Sipc5, Mode::Dump) => 0x4455_4d50,
        }
    }
    /// Classify a wire channel. `extended` selects the extended PDP
    /// range. Reserved channel zero and the sentinel 255 have no route.
    pub const fn classify(self, ch: u8, extended: bool) -> Option<Kind> {
        if ch == 0 || ch == 255 {
            return None;
        }
        Some(match (self, ch) {
            (_, 181..=211) if extended => Kind::Packet,
            (Self::Sit, 1..=10) | (Self::Sipc5, 10..=24) if !extended => Kind::Packet,
            (Self::Sit, 41..=50) | (Self::Sipc5, 245..=254) => Kind::File,
            (Self::Sit, 93) => Kind::Wfs0,
            (Self::Sit, 129..=136) => Kind::Oem,
            (Self::Sit, 239) => Kind::GnssDump,
            (Self::Sit, 240) => Kind::GnssBoot,
            (Self::Sit, 241) | (Self::Sipc5, 215..=224) => Kind::Boot,
            (Self::Sit, 242) | (Self::Sipc5, 225..=234) => Kind::Dump,
            (Self::Sit, 245..=246) | (Self::Sipc5, 235..=244) => Kind::Formatted,
            _ => Kind::Raw,
        })
    }
}
