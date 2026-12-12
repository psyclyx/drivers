//! The two register BARs (`bnxt.h`: `BNXT_GRCPF_REG_*`, `BNXT_GRC_*`,
//! `BNXT_FW_HEALTH_*`, `BNXT_FW_STATUS_*`; `hsi.h`: `struct hcomm_status`,
//! `HCOMM_STATUS_STRUCT_LOC`).
//!
//! BAR0 is small: the HWRM request windows of the two firmware channels
//! (CHIMP, the main processor, and KONG, the co-processor) with their
//! triggers, the GRC window base registers, and the windows themselves,
//! through which the firmware's health registers are read. Everything
//! else the driver learns from the firmware. BAR1 holds the doorbells
//! ([`BNXT_DB`], values in [`wire::db`](crate::wire::db)).
//!
//! Only the triggers and the doorbells publish memory; the windows and
//! the window bases do not (`unordered`).

hw::regs! {
    /// BAR0.
    pub map BNXT {
        /// The CHIMP request window: a request (or a short request) is
        /// copied here word by word, the rest zeroed to the window length.
        GRCPF_REG_CHIMP_COMM: u32 = 0x000, array(64, 4), unordered;
        /// Writing 1 hands the request in the window to the firmware.
        GRCPF_REG_CHIMP_COMM_TRIGGER: u32 = 0x100;
        /// GRC window `n + 1`'s base (window `n + 1` is BAR0
        /// `(n + 1) * 0x1000`).
        GRCPF_REG_WINDOW_BASE_OUT: u32 = 0x400, array(3, 4), unordered;
        /// The firmware status register on P5 chips without an hcomm
        /// status structure (`BNXT_GRC_REG_STATUS_P5`).
        GRC_REG_STATUS_P5: u32 = 0x520, unordered;
        /// The KONG request window.
        GRCPF_REG_KONG_COMM: u32 = 0xa00, array(64, 4), unordered;
        /// The KONG trigger.
        GRCPF_REG_KONG_COMM_TRIGGER: u32 = 0xb00;
        /// GRC window 2: the host reset sequence writes through it
        /// (`bnxt_fw_reset_writel()`).
        GRC_WINDOW_2: u32 = 0x2000, array(1024, 4), unordered;
        /// GRC window 3: the firmware health registers
        /// (`BNXT_FW_HEALTH_WIN_BASE`).
        FW_HEALTH_WIN: u32 = 0x3000, array(1024, 4), unordered;
    }
}

hw::regs! {
    /// BAR1: doorbells. Before P5 one 32-bit doorbell per ring at
    /// `logical_id * 0x80`; from P5 one 64-bit doorbell for every ring at
    /// the function's `db_offset`.
    pub map BNXT_DB {
        /// Doorbells.
        DB: u32 = 0x0, region;
    }
}

/// `BNXT_GRC_BASE_MASK`.
pub const GRC_BASE_MASK: u32 = 0xffff_f000;
/// `BNXT_GRC_OFFSET_MASK`.
pub const GRC_OFFSET_MASK: u32 = 0x0000_0ffc;
/// `BNXT_FW_HEALTH_WIN_BASE`: window 3.
pub const FW_HEALTH_WIN_BASE: usize = 0x3000;
/// `BNXT_FW_HEALTH_WIN_MAP_OFF`: window 3's base register, from
/// `GRCPF_REG_WINDOW_BASE_OUT`.
pub const FW_HEALTH_WIN_MAP_OFF: usize = 8;
/// Window 2, used by the reset sequence (`+ 4` from the base register).
pub const RESET_WIN_BASE: usize = 0x2000;
/// `HCOMM_STATUS_STRUCT_LOC`: where the firmware publishes its status
/// structure, in GRC space.
pub const HCOMM_STATUS_STRUCT_LOC: u32 = 0x0310_01f0;
/// `HCOMM_STATUS_SIGNATURE_MASK`.
pub const HCOMM_STATUS_SIGNATURE_MASK: u32 = 0xffff_ff00;
/// `HCOMM_STATUS_SIGNATURE_VAL`.
pub const HCOMM_STATUS_SIGNATURE_VAL: u32 = 0x0048_4353 << 8;
/// Offset of `fw_status_loc` in `struct hcomm_status`.
pub const HCOMM_FW_STATUS_LOC: usize = 4;
/// `BNXT_GRC_REG_STATUS_P5`, as a [`RegLoc`] word.
pub const STATUS_P5_LOC: u32 = 0x520 | RegSpace::Bar0 as u32;

/// The address space of a firmware register location
/// (`BNXT_FW_HEALTH_REG_TYPE_*`, the low two bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum RegSpace {
    /// PCI configuration space.
    Cfg = 0,
    /// GRC space, through a window.
    Grc = 1,
    /// BAR0.
    Bar0 = 2,
    /// BAR1.
    Bar1 = 3,
}

/// A firmware register location (`fw_health_status_reg` and friends): an
/// address space in the low two bits, the offset in the rest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RegLoc(pub u32);

impl RegLoc {
    /// `BNXT_FW_HEALTH_REG_TYPE()`.
    #[must_use]
    pub const fn space(self) -> RegSpace {
        match self.0 & 3 {
            0 => RegSpace::Cfg,
            1 => RegSpace::Grc,
            2 => RegSpace::Bar0,
            _ => RegSpace::Bar1,
        }
    }
    /// `BNXT_FW_HEALTH_REG_OFF()`.
    #[must_use]
    pub const fn offset(self) -> u32 {
        self.0 & !3
    }
    /// The GRC window base a GRC location needs (`reg & BNXT_GRC_BASE_MASK`).
    #[must_use]
    pub const fn grc_base(self) -> u32 {
        self.0 & GRC_BASE_MASK
    }
    /// Its BAR0 offset through the health window (`BNXT_FW_HEALTH_WIN_OFF()`).
    #[must_use]
    pub const fn health_win_off(self) -> usize {
        FW_HEALTH_WIN_BASE + (self.0 & GRC_OFFSET_MASK) as usize
    }
}

/// Firmware status words (`BNXT_FW_STATUS_*`, `BNXT_FW_IS_*`).
pub mod fw_status {
    /// `BNXT_FW_STATUS_HEALTH_MSK`.
    pub const HEALTH_MASK: u32 = 0xffff;
    /// `BNXT_FW_STATUS_HEALTHY`.
    pub const HEALTHY: u32 = 0x8000;
    /// `BNXT_FW_STATUS_SHUTDOWN`.
    pub const SHUTDOWN: u32 = 0x10_0000;
    /// `BNXT_FW_STATUS_RECOVERING`.
    pub const RECOVERING: u32 = 0x40_0000;

    /// `BNXT_FW_IS_HEALTHY()`.
    #[must_use]
    pub const fn is_healthy(s: u32) -> bool {
        s & HEALTH_MASK == HEALTHY
    }
    /// `BNXT_FW_IS_BOOTING()`.
    #[must_use]
    pub const fn is_booting(s: u32) -> bool {
        s & HEALTH_MASK < HEALTHY
    }
    /// `BNXT_FW_IS_ERR()`.
    #[must_use]
    pub const fn is_err(s: u32) -> bool {
        s & HEALTH_MASK > HEALTHY
    }
    /// `BNXT_FW_IS_RECOVERING()`.
    #[must_use]
    pub const fn is_recovering(s: u32) -> bool {
        is_err(s) && s & RECOVERING != 0
    }
    /// `hwrm_wait_must_abort()`: a status that ends a command wait (set,
    /// and not healthy).
    #[must_use]
    pub const fn must_abort(s: u32) -> bool {
        s != 0 && !is_healthy(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::regmap::lookup;

    #[test]
    fn offsets_match_bnxt_h() {
        assert_eq!(GRCPF_REG_CHIMP_COMM_TRIGGER.offset, 0x100);
        assert_eq!(GRCPF_REG_KONG_COMM_TRIGGER.offset, 0xb00);
        assert_eq!(GRCPF_REG_WINDOW_BASE_OUT.at(2, 4).offset, 0x408);
        assert!(lookup(BNXT, 0x100).unwrap().reg.ordered);
        assert!(!lookup(BNXT, 0x40).unwrap().reg.ordered);
        assert!(!lookup(BNXT, 0x3010).unwrap().reg.ordered);
    }

    #[test]
    fn locations_decode() {
        let l = RegLoc(0x0310_01f1);
        assert_eq!(l.space(), RegSpace::Grc);
        assert_eq!(l.grc_base(), 0x0310_0000);
        assert_eq!(l.health_win_off(), 0x31f0);
        assert_eq!(RegLoc(STATUS_P5_LOC).space(), RegSpace::Bar0);
        assert_eq!(RegLoc(STATUS_P5_LOC).offset(), 0x520);
        assert!(fw_status::is_healthy(0x8000));
        assert!(fw_status::is_booting(0x10));
        assert!(fw_status::is_recovering(0x40_8001));
        assert!(!fw_status::must_abort(0));
        assert!(fw_status::must_abort(0x8001));
    }
}
