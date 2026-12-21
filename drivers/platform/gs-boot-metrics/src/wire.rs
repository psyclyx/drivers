//! Boot metrics word format and elapsed time.
//! linux: pixel-boot-metrics.h and boot_metrics_calculate_interval().

const MASK: u32 = 0x007f_ffff;
const SHIFT: u32 = 3;

/// Combined phase and phase-local event number. Interpret aliases
/// in BL2 according to whether GSA uses a single image or two.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mark(u8);

impl Mark {
    /// BL1 entry.
    pub const BL1_ENTRY: Self = Self(0x11);
    /// BL1 sleep exit.
    pub const BL1_SLEEP_GO: Self = Self(0x1a);
    /// BL1 exit.
    pub const BL1_EXIT: Self = Self(0x1f);
    /// Primary loader load.
    pub const PBL_LOAD: Self = Self(0x12);
    /// Primary loader entry.
    pub const PBL_ENTRY: Self = Self(0x21);
    /// BL2 load.
    pub const BL2_LOAD: Self = Self(0x22);
    /// Secure OS load.
    pub const TZSW_LOAD: Self = Self(0x23);
    /// Loader firmware load.
    pub const LDFW_LOAD: Self = Self(0x24);
    /// BL31 load.
    pub const BL31_LOAD: Self = Self(0x25);
    /// GSA diary copy start.
    pub const GSA_COPY_START: Self = Self(0x26);
    /// GSA diary copy end.
    pub const GSA_COPY_END: Self = Self(0x27);
    /// Primary loader sleep exit.
    pub const PBL_SLEEP_GO: Self = Self(0x2a);
    /// Primary loader exit.
    pub const PBL_EXIT: Self = Self(0x2f);
    /// BL2 entry.
    pub const BL2_ENTRY: Self = Self(0x31);
    /// ECT load.
    pub const ECT_LOAD: Self = Self(0x32);
    /// ACPM load.
    pub const ACPM_LOAD: Self = Self(0x33);
    /// ACPM enable start.
    pub const ACPM_ENABLE_START: Self = Self(0x34);
    /// ACPM enable end.
    pub const ACPM_ENABLE_END: Self = Self(0x35);
    /// DRAM training load.
    pub const DRAM_TRAINING_LOAD: Self = Self(0x36);
    /// ACPM initialization start.
    pub const ACPM_INIT_START: Self = Self(0x37);
    /// ACPM initialization end.
    pub const ACPM_INIT_END: Self = Self(0x38);
    /// GS101 and GS201 GSA image load.
    pub const GSA_LOAD: Self = Self(0x39);
    /// GS101 and GS201 U-Boot load.
    pub const LEGACY_UBOOT_LOAD: Self = Self(0x3a);
    /// GS101 and GS201 hypervisor load.
    pub const LEGACY_HYPERVISOR_LOAD: Self = Self(0x3b);
    /// Split GSA first stage load.
    pub const GSABL1_LOAD: Self = Self(0x39);
    /// Split GSA firmware load.
    pub const GSAFW_LOAD: Self = Self(0x3a);
    /// U-Boot load with split GSA images.
    pub const UBOOT_LOAD: Self = Self(0x3b);
    /// Hypervisor load with split GSA images.
    pub const HYPERVISOR_LOAD: Self = Self(0x3c);
    /// BL2 warm boot start.
    pub const BL2_WARMBOOT: Self = Self(0x3e);
    /// BL2 exit.
    pub const BL2_EXIT: Self = Self(0x3f);
    /// EL3 entry.
    pub const EL3_ENTRY: Self = Self(0x41);
    /// PSCI system suspend start.
    pub const PSCI_SUSPEND: Self = Self(0x45);
    /// Monitor sleep call start.
    pub const SLEEP_START: Self = Self(0x46);
    /// Monitor sleep call end.
    pub const SLEEP_END: Self = Self(0x47);
    /// EL3 sleep exit.
    pub const EL3_SLEEP_GO: Self = Self(0x4a);
    /// Monitor warm boot call start.
    pub const WARMBOOT_START: Self = Self(0x4b);
    /// Monitor warm boot call end.
    pub const WARMBOOT_END: Self = Self(0x4c);
    /// EL3 exit.
    pub const EL3_EXIT: Self = Self(0x4f);
    /// Preserve unassigned phases and events for later firmware.
    #[must_use]
    pub const fn new(phase: u8, kind: u8) -> Option<Self> {
        if phase > 7 || kind > 15 {
            None
        } else {
            Some(Self(phase << 4 | kind))
        }
    }
    /// Boot stage number.
    #[must_use]
    pub const fn phase(self) -> u8 {
        self.0 >> 4
    }
    /// Marker number within the phase.
    #[must_use]
    pub const fn kind(self) -> u8 {
        self.0 & 15
    }
}

/// Firmware data classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Data {
    /// Load time.
    Load,
    /// Wait time.
    Wait,
    /// Check time.
    Check,
    /// Unassigned value.
    Reserved,
}

/// Packed firmware word, including unassigned bit patterns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record(pub u32);
impl Record {
    /// Phase and event.
    #[inline]
    #[must_use]
    pub const fn mark(self) -> Mark {
        Mark((self.0 >> 25) as u8)
    }
    /// Operation class. This does not participate in the event key.
    #[inline]
    #[must_use]
    pub const fn data(self) -> Data {
        match self.0 >> 23 & 3 {
            0 => Data::Load,
            1 => Data::Wait,
            2 => Data::Check,
            _ => Data::Reserved,
        }
    }
    /// Timestamp expanded from its 23-bit storage field.
    #[inline]
    #[must_use]
    pub const fn timestamp(self) -> Timestamp {
        Timestamp((self.0 & MASK) << SHIFT)
    }
}

/// Right-padded timestamp in firmware units. The bottom three bits are zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timestamp(u32);
impl Timestamp {
    /// Expanded tick count without conversion to time units.
    #[inline]
    #[must_use]
    pub const fn ticks(self) -> u32 {
        self.0
    }
}

/// Wrap convention.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interval {
    /// Difference modulo the full 26-bit counter period.
    Counter,
    /// Linux sysfs difference modulo the highest aligned sample plus one.
    Linux,
}

impl Interval {
    /// Distance from `before` to `after`, assuming less than one wrap.
    /// linux: boot_metrics_calculate_interval() uses METRICS_DATA_MAX_VALUE
    /// plus one even though each recorded sample advances by eight.
    #[inline]
    #[must_use]
    pub const fn between(self, before: Timestamp, after: Timestamp) -> u32 {
        let period = match self {
            Self::Counter => (MASK + 1) << SHIFT,
            Self::Linux => (MASK << SHIFT) + 1,
        };
        if after.0 >= before.0 {
            after.0 - before.0
        } else {
            period - before.0 + after.0
        }
    }
}

/// Firmware resume sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    /// PBL to the EL3 warm boot call (GS201 and Zuma).
    Direct,
    /// PBL to EL3 sleep exit to BL2 warm boot (GS101).
    ViaBl2,
}

/// System suspend durations in firmware units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Suspend {
    /// PSCI system suspend to sleep call.
    pub psci: Option<u32>,
    /// Monitor sleep call.
    pub sleep: Option<u32>,
    /// System suspend through sleep call completion.
    pub total: Option<u32>,
}

/// Resume durations in firmware units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resume {
    /// BL1 to PBL.
    pub bl1: Option<u32>,
    /// PBL to the next stage on this route.
    pub pbl: Option<u32>,
    /// EL3 sleep exit to BL2 warm boot when present.
    pub el3: Option<u32>,
    /// BL2 to the monitor warm boot call when present.
    pub bl2: Option<u32>,
    /// Monitor warm boot call.
    pub warmboot: Option<u32>,
    /// BL1 through warm boot completion.
    pub total: Option<u32>,
}
