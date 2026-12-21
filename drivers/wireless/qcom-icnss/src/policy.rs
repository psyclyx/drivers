//! Memory extent and battery policy. No platform addresses are inferred.
use qmi::wlfw::{Diagnostic, Region, Regions};

/// Ownership policy for firmware-requested subranges.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Permissions {
    /// Access already established by platform firmware.
    Fixed,
    /// Apply and track explicit assignments at this power-of-two granule.
    Assign(u32),
}

/// Reserved modem shared area.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Msa {
    /// Host physical base, distinct from a CE IOVA.
    pub base: u64,
    /// Byte length.
    pub size: u32,
    /// Platform ownership arrangement.
    pub permissions: Permissions,
}

impl Msa {
    fn granule(self) -> u32 {
        match self.permissions {
            Permissions::Fixed => 1,
            Permissions::Assign(page) => page,
        }
    }
    /// Nonempty aligned carveout with a representable one-past address.
    pub fn valid(self) -> bool {
        let g = self.granule();
        g.is_power_of_two()
            && self.size != 0
            && self.size.is_multiple_of(g)
            && self.base.is_multiple_of(u64::from(g))
            && self.base.checked_add(u64::from(self.size)).is_some()
    }
    /// True for an entire nonempty region inside this carveout.
    /// linux: ath10k_qmi_msa_mem_info_send_sync_msg.
    pub fn contains(self, region: Region) -> bool {
        let g = self.granule();
        if !self.valid()
            || region.size == 0
            || !region.size.is_multiple_of(g)
            || !region.address.is_multiple_of(u64::from(g))
        {
            return false;
        }
        let Some(offset) = region.address.checked_sub(self.base) else {
            return false;
        };
        offset <= u64::from(self.size) && u64::from(region.size) <= u64::from(self.size) - offset
    }
    // Caller validates both extents with contains before this comparison.
    pub(crate) const fn overlap(a: Region, b: Region) -> bool {
        a.address + a.size as u64 > b.address && b.address + b.size as u64 > a.address
    }
    /// Validate the entire response before making any assignment. Overlap
    /// would grant one byte range to two potentially different VM sets.
    pub fn accepts(self, regions: &Regions) -> bool {
        let entries = regions.as_slice();
        if !self.valid() || !entries.iter().all(|r| self.contains(*r)) {
            return false;
        }
        match entries {
            [a, b] => !Self::overlap(*a, *b),
            _ => true,
        }
    }
    /// Bounds-check a hang report without assuming it is host-readable.
    /// linux: msa_ready_ind_cb, WLFW_MAX_HANG_EVENT_DATA_SIZE.
    pub fn hang(self, diagnostic: Diagnostic) -> Option<Hang> {
        let (offset, length) = (diagnostic.offset?, diagnostic.length?);
        if !self.valid()
            || length == 0
            || length > 400
            || offset.checked_add(u32::from(length))? > self.size
        {
            return None;
        }
        Some(Hang { offset, length })
    }
}
/// Bounded diagnostic record in shared memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hang {
    /// MSA-relative byte offset.
    pub offset: u32,
    /// Number of bytes.
    pub length: u16,
}

/// Voltage monitor thresholds, all in microvolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thresholds {
    /// Lower trip.
    pub low: u32,
    /// Upper trip.
    pub high: u32,
    /// Hysteresis.
    pub guard: u32,
}
/// Region of the voltage monitor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    /// Below the low trip.
    Low,
    /// Within the trip window.
    Normal,
    /// Above the high trip.
    High,
}
/// ADC monitor configuration for the next voltage change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Battery {
    /// Present voltage band.
    pub band: Band,
    /// Falling trip or disabled.
    pub low: Option<u32>,
    /// Rising trip or disabled.
    pub high: Option<u32>,
}
impl Thresholds {
    /// ICNSS threshold monitor defaults.
    pub const LINUX: Self = Self {
        low: 3_450_000,
        high: 3_600_000,
        guard: 20_000,
    };
    /// Trip window and hysteresis are representable.
    pub const fn valid(self) -> bool {
        self.low != 0 && self.low < self.high && self.guard < self.high - self.low
    }
    /// Determine the next ADC events. Send a new voltage only on band
    /// changes. linux: icnss_vph_notify.
    pub fn sample(self, uv: u32) -> Option<Battery> {
        if !self.valid() || uv == 0 {
            return None;
        }
        Some(if uv < self.low {
            Battery {
                band: Band::Low,
                low: None,
                high: Some(self.low + self.guard),
            }
        } else if uv > self.high {
            Battery {
                band: Band::High,
                low: Some(self.high - self.guard),
                high: None,
            }
        } else {
            Battery {
                band: Band::Normal,
                low: Some(self.low),
                high: Some(self.high),
            }
        })
    }
}
/// Convert state of charge to the ICNSS PSF voltage step.
/// linux: icnss_battery_level and icnss_update_soc_level.
pub const fn psf_voltage(percent: u8) -> Option<u32> {
    match percent {
        70..=100 => Some(3_300_000),
        60..=69 => Some(3_200_000),
        50..=59 => Some(3_100_000),
        25..=49 => Some(3_000_000),
        1..=24 => Some(2_850_000),
        _ => None,
    }
}
