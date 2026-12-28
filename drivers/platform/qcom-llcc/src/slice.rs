//! What one slice of the cache may do.
//! linux: `struct llcc_slice_config` and _qcom_llcc_cfg_program_v6().
hw::flags! {
    /// Switches of a slice.
    pub struct Flags(u16) {
        /// The capacity is a limit, not a share.
        FIXED = 0, "fixed_size";
        /// Switched on by the controller, without a holder.
        AT_START = 1, "activate_on_init";
        /// Holds writes back.
        WRITE = 2, "write_scid_en";
        /// Holds cacheable writes back.
        WRITE_CACHEABLE = 3, "write_scid_cacheable_en";
        /// Lines get stale.
        STALE = 4, "stale_en";
        /// Lines get stale over capacity only.
        STALE_CAP = 5, "stale_cap_en";
        /// Roll over on reserved ways while under capacity.
        MRU_UNCAP = 6, "mru_uncap_en";
        /// Roll over on reserved ways.
        MRU_ROLLOVER = 7, "mru_rollover";
        /// Allocate one way even over capacity.
        ONE_WAY = 8, "alloc_oneway_en";
        /// Over capacity, take from others that are over capacity too.
        OVERCAP = 9, "ovcap_en";
        /// The same, only from lower priority.
        OVERCAP_PRIO = 10, "ovcap_prio";
        /// Under capacity, take lines below the victim priority.
        VICTIM_PRIO = 11, "vict_prio";
        /// Ignore the capacity.
        NO_CAP_ALLOC = 12, "dis_cap_alloc";
        /// Look for hits in own ways only.
        PROBE_OWN_WAYS = 13, "probe_target_ways";
    }
}
/// One slice as the chip's table has it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slice {
    /// `LLCC_*` number of the use, from llcc-qcom.h.
    pub usecase: u16,
    /// Hardware slice id (SCID), 0 to 63.
    pub id: u8,
    /// Capacity in KiB over all banks.
    pub kib: u16,
    /// Replacement priority, 0 to 7.
    pub priority: u8,
    /// Ways that this slice may also use, one bit each.
    pub bonus_ways: u32,
    /// Ways that only this slice may use.
    pub reserved_ways: u32,
    /// 0 is a normal cache, 1 a tightly coupled memory, 2 as in the table.
    pub mode: u8,
    /// Slice whose capacity this one shares.
    pub parent: Option<u8>,
    /// Switches.
    pub flags: Flags,
}
impl Slice {
    /// Mode, probing, size, priority and group.
    #[must_use]
    pub const fn attr2(&self) -> u32 {
        let group = match self.parent {
            Some(id) => (1 << 24) | ((id as u32 & 63) << 16),
            None => 0,
        };
        (self.mode as u32 & 3)
            | (self.flags.contains(Flags::PROBE_OWN_WAYS) as u32) << 4
            | (self.flags.contains(Flags::FIXED) as u32) << 8
            | (self.priority as u32 & 7) << 12
            | group
    }
    /// Capacity of one bank in lines of 64 bytes. `banks` is not zero.
    #[must_use]
    pub const fn lines(&self, banks: u8) -> u32 {
        self.kib as u32 * 16 / banks as u32
    }
    /// The word and the bit of this slice in the registers with one bit
    /// for each.
    #[must_use]
    pub const fn bit(&self) -> (usize, u32) {
        bit(self.id)
    }
}
/// See [`Slice::bit`].
#[must_use]
pub const fn bit(id: u8) -> (usize, u32) {
    ((id as usize & 63) / 32, 1 << (id & 31))
}
/// The first slice that cannot be programmed: an id over 63, or a group
/// member without fixed size, without parent, or larger than it.
#[must_use]
pub fn misfit(table: &[Slice]) -> Option<u8> {
    table
        .iter()
        .find(|s| {
            let grouped = s.parent.is_none_or(|p| {
                s.flags.contains(Flags::FIXED) && table.iter().any(|t| t.id == p && s.kib <= t.kib)
            });
            s.id > 63 || !grouped
        })
        .map(|s| s.id)
}
