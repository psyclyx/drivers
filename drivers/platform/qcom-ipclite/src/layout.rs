//! What lies where in the shared memory (`ipclite.h`, `ipcmem_init()`).
use crate::Host;

/// `IPCMEM_TOC_SIZE`.
const TOC: usize = 0x1000;
/// `IPCMEM_TOC_VAR_OFFSET`.
pub(crate) const HOST_INFO: usize = 0x100;
pub(crate) const GLOBAL_ENTRY: usize = HOST_INFO + 8;
pub(crate) const PAIR_INFO: usize = GLOBAL_ENTRY + ENTRY;
pub(crate) const PAIR_ENTRIES: usize = PAIR_INFO + 8;
/// `struct ipcmem_partition_entry`.
pub(crate) const ENTRY: usize = 24;
/// Words of `struct ipcmem_toc_header`.
pub(crate) const HEADER_WORDS: usize = 12;

/// The partition the clients share.
pub(crate) const GLOBAL: usize = TOC;
/// `GLOBAL_PARTITION_SIZE` with `CONFIG_EXTENSIBLE_GLCOREDATA`, which
/// `canoe.bzl` sets.
pub(crate) const GLOBAL_LEN: usize = 256 * 1024;
/// `GLOBAL_REGION_OFFSET`.
pub(crate) const REGION: usize = 0x1000;

/// `DEFAULT_PARTITION_SIZE`.
pub(crate) const PAIR_LEN: usize = 32 * 1024;
/// `DEFAULT_DESCRIPTOR_OFFSET`: tail and head of either queue.
pub(crate) const INDICES: usize = 0x400;
/// `DEFAULT_FIFO0_OFFSET`, `DEFAULT_FIFO1_OFFSET`.
pub(crate) const QUEUES: [usize; 2] = [0x1000, 0x3000];
/// `DEFAULT_FIFO0_SIZE`.
pub(crate) const QUEUE_LEN: u32 = 0x2000;
/// `status` in `struct ipcmem_partition_header`.
pub(crate) const STATUS: usize = 28;

/// `ATOMIC_PARTITION_SIZE`.
pub(crate) const LOCKS_LEN: usize = 0x1000;
/// `ATOMIC_REGION_OFFSET`.
pub(crate) const LOCK_TABLE: usize = 0x800;
/// `DEBUG_PARTITION_SIZE`, at the end of the memory.
pub(crate) const DEBUG_LEN: usize = 0x1_0000;

/// A set of processors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hosts(pub(crate) u32);

impl Hosts {
    /// These. The application processors always take part.
    #[must_use]
    pub const fn new(hosts: &[Host]) -> Self {
        let mut mask = 1 << Host::Apps as u32;
        let mut i = 0;
        while i < hosts.len() {
            mask |= 1 << hosts[i] as u32;
            i += 1;
        }
        Self(mask)
    }

    /// Is this one of them?
    #[must_use]
    pub const fn contains(self, host: Host) -> bool {
        self.0 & 1 << host as u32 != 0
    }

    /// How many pairs have a partition. Of the pairs of one with itself
    /// only the application processors' does.
    #[must_use]
    pub const fn pairs(self) -> usize {
        let n = self.0.count_ones() as usize;
        n * n.saturating_sub(1) / 2 + 1
    }

    /// The pairs in the order of their partitions, the lower one first.
    pub fn each(self) -> impl Iterator<Item = (Host, Host)> + Clone {
        let apps = Host::Apps;
        let on = move |h: &Host| self.contains(*h);
        Host::ALL.into_iter().filter(on).flat_map(move |a| {
            let second = move |b: &Host| *b > a || (*b == a && a == apps);
            Host::ALL
                .into_iter()
                .filter(on)
                .filter(second)
                .map(move |b| (a, b))
        })
    }

    /// Where the partition of the application processors and `host` is.
    pub(crate) const fn of_apps(self, host: Host) -> usize {
        // Pairs with the lowest processor come first.
        let before = (self.0 & ((1 << host as u32) - 1)).count_ones() as usize;
        pair(before)
    }

    pub(crate) const fn locks(self) -> usize {
        pair(self.pairs())
    }

    /// Bytes of shared memory it all takes, with the space of the debug log
    /// at the end.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.locks() + LOCKS_LEN + DEBUG_LEN
    }
}

/// Where a partition is.
pub(crate) const fn pair(index: usize) -> usize {
    GLOBAL + GLOBAL_LEN + index * PAIR_LEN
}
