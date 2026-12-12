//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed: Linux prints "Completion-Wait loop timed out" or
//! "Command buffer timeout" and returns `-EIO`), `Gone` (a register read
//! all ones), `Invalid` (an argument the driver rejected), `Unsupported`
//! (a feature the IOMMU lacks) and `Device` (a [`Fault`] it reported).

use hw::RingError;

use crate::wire::ivrs::IvrsError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// A `COMPLETION_WAIT`'s store (Linux `wait_on_sem()`).
        CompletionWait { seq: u64 } => "completion wait {seq} to store",
        /// Room in the command buffer (`__iommu_queue_command_sync()`).
        CommandSpace => "room in the command buffer",
        /// `STATUS.CmdBufRun` to clear after `CmdBufEn` is cleared.
        CommandBufferStop => "STATUS.CmdBufRun to clear (command buffer stop)",
        /// `STATUS.EventLogRun` to clear after `EventLogEn` is cleared.
        EventLogStop => "STATUS.EventLogRun to clear (event log stop)",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the IOMMU requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// An address or length that is not a multiple of 4 KiB.
        Unaligned { addr: u64 } => "{addr:#x} is not 4 KiB aligned",
        /// A zero-length map or unmap.
        EmptyRange => "empty address range",
        /// A mapping with neither read nor write permission.
        NoPermission => "mapping grants neither read nor write",
        /// An IOVA range beyond the domain's address width.
        IovaRange { end: u64, width: u32 } => "IOVA range ends at {end:#x}, beyond the {width}-bit domain",
        /// A physical address beyond what a page-table entry can hold.
        PhysicalRange { end: u64 } => "physical range ends at {end:#x}, beyond 52 bits",
        /// The IOVA is already mapped.
        AlreadyMapped { iova: u64 } => "IOVA {iova:#x} is already mapped",
        /// Nothing is mapped at the IOVA.
        NotMapped { iova: u64 } => "IOVA {iova:#x} is not mapped",
        /// An unmap covering part of a large page.
        SplitLargePage { iova: u64, size: u64 } => "unmap at {iova:#x} would split a {size:#x}-byte page",
        /// The domain's page-table pool cannot hold the tables a map needs.
        OutOfTablePages { need: u32, free: u32 } => "map needs {need} page-table pages, {free} free",
        /// A page-table pointer outside the domain's page pool: the table
        /// memory was changed behind the driver's back.
        TablePointer { addr: u64 } => "page-table pointer {addr:#x} outside the domain's pool",
        /// A table depth no DTE can name (1 to 6).
        Mode { mode: u8 } => "page-table mode {mode} is not 1 to 6",
        /// A device id beyond the device table.
        DeviceId { devid: u16, last: u16 } => "device id {devid:#06x} beyond the table's last {last:#06x}",
        /// More commands than one submission can hold.
        TooManyCommands { n: usize } => "{n} commands do not fit the command buffer",
        /// A queue state whose indices no buffer of its size can be in.
        QueueState => "queue state indices out of range",
        /// The PCI capability at the given offset is not an IOMMU's.
        Capability { id: u8 } => "capability id {id:#04x} is not the IOMMU's (0x0f)",
        /// The operation needs another lifecycle state.
        State { state: crate::ctrl::State } => "operation not allowed while {state:?}",
        /// The ACPI IVRS table did not parse.
        Ivrs(IvrsError) => "IVRS table: {}",
    }

    /// Features the IOMMU lacks.
    pub enum Unsupported {
        /// No host (v1) translation: `EFR.HATS` reserved or the IVHD's
        /// `HATDis` (Linux `amd_iommu_hatdis`).
        HostTranslation => "host address translation not supported",
        /// A table deeper than `EFR.HATS` allows.
        Mode { mode: u8, max: u8 } => "page-table mode {mode} deeper than the IOMMU's {max}",
    }

    /// What the IOMMU reported.
    pub enum Fault {
        /// The command buffer has no room and the IOMMU is not consuming it.
        CommandBufferFull => "command buffer full",
        /// The IOMMU stopped fetching commands (`STATUS.CmdBufRun` clear
        /// while enabled: an illegal command or a fetch error, which the
        /// event log says). Reset the buffer
        /// ([`Controller::reset_cmd_buffer`](crate::ctrl::Controller::reset_cmd_buffer)).
        CommandBufferStopped { head: u32 } => "command buffer stopped at entry {head}",
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

impl From<IvrsError> for Error {
    fn from(e: IvrsError) -> Self {
        Invalid::Ivrs(e).into()
    }
}
