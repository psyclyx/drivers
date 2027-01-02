//! Everything that can go wrong, as data: `hw::Error` over this crate's
//! vocabulary. `Timeout` is a [`Wait`] that elapsed, `Gone` a register (or
//! the RX status) that read all ones, `Invalid` an argument the driver
//! refused, `Unsupported` a device or firmware this transport does not
//! drive, `Device` a [`Fault`] the NIC or its firmware reported.

use crate::family::Family;
use crate::wire::alive::BadAlive;
use crate::wire::tlv::TlvError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `CSR_HW_IF_CONFIG_REG.PCI_OWN_SET` to read back set
        /// (`iwl_pcie_set_hw_ready()`, 50 µs).
        HwReady => "the NIC to grant host ownership (PCI_OWN_SET)",
        /// The MAC clock after `INIT_DONE`/`MAC_INIT` (`iwl_pcie_activate_nic()`, 25 ms).
        MacClock => "the MAC clock to stabilise",
        /// NIC access after `MAC_ACCESS_REQ` (`_iwl_trans_pcie_grab_nic_access()`, 15 ms).
        NicAccess => "MAC access (NIC awake)",
        /// The bus master to stop (`iwl_pcie_apm_stop_master()`, 100 µs).
        MasterDisabled => "the bus master to stop",
        /// The alive notification (`MVM_UCODE_ALIVE_TIMEOUT`, 2 s).
        Alive => "the firmware's alive notification",
        /// A host command's response (`HOST_COMPLETE_TIMEOUT`, 2 s).
        Command { opcode: u8, group: u8 } => "the response to host command {group:#04x}.{opcode:#04x}",
        /// RX DMA to go idle (`iwl_pcie_rx_stop()`, 1 ms).
        RxDmaIdle => "RX DMA to go idle",
        /// The firmware reset handshake (`FW_RESET_TIMEOUT`, 200 ms).
        ResetHandshake => "the firmware reset handshake",
        /// A forced NMI to be reported (`IWL_TRANS_NMI_TIMEOUT`, 250 ms).
        Nmi => "the firmware to report the forced NMI",
        /// The image loader on integrated AX210 (`iwl_pcie_spin_for_iml()`, 100 ms).
        Iml => "the image loader (IML) to finish",
        /// The ROM to accept ownership again after a reset
        /// (`iwl_pcie_prepare_card_hw()`'s loop).
        PrepareCard => "the NIC to be released by the ME",
        /// A firmware chunk to be pushed through the FH service channel
        /// (`iwl_pcie_load_firmware_chunk()`, 5 s).
        FwChunk { section: u8 } => "the FH to load firmware section {section}",
        /// The TX DMA channels to go idle (`iwl_pcie_tx_stop_fh()`, 5 ms).
        TxDmaIdle => "TX DMA to go idle",
        /// The initialization firmware to calibrate the radio
        /// (`MVM_UCODE_CALIB_TIMEOUT`, 2 s).
        Calibration => "the radio's calibration",
        /// Flushed TX queues to drain (`IWL_FLUSH_WAIT_MS`, 2 s).
        TxEmpty => "the TX queues to drain",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the device requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A DMA region straddles a 4 GiB line (`iwl_txq_crosses_4g_boundary()`).
        Crosses4G { addr: u64, len: u32 } => "DMA region {addr:#x}+{len:#x} crosses a 4 GiB boundary",
        /// A queue size that is not a power of two in the allowed range.
        QueueSize { size: u32, min: u32, max: u32 } => "queue size {size} not a power of two in {min}..={max}",
        /// A command whose copied part exceeds `TFD_MAX_PAYLOAD_SIZE`.
        CommandTooLarge { len: usize, max: usize } => "command of {len} bytes, at most {max} are copied",
        /// More buffers than a TFD holds.
        TooManyTbs => "too many transfer buffers for one TFD",
        /// An operation not legal in the controller's current state.
        State => "operation not legal in the current state",
        /// The firmware file was refused.
        Firmware(TlvError) => "firmware file: {}",
        /// The image has no sections, or more per part than a DRAM map holds.
        Image { lmac: u16, umac: u16, paging: u16 } => "image with {lmac} LMAC, {umac} UMAC, {paging} paging sections",
        /// The AX210+ boot needs an image loader the file lacks.
        NoIml => "firmware file has no image loader (IML)",
        /// A TX queue state whose indices no queue of its size can be in.
        QueueState => "queue state indices out of range",
        /// An RB id outside the pool.
        RbId(u16) => "receive buffer id {} outside the pool",
        /// Memory the gen1 DMA (36 address bits, `IWL_TX_DMA_MASK`) cannot reach.
        AddressBits { addr: u64, bits: u8 } => "DMA address {addr:#x} beyond {bits} bits",
        /// A frame length the gen1 byte-count table cannot hold.
        ByteCount { len: u16 } => "frame of {len} bytes overflows the byte-count entry",
        /// The gen1 scheduler's byte-count tables were not given
        /// ([`Controller::set_byte_count_tables`](crate::ctrl::Controller::set_byte_count_tables)).
        NoByteCountTables => "no scheduler byte-count tables",
        /// The paging image does not match its `PAGING` TLV (`iwl_fill_paging_mem()`).
        Paging { size: u32 } => "paging image does not fill {size} bytes",
        /// A hardware TX queue number not available for data.
        TxQueue(u16) => "TX queue {} not available",
        /// A scan of more channels or longer elements than a request holds.
        Scan => "scan request too large",
    }

    /// What this transport does not drive.
    pub enum Unsupported {
        /// A family whose firmware is section-loaded or whose RX is
        /// single-queue (7000, 8000; 9000's gen1 TX): attach and the
        /// register paths work, `start_fw` does not.
        Family(Family) => "the {} family's firmware load",
        /// An alive notification this decoder does not know.
        Alive(BadAlive) => "{}",
        /// A TX queue allocation command version Linux refuses.
        QueueAllocVersion(u8) => "TX queue allocation command version {}",
        /// Firmware whose commands are laid out in a way the op mode does
        /// not write: an API (else a capability) bit that is missing or
        /// unknown.
        Layout { api: bool, bit: u32 } => "firmware with other commands (api {api}, bit {bit})",
    }

    /// What the NIC or its firmware reported.
    pub enum Fault {
        /// `CSR_HW_REV` read all ones at attach ("HW_REV=0xFFFFFFFF, PCI issues?").
        NoHwRev => "HW_REV reads 0xFFFFFFFF",
        /// The hardware RF-kill switch is on (`-ERFKILL`).
        RfKill => "radio disabled by the hardware RF-kill switch",
        /// The ME owns the NIC (`CSR_HW_IF_CONFIG_REG.ME_OWN`, `-EBUSY`).
        MeOwned => "the NIC is owned by the ME (CSME)",
        /// The persistence bit is write-protected (`-EPERM`).
        Persistence => "cannot clear the persistence bit",
        /// The alive notification carried a bad status.
        AliveStatus { status: u16 } => "firmware alive status {status:#06x}",
        /// The firmware reported an error (`SW_ERR`, `FH_ERR`, `HW_ERR`, a
        /// TOP fatal error); [`FwError`] says which.
        FwError(FwError) => "firmware error: {}",
        /// The command queue has no free slot (`IWL_ERR_TYPE_CMD_QUEUE_FULL`).
        CmdQueueFull => "no space in command queue",
        /// The device returned an RB id it does not own ("Invalid rxb from HW").
        BadRb(u16) => "invalid receive buffer {} from the device",
        /// The firmware answered a command with a response longer than the
        /// caller's buffer.
        ResponseTooLong { len: u32, have: usize } => "response of {len} bytes, buffer holds {have}",
        /// The chip got too hot (`CT_KILL`).
        CtKill => "critical temperature: the NIC stopped itself",
        /// The device's memory has no such part, or could not be read.
        Nvm(&'static str) => "device memory: {}",
        /// A calibration result the op mode could not keep.
        Calibration => "unexpected calibration result",
        /// A command was answered with a bad status.
        Status { opcode: u8, status: u32 } => "command {opcode:#04x} answered with status {status:#x}",
        /// The firmware does not take a command (`REPLY_ERROR`).
        Refused { opcode: u8 } => "command {opcode:#04x} refused",
    }
}

/// Where a firmware failure was signalled (`iwl_pcie_irq_handler()`,
/// `iwl_pcie_irq_msix_handler()`): what `IWL_ERR_TYPE_*` Linux records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// `SW_ERR`: the firmware asserted (`IWL_ERR_TYPE_IRQ`).
    SwError,
    /// `FH_ERR` (MSI-X): a flow-handler error.
    FhError,
    /// `HW_ERR`: a DMA hardware error.
    HwError,
    /// `TOP_FATAL_ERR` (Bz and later): the TOP crashed; a TOP reset is
    /// requested.
    TopFatal,
    /// A host command timed out (`IWL_ERR_TYPE_CMD_QUEUE_FULL` /
    /// the sync-command timeout path).
    CommandTimeout,
}

impl core::fmt::Display for FwError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            FwError::SwError => "microcode SW error",
            FwError::FhError => "flow handler error",
            FwError::HwError => "hardware error",
            FwError::TopFatal => "TOP fatal error",
            FwError::CommandTimeout => "host command timeout",
        })
    }
}

impl From<TlvError> for Error {
    fn from(e: TlvError) -> Self {
        Invalid::Firmware(e).into()
    }
}

impl From<BadAlive> for Error {
    fn from(e: BadAlive) -> Self {
        Unsupported::Alive(e).into()
    }
}

impl From<hw::RingError> for Invalid {
    fn from(e: hw::RingError) -> Self {
        match e {
            hw::RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            hw::RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}
