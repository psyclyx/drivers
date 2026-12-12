//! Everything that can go wrong, as data: `hw::Error` over this crate's
//! vocabulary. `Gone` is a BAR0 read of all ones (Linux
//! `sensor_pci_not_working()`); `Device` is a [`Fault`] the firmware
//! reported: a command it could not read ([`Delivery`]), a command it
//! failed (status and syndrome, Linux `mlx5_cmd_out_err()`), or a NIC
//! interface that is no longer the driver's.

use hw::RingError;

use crate::ctrl::State;
use crate::wire::cmd::{CmdStatus, Delivery};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `initializing` to clear before the command queue is programmed
        /// (`wait_fw_init(.., "pre-initializing")`).
        FwPreInit => "firmware pre-initialisation",
        /// `initializing` to clear after it (`wait_fw_init(.., "initializing")`).
        FwInit => "firmware initialisation",
        /// A command's ownership bit (`poll_timeout()`).
        Command { opcode: u16 } => "completion of command {opcode:#06x}",
        /// The page commands of a request or of bring-up (`give_pages()`,
        /// `reclaim_pages()`).
        Pages => "firmware page commands",
        /// The firmware to return its pages (`mlx5_reclaim_root_pages()`).
        Reclaim => "firmware to return its pages",
        /// `nic_interface` to read DISABLED after a software reset
        /// (`mlx5_error_sw_reset()`).
        NicDisabled => "NIC interface to disable",
        /// The health buffer to read something other than all ones
        /// (`mlx5_health_wait_pci_up()`).
        PciUp => "PCI reads to work again",
        /// A teardown step whose result Linux ignores.
        Teardown { opcode: u16 } => "teardown command {opcode:#06x}",
        /// A command whose result Linux ignores outside teardown
        /// (`mlx5_modify_nic_vport_mtu()` in `mlx5e_set_mtu()`).
        Ignored { opcode: u16 } => "command {opcode:#06x} (result ignored)",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A command does not fit the mailbox blocks of its slot.
        MailboxTooSmall { need: usize, have: usize } => "command needs {need} mailbox blocks, slot has {have}",
        /// A queue size outside what the device or this driver allows.
        QueueSize { log: u8, max: u8 } => "queue of 2^{log} entries, at most 2^{max}",
        /// The operation is not legal in this state.
        NotReady { state: State } => "device is {state:?}",
        /// A command is still outstanding in the slot.
        SlotBusy => "command slot busy",
        /// The HCA has not been initialised (no capabilities yet).
        NoCaps => "HCA capabilities not queried yet",
        /// No UAR page allocated yet.
        NoUar => "no UAR page allocated",
        /// A send with no buffers, or more than one WQE carries.
        Segments { count: usize } => "{count} buffers in one send",
        /// An EQ, CQ or WQ was used before the device created it.
        NotCreated => "queue not created on the device",
        /// A flow table has no free entry for another rule.
        TableFull { entries: u32 } => "flow table full ({entries} entries)",
        /// An RQT needs at least one queue and at most `2^log` entries
        /// (or more than the device takes).
        Rqt { queues: usize, log: u8 } => "RQT of 2^{log} entries over {queues} queues",
    }

    /// What this driver does not do.
    pub enum Unsupported {
        /// `cmd_interface_rev` is not [`CMD_IF_REV`](crate::regs::CMD_IF_REV).
        CmdIfRev { rev: u32 } => "command interface revision {rev}, driver speaks 5",
        /// The command queue the firmware describes cannot be used
        /// (more than 32 entries, larger than a page, or a single entry).
        CmdQueue { log_size: u8, log_stride: u8 } => "command queue 2^{log_size} x 2^{log_stride} bytes",
        /// QUERY_ISSI reports neither ISSI 0 nor 1.
        Issi { supported: u32 } => "no usable ISSI (supported {supported:#x})",
        /// The port is not Ethernet.
        PortType { port_type: u8 } => "port type {port_type} is not Ethernet",
        /// The device needs L2 headers inlined in every send WQE.
        InlineMode { mode: u8 } => "send WQEs need inline headers (mode {mode})",
    }

    /// What the device reported.
    pub enum Fault {
        /// The firmware could not take the command (`status_own >> 1`).
        Delivery { opcode: u16, status: Delivery } => "command {opcode:#06x} not delivered: {status}",
        /// The firmware failed the command (`mlx5_cmd_out_err()`).
        Command { opcode: u16, status: CmdStatus, syndrome: u32 }
            => "command {opcode:#06x} failed: status {status}, syndrome {syndrome:#x}",
        /// The firmware returned more pages than asked
        /// ("fw returned %d, driver asked %d => corruption").
        PageCount { asked: u32, got: u32 } => "firmware returned {got} pages, asked {asked}",
        /// The caller's page pool ran dry during bring-up.
        NoPages { wanted: u32 } => "page pool empty, firmware wanted {wanted} more",
        /// `nic_interface` says the function is not the driver's.
        NicInterface { state: u8 } => "NIC interface in state {state}",
        /// A completion on a work queue whose index the driver never posted.
        WqeCounter { counter: u16 } => "completion for WQE counter {counter} not outstanding",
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
