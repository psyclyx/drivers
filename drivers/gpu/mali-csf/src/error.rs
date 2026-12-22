//! What can go wrong with a call. What goes wrong with GPU work is a
//! [`gpu::Fault`] instead.

use crate::wire::image::Malformed;

hw::errors! {
    /// What a bounded wait was for.
    pub enum Wait {
        /// `RESET_COMPLETED` after a soft reset.
        Reset => "the soft reset",
        /// `RESET_COMPLETED` after a hard reset.
        HardReset => "the hard reset",
        /// Every L2 group ready.
        L2On => "L2 to power on",
        /// No L2 group ready or in transition.
        L2Off => "L2 to power off",
        /// `CLEAN_CACHES_COMPLETED`.
        Flush => "the cache flush",
        /// An address space slot to finish its command.
        AsCommand => "the MMU command",
        /// Shader cores to finish power transitions (GPU2019_3901).
        CoreTransition => "shader core power transitions",
        /// The firmware's first `GLOBAL_IF`.
        Boot => "the firmware to boot",
        /// The firmware to take over the global configuration.
        GlobalInit => "the global configuration to be acknowledged",
        /// The firmware to answer a ping.
        Ping => "the firmware to answer a ping",
        /// `MCU_STATUS` to say halted.
        Halt => "the firmware to halt",
        /// `MCU_STATUS` to say disabled.
        McuOff => "the MCU to stop",
        /// A group to start, resume, suspend or terminate.
        GroupState => "a group to change state",
    }
    /// Requests that make no sense now or at all.
    pub enum Invalid {
        /// The registers may not be touched: the GPU has no power.
        Asleep => "the GPU is powered down",
        /// Not possible in this lifecycle state.
        State => "wrong lifecycle state",
        /// Recovery is needed first.
        Failed => "the GPU needs recovery",
        /// The firmware image is broken.
        Image(Malformed) => "firmware image: {:?}",
        /// Not the image the driver was started with.
        OtherImage => "a different firmware image than before",
        /// A donated buffer is too small or not page aligned.
        Memory { need: u64, have: u64 } => "need {need} bytes, page aligned, have {have}",
        /// A page table request was refused.
        Table(iommu::arm::tree::Invalid) => "page tables: {:?}",
        /// A page attribute that does not fit its field.
        Attributes => "page attributes",
        /// An address space that faulted. Make a new one.
        SpaceFaulted => "the address space has faulted",
        /// Groups still use the address space.
        SpaceBusy => "the address space is in use",
        /// A handle that names no group, or no longer.
        Handle => "stale group handle",
        /// The group has ended, see its report. Remove it.
        GroupOver => "the group has ended",
        /// No room for another group.
        Groups => "too many groups",
        /// Queue parameters the hardware cannot take.
        Queue => "queue parameters",
        /// A heap chunk or limit the hardware cannot take.
        Heap => "heap parameters",
        /// No space in the ring for the job.
        RingFull => "the ring is full",
    }
    /// What the device or this driver cannot do.
    pub enum Unsupported {
        /// Not architecture 11.
        Architecture(u32) => "GPU architecture {}",
        /// An architecture 11 product without a row.
        Product(u32) => "GPU product {}",
        /// Address widths outside what the page tables cover.
        AddressWidth(u32) => "{} address bits",
        /// The firmware speaks an interface this driver does not.
        Interface(u32) => "firmware interface {:#x}",
    }
    /// What the device reported.
    pub enum Fault {
        /// The firmware died. Its status word.
        Firmware(u32) => "the firmware stopped with status {:#x}",
        /// The firmware describes an interface that cannot be right.
        Interface(crate::fw::Broken) => "the firmware interface is broken: {:?}",
        /// Protected mode, which this driver never asks for, is on or
        /// faulted.
        ProtectedMode => "the GPU is in protected mode",
        /// The hardware reported a fault that only a reset clears.
        Bus(u32) => "GPU fault status {:#x}",
        /// A queue hit an error only a reset clears, or the firmware did.
        Unrecoverable(u32) => "unrecoverable queue error {:#x}",
        /// A group slot reports a state nobody asked for.
        GroupState(u32) => "a group slot is in state {}",
    }
}

impl From<Malformed> for Error {
    fn from(e: Malformed) -> Self {
        Self::Invalid(Invalid::Image(e))
    }
}
