//! What a wait was for, what a caller got wrong, what is not here, and what
//! the hardware or its firmware reported.
hw::errors! {
    /// Wait labels. Each rung of the bring-up ladder has its own.
    pub enum Wait {
        /// `prepare`: the resource controller to wake.
        RsccWake => "the resource controller to wake",
        /// `prepare`: its wake sequence to end.
        RsccSequence => "the resource controller's wake sequence",
        /// `start_gmu`: the firmware to say it runs.
        GmuBoot => "the GMU firmware to boot",
        /// `start_gmu`: the firmware to take the message queues.
        HfiInit => "the GMU to take the message queues",
        /// Any message: its acknowledgement.
        Ack => "the GMU to acknowledge a message",
        /// `announce_scheduled`: the firmware to ask for something or be done.
        Start => "the GMU to start scheduling",
        /// `wake` and `stop`: the core to have power.
        Oob => "the GMU to power the core",
        /// `boot`: `CP_ME_INIT` consumed and the core idle.
        Boot => "the microcode to initialise",
        /// `leave_secure`: `CP_SET_SECURE_MODE` consumed and the core idle.
        Secure => "the command processor to leave secure mode",
        /// `leave_secure`: clock gating settings to reach the slices.
        Gating => "the clock gating settings to load",
        /// `first_fence`: the first fence of the ring.
        Fence => "the first fence",
        /// `Queue::flush`: the GMU to let the write pointer through.
        Doorbell => "the write pointer to be accepted",
        /// `Rings::drive`: the GMU to let a register of the change through.
        Switch => "the change of rings to be accepted",
        /// `Rings::drive`: the GMU to be done with waking the core.
        Active => "the GMU to have the core running",
        /// `stop`: the ring to run dry and the core to go idle.
        Drain => "the core to go idle",
        /// `slumber`: the core to collapse.
        LowestIdle => "the GMU to reach its lowest idle level",
        /// `slumber`: power votes on their way.
        Votes => "outstanding power votes",
        /// `slumber`: the GMU itself.
        GmuIdle => "the GMU to go idle",
        /// `slumber` and `sleep`: the resource controller.
        RsccSleep => "the resource controller to sleep",
        /// `slumber`: no new requests on the bus.
        ClientHalt => "the bus to refuse new requests",
        /// `slumber` and `suspend`: outstanding requests drained.
        ArbHalt => "the bus to drain",
        /// `suspend`: what the core left on the bus.
        Reinit => "the bus to drop the core's requests",
    }
    /// Request errors. Nothing has changed when one is returned.
    pub enum Invalid {
        /// Not possible in this lifecycle state.
        State => "wrong lifecycle state",
        /// The registers have no power.
        Asleep => "the GPU is powered down",
        /// The queue already tracks as many submissions as it can.
        Full => "the queue is full",
        /// Work is outstanding.
        Busy => "work is outstanding",
        /// Submissions wait to be replayed after a recovery.
        Replay => "submissions wait for replay",
        /// Every place for a context is taken.
        Contexts => "no place for another context",
        /// A context that has been closed, or belongs elsewhere.
        Context => "no such context",
        /// The firmware does not know the context (yet), or is to forget it.
        Unregistered => "the context is not registered",
        /// Too many things to wait for.
        Dependencies { have: usize, max: usize } => "waits for {have} others, at most {max}",
        /// Work that was never submitted, or is another context's.
        Point => "no such point",
        /// A context's fences have to be for later and later points.
        Order => "the context has a fence for this point or a later one",
        /// More than 15, or no ring for it.
        Priority(u8) => "no priority {}",
        /// More streams than a submission may have.
        Streams { have: usize, max: usize } => "{have} streams, at most {max}",
        /// An empty, misaligned, oversized or unaddressable stream.
        Stream { va: u64 } => "bad command stream at {va:#x}",
        /// A buffer that is too small or not page aligned.
        Buffer { need: usize, have: usize } => "need {need} bytes, page aligned, have {have}",
        /// Not a GMU firmware image: the block at this byte is wrong.
        Firmware { at: usize } => "malformed GMU firmware at byte {at}",
        /// The GMU firmware needs memory here that was not given.
        Region { va: u32, len: u32 } => "no memory for the GMU at {va:#x}, {len:#x} bytes",
        /// Not a microcode image.
        Image => "malformed microcode image",
        /// No voltage of a rail satisfies a level.
        Corner { level: u16 } => "no rail step reaches corner {level}",
        /// More levels, or none, than a message can carry.
        Levels { have: usize, max: usize } => "{have} levels, need 1 to {max}",
        /// No such operating point.
        Level(u8) => "no operating point {}",
        /// The globals are misaligned or behind the on-chip memory.
        Globals { base: u64 } => "globals cannot be at {base:#x}",
        /// The bank bit is outside 13 to 20.
        BankBit(u8) => "highest bank bit {} is out of range",
    }
    /// What this version refuses.
    pub enum Unsupported {
        /// The firmware does not know a message this driver needs.
        Message { id: u8 } => "the GMU firmware does not know message {id}",
        /// There was no memory for hardware fences, or the firmware does not
        /// know them.
        Fences => "no hardware fences",
    }
    /// Device faults.
    pub enum Fault {
        /// `prepare`: the fuses leave no slice.
        Slices { mask: u32 } => "no usable slice in {mask:#x}",
        /// The secure world refused to set its registers.
        SecureRegisters => "secure world refused the limiter registers",
        /// The caller could not hold memory bandwidth for the GMU.
        Bandwidth => "no memory bandwidth for the GMU",
        /// The caller could not open the context bank to the GPU.
        Aperture => "secure world refused the context bank aperture",
        /// The caller could not load the zap image.
        Zap => "secure world refused the zap image",
        /// The GMU firmware has failed and waits for a reset
        /// (`GMUCX_CM3_FW_INIT_RESULT`).
        GmuReset { status: u32 } => "GMU firmware failed, status {status:#x}",
        /// The GMU firmware reported an error (`F2H_MSG_ERR`).
        GmuError { code: u32 } => "GMU firmware error {code:#x}",
        /// The GMU refused a message.
        Refused { id: u8, result: u32, error: u32 } => "GMU refused message {id}: result {result:#x}, error {error}",
        /// The firmware wants memory that cannot be had, or makes no sense.
        Memory { kind: u32 } => "no memory of kind {kind} for the GMU",
        /// It does not stop asking for things.
        Demands => "the GMU does not stop asking",
        /// A context broke the GPU (`F2H_MSG_CONTEXT_BAD`).
        Context { error: u32 } => "GMU reports error {error} of a context",
        /// The firmware asks about a wait that never was.
        Wait { number: u32 } => "GMU asks about unknown wait {number}",
        /// A message queue holds something impossible, or is full.
        MessageQueue { index: u32 } => "GMU message queue is broken at {index:#x}",
        /// The core has no power where the ladder left it on.
        CoreOff { status: u32 } => "the core has no power, status {status:#x}",
        /// The command processor does not change to this ring.
        Preemption { level: u8 } => "the GPU is stuck on its way to ring {level}",
        /// The command processor reported an error while booting
        /// (`CP_INTERRUPT_STATUS_GLOBAL`).
        Microcode { status: u32 } => "command processor error {status:#x} during boot",
    }
}
