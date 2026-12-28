//! Controller errors and wait labels.
use scmi::Refusal;
hw::errors! {
    /// What the driver waits for.
    pub enum Wait {
        /// The processor still has the channel, after an earlier timeout.
        Free => "the SCMI channel to become free",
        /// The reply.
        Reply => "the SCMI reply",
        /// The firmware is done changing the counters.
        Counters => "steady telemetry counters",
    }
    /// Request errors.
    pub enum Invalid {
        /// The request does not fit the shared memory.
        Request(usize) => "SCMI request of {} words",
        /// A value of the vendor protocol is too long or no whole words.
        Value(usize) => "SCMI value of {} bytes",
        /// The pause between two looks is zero.
        Timing => "SCMI wait without a pause",
        /// Call `start` first.
        State => "SCMI protocol not started",
        /// No such mailbox channel.
        Channel(u8) => "mailbox channel {}",
        /// No such domain.
        Domain(u32) => "no performance domain {}",
        /// The domain does not take this request.
        ReadOnly(u32) => "performance domain {} is read-only",
        /// No such telemetry counter.
        Counter(u32) => "no telemetry counter {}",
        /// No such monitor, or none for this client.
        Monitor(u32) => "no memory monitor {}",
        /// A cache partition needs a portion.
        Portions => "cache partition without a portion",
        /// Both limits zero, or the lowest above the highest.
        Limits => "performance limits",
        /// The frequency map is empty or has over 14 rows.
        Map(usize) => "frequency map of {} rows",
        /// The fast channel has another size or doorbell width.
        FastChannel => "fast channel layout",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Another protocol version.
        Version(u32) => "SCMI protocol version {:#x}",
        /// The client of the system cache does not have this monitor.
        Monitor(u16) => "no such monitor for cache client {}",
    }
    /// Failures of the processor.
    pub enum Fault {
        /// It refused the command.
        Refused(Refusal) => "SCMI command refused: {}",
        /// The channel reports a failed transfer.
        Channel => "SCMI channel error",
        /// The reply is shorter than its format, or longer than the memory.
        Reply => "malformed SCMI reply",
        /// It returned more levels than there is room for.
        Levels(usize) => "over {} performance levels",
        /// The log marker is out of range.
        Log(u32) => "log marker {:#x}",
    }
}
