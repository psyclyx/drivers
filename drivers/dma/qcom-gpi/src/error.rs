//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Transfer channel command.
        Channel => "Transfer channel command",
        /// Event ring command.
        Event => "Event ring command",
        /// Paired serial data transfer.
        Transaction => "Paired serial data transfer",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation in wrong lifecycle stage.
        State => "Operation in wrong lifecycle stage",
        /// Queued under an earlier allocation or retained pause.
        Stale => "Stale GPI interrupt snapshot",
        /// Invalid serial engine index.
        Engine => "Invalid serial engine index",
        /// Ring size, alignment or DMA address.
        Ring => "Ring size, alignment or DMA address",
        /// Overlapping DMA memory.
        Alias => "Overlapping DMA memory",
        /// Invalid serial operation or mode.
        Command => "Invalid serial operation or mode",
        /// Payload length or address.
        Length => "Payload length or address",
        /// Clock selector or divider.
        Clock => "Clock selector or divider",
        /// Protocol does not match channel assignment.
        Protocol => "Protocol does not match channel assignment",
        /// Previous transaction incomplete.
        Pending => "Previous transaction incomplete",
        /// Invalid queue snapshot.
        Snapshot => "Invalid queue snapshot",
        /// Unbalanced sequencer lock.
        Lock => "Unbalanced sequencer lock",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unusable execution environment.
        Instance => "Unusable execution environment",
        /// Unsupported serial word width.
        Width => "Unsupported serial word width",
    }
    /// Device faults.
    pub enum Fault {
        /// Stable configuration did not read back.
        Write(usize) => "GPI register {:#x} rejected a write",
        /// Unexpected command state.
        State(u8) => "unexpected GPI channel state {:#x}",
        /// Global GPI fault.
        Global(u32) => "GPI error log {:#x}",
        /// General interrupt.
        General(u32) => "GPII general status {:#x}",
        /// Malformed device cursor.
        Cursor(u32) => "invalid event cursor {:#x}",
        /// Malformed event.
        Event(u32) => "bad GPI event word {:#x}",
        /// Completion outside outstanding descriptor range.
        Mismatch => "Completion outside outstanding descriptor range",
        /// Incorrect completion length.
        Count => "Incorrect completion length",
        /// Unexpected QUP status.
        Notification(u32) => "QUP notification {:#x}",
        /// Serial engine error.
        Transfer(u16) => "GPI serial status {:#x}",
    }
}
