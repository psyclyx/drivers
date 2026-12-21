//! Fence validation and synchronization errors.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// State reached or producer failed.
        Signal=>"IIF fence signal",
    }
    /// Invalid caller input or lifecycle.
    pub enum Invalid{
        /// Invalid DMA table pair.
        Mapping=>"IIF DMA table mapping",
        /// No software slots or hardware fence IDs available.
        Capacity=>"IIF capacity",
        /// Malformed definition or polling policy.
        Config=>"IIF configuration",
        /// Invalid or stale fence handle.
        Fence=>"IIF stale fence",
        /// Submission or delivery already consumed or from another table.
        Token=>"IIF stale token",
        /// A producer, consumer or notification is outstanding.
        Busy=>"IIF outstanding references",
        /// Invalid or exhausted producer.
        Producer=>"IIF signaler",
        /// Repeated handle or self-dependency within one submission.
        Duplicate=>"IIF repeated command fence",
        /// Invalid timeline or synchronization point.
        Timeline=>"IIF timeline",
        /// Hardware has yet to publish a signal expected by the host.
        Pending=>"IIF signal pending",
    }
    /// Corrupt firmware state.
    pub enum Fault{
        /// Invalid shared-table encoding.
        Data=>"IIF signal data",
        /// Previously observed progress was reversed.
        Regression=>"IIF regressed signal",
    }
}
