//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Mailbox response.
        Response => "Mailbox response",
        /// Previous mailbox delivery.
        Space => "Previous mailbox delivery",
    }
    /// Request errors.
    pub enum Invalid {
        /// Empty channel mask or ambiguous payload destination.
        Channel => "Empty channel mask or ambiguous payload destination",
        /// Mailbox register count.
        Length => "Mailbox register count",
    }
}
