//! I²C, routing and call order failures.
hw::errors! {
    /// Cleanup diagnostics.
    pub enum Wait{
        /// The AUX switches could not be opened after a failed connection.
        Aux=>"open AUX switches",
    }
    /// Invalid setup or call order.
    pub enum Invalid{
        /// A non-reserved 7-bit address is required.
        Address=>"invalid switch address",
        /// The switch is not started, or the operation needs a cable that
        /// is not attached.
        State=>"operation not available in this state",
        /// The pins are in use by another kind of cable.
        Conflict=>"connector pins already routed elsewhere",
    }
    /// Hardware failures.
    pub enum Fault{
        /// The adapter or the switch failed a transfer.
        Bus(i2c::ErrorKind)=>"switch I²C {:?}",
        /// The AUX switches do not report the requested orientation.
        Aux{got:u8}=>"AUX switch status {got:#x}",
    }
}
