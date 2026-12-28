//! What can go wrong, as data.

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `GITS_CTLR.Quiescent` (`its_force_quiescent`).
        Quiescent => "translation service to stop",
        /// A free entry of the command queue (`its_allocate_entry`).
        Space => "free entries of the command queue",
        /// `GITS_CREADR` to reach the last command
        /// (`its_wait_for_range_completion`).
        Commands => "commands to complete",
        /// `GICR_CTLR.RWP` after LPIs were turned off
        /// (`redist_disable_lpis`).
        LpisOff => "redistributor to turn LPIs off",
        /// `GICR_SYNCR.Busy` (`wait_for_syncr`).
        Sync => "redistributor to invalidate an LPI",
    }
    /// Arguments or an order of calls the driver rejected.
    pub enum Invalid {
        /// The controller is not in a state for this.
        State => "wrong state",
        /// A buffer is missing, too small or not aligned.
        Buffer => "buffer missing, too small or not aligned",
        /// A device whose table entry needs a page (see `Its::place`).
        Page { device: u32 } => "device {device:#x} needs a second level page",
        /// A device number past what the ITS or its table holds.
        Device { device: u32 } => "device {device:#x} is out of range",
        /// An event past the translation table of its device.
        Event { event: u32 } => "event {event} is out of range",
        /// Not an LPI, or past the property table.
        Lpi { lpi: u32 } => "{lpi} is not an LPI of the table",
        /// A CPU without a collection.
        Cpu { cpu: u16 } => "CPU {cpu} has no collection",
        /// The device or event is mapped already, is not mapped, or a
        /// dropped command left that open.
        Mapping => "device or event is not in the right state",
        /// A priority with bits that belong to the enable and group.
        Priority => "priority uses the low two bits",
    }
    /// What this hardware or driver does not offer.
    pub enum Unsupported {
        /// The redistributor has no physical LPIs (`GICR_TYPER.PLPIS`).
        Lpis => "no physical LPIs",
        /// No direct invalidation (`GICR_TYPER.DirectLPIS`).
        Direct => "no direct invalidation of LPIs",
        /// A part whose workaround is not in this crate.
        Erratum { iidr: u32 } => "ITS {iidr:#010x} needs a workaround",
    }
    /// What the hardware did wrong.
    pub enum Fault {
        /// A table register did not keep what was written
        /// (`its_setup_baser`: "doesn't stick").
        Table { index: u8 } => "table register {index} does not stick",
        /// `GICR_CTLR.EnableLPIs` cannot be cleared again.
        LpisStuck => "LPIs cannot be turned off",
    }
}
