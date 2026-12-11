//! What can go wrong, as data. A register reading all ones is
//! [`Error::Gone`]; a bounded wait that expires is [`Error::Timeout`]
//! (Linux: "failed to clear cr0", "CMD_SYNC timeout", "GBPA not responding
//! to update").

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `CR0ACK` to equal what was written to `CR0`
        /// (`arm_smmu_write_reg_sync()`).
        Cr0Ack { cr0: u32 } => "CR0ACK to acknowledge CR0 = {cr0:#x}",
        /// `IRQ_CTRLACK` to equal `IRQ_CTRL` (`arm_smmu_setup_irqs()`).
        IrqCtrlAck { irq_ctrl: u32 } => "IRQ_CTRLACK to acknowledge IRQ_CTRL = {irq_ctrl:#x}",
        /// `GBPA.Update` to clear (`arm_smmu_update_gbpa()`).
        Gbpa => "GBPA.Update to clear",
        /// The SMMU to consume a `CMD_SYNC`
        /// (`__arm_smmu_cmdq_poll_until_consumed()`).
        CmdSync => "CMDQ_CONS to pass a CMD_SYNC",
        /// Room in the command queue (`arm_smmu_cmdq_poll_until_not_full()`).
        CmdqSpace { need: u32 } => "{need} free command queue slots",
        /// A `CMD_PREFETCH_CONFIG` to be queued after an STE update (Linux
        /// issues it and ignores the result).
        Prefetch { sid: u32 } => "a configuration prefetch for StreamID {sid:#x} to be queued",
    }
    /// Arguments or buffers the driver rejected.
    pub enum Invalid {
        /// A buffer is shorter than its structure needs.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// A buffer's bus address is not aligned as the SMMU requires
        /// (queues and stream tables to their size, tables to a page).
        BufferMisaligned { align: u64 } => "buffer not aligned to {align:#x}",
        /// A StreamID beyond what the stream table covers.
        StreamId { sid: u32 } => "StreamID {sid:#x} outside the stream table",
        /// A two-level stream table has no level-2 table for this StreamID.
        NoL2Table { sid: u32 } => "no level-2 stream table for StreamID {sid:#x}",
        /// A level-2 table for this level-1 index is already installed.
        L2Exists { l1: u32 } => "level-2 stream table {l1} already installed",
        /// Every level-2 slot of the stream table is in use.
        L2SlotsFull => "no free level-2 stream table slot",
        /// A SubstreamID beyond the CD table.
        SubstreamId { ssid: u32 } => "SubstreamID {ssid:#x} outside the CD table",
        /// An input address size the page tables cannot be built for.
        Ias { ias: u8 } => "input address size {ias} bits",
        /// An output address size without a `TCR.IPS` encoding.
        Oas { oas: u8 } => "output address size {oas} bits",
        /// An ASID wider than the SMMU's (`IDR0.ASID16`).
        Asid { asid: u16 } => "ASID {asid} too wide",
        /// An address or length that is not a multiple of 4 KiB.
        Unaligned { addr: u64 } => "{addr:#x} not 4 KiB aligned",
        /// An IOVA beyond the domain's input range, or a physical address
        /// beyond its output range.
        OutOfRange { addr: u64 } => "address {addr:#x} out of range",
        /// A mapping that allows neither reads nor writes.
        NoAccess => "mapping allows neither read nor write",
        /// Part of the range is already mapped (`-EEXIST`: "We require an
        /// unmap first").
        Mapped { iova: u64 } => "IOVA {iova:#x} already mapped",
        /// Part of the range is not mapped.
        NotMapped { iova: u64 } => "IOVA {iova:#x} not mapped",
        /// The range splits a block mapping ("Unmap of a partial large
        /// IOPTE is not allowed").
        PartialBlock { iova: u64 } => "IOVA {iova:#x} would split a block mapping",
        /// The domain has no free page for a new translation table.
        NoTablePages { need: u32 } => "{need} more translation table pages needed",
        /// The command queue cannot take this many commands at once.
        TooManyCommands { n: u32 } => "{n} commands do not fit the command queue",
        /// A queue's geometry (`2^shift` entries) is out of range.
        QueueShift { shift: u8 } => "queue of 2^{shift} entries",
    }
    /// What the hardware or this driver does not offer.
    pub enum Unsupported {
        /// Neither stage 1 nor stage 2 (`IDR0.S1P`, `IDR0.S2P`): "no
        /// translation support!".
        NoTranslation => "no translation support",
        /// The AArch64 table format is missing (`IDR0.TTF`).
        TableFormat => "AArch64 table format not supported",
        /// Translation tables of the other endianness (`IDR0.TTENDIAN`).
        Endianness { ttendian: u32 } => "translation table endianness {ttendian}",
        /// `IDR1.TABLES_PRESET`/`QUEUES_PRESET`/`REL`: "embedded
        /// implementation not supported".
        Embedded => "embedded implementation (preset tables or queues)",
        /// `arm,instdata-override` without `IDR1.ATTR_PERMS_OVR`.
        InstcfgOverride => "Inst/Data attribute override not supported",
        /// No stage-1 translation (`IDR0.S1P`) for a stage-1 domain.
        NoStage1 => "no stage-1 translation",
        /// No 4 KiB translation granule (`IDR5.GRAN4K`).
        NoGranule4K => "no 4 KiB granule",
        /// The SMMU has no two-level stream tables (`IDR0.ST_LVL`).
        NoTwoLevel => "no two-level stream tables",
    }
    /// What the device reported.
    pub enum Fault {
        /// A command failed (`CMDQ_CONS.ERR`, `cerror_str[]`): illegal (1,
        /// skipped as Linux skips it), fetch abort (2) or ATC invalidation
        /// timeout (3).
        Command { opcode: u8, cerror: u8 } => "command {opcode:#x} failed with CERROR {cerror}",
        /// The command queue has no room and the SMMU is not consuming.
        CmdqFull => "command queue full",
        /// `GERROR.SFM_ERR`: "device has entered Service Failure Mode!".
        ServiceFailure => "Service Failure Mode",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use hw::Timeout;
    use hw::wait::Waited;
    use std::format;

    #[test]
    fn displays() {
        let t: Error = Waited::TimedOut {
            what: Wait::CmdSync,
            timeout: Timeout::new(Duration::from_secs(1)),
        }
        .into();
        assert!(format!("{t}").contains("CMD_SYNC"));
        assert_eq!(Error::from(Waited::Gone { what: Wait::Gbpa }), Error::Gone);
        assert!(
            format!(
                "{}",
                Error::from(Fault::Command {
                    opcode: 0x46,
                    cerror: 1
                })
            )
            .contains("CERROR 1")
        );
        assert!(format!("{}", Error::from(Invalid::Mapped { iova: 0x1000 })).contains("0x1000"));
        assert!(format!("{}", Error::from(Unsupported::Embedded)).contains("embedded"));
    }
}
