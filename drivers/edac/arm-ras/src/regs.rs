//! Arm RAS. Linux arch/arm64/include/asm/sysreg.h and Google system-regs.h.
use arm_sysreg::Register;
/// Number of error record selectors.
pub const ERRIDR_EL1: Register = Register::s3(0, 5, 3, 0).unwrap();
/// Error record selector.
pub const ERRSELR_EL1: Register = Register::s3(0, 5, 3, 1).unwrap();
/// Selected error record control.
pub const ERXCTLR_EL1: Register = Register::s3(0, 5, 4, 1).unwrap();
/// Selected error record status.
pub const ERXSTATUS_EL1: Register = Register::s3(0, 5, 4, 2).unwrap();
/// Address associated with the selected fault.
pub const ERXADDR_EL1: Register = Register::s3(0, 5, 4, 3).unwrap();
/// First implementation-defined error word.
pub const ERXMISC0_EL1: Register = Register::s3(0, 5, 5, 0).unwrap();
/// Second implementation-defined error word.
pub const ERXMISC1_EL1: Register = Register::s3(0, 5, 5, 1).unwrap();
/// Kryo set_errxctlr_el1.
pub const KRYO_CONTROL: u64 = 0x10f;
/// Kryo set_errxmisc_overflow, preload both counters.
pub const KRYO_OVERFLOW: u64 = 0x7f7f_0000_0000;
hw::bitfield! {
    /// ERXSTATUS_EL1 on the selected record.
    pub struct Status(u64){
        /// Primary error code.
        SERR:[0..8],
        /// Implementation-defined error code.
        IERR:[8..16],
        /// Critical error indicator.
        CI:[19],
        /// Uncorrected error type.
        UET:[20..22],
        /// Poison.
        PN:[22],
        /// Deferred.
        DE:[23],
        /// Corrected error type.
        CE:[24..26],
        /// Miscellaneous registers valid.
        MV:[26],
        /// Multiple errors recorded.
        OF:[27],
        /// Reported by external abort.
        ER:[28],
        /// Uncorrected.
        UE:[29],
        /// Record valid.
        VALID:[30],
        /// Address valid.
        AV:[31],
    }
}
