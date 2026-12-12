//! What a crashed IPC3 firmware leaves in its exception window
//! (`include/sound/sof/{header,xtensa,trace}.h`, `hda_dsp_get_registers()`,
//! `xtensa/core.c`): the Xtensa register dump, the panic info (file and
//! line), and the stack after it.
//!
//! ```text
//! dsp_oops_offset:            struct sof_ipc_dsp_oops_xtensa  (arch_hdr.totalsize bytes)
//! + totalsize:                struct sof_ipc_panic_info       (44 bytes)
//! + totalsize + 44:           u32 stack[HDA_DSP_STACK_DUMP_SIZE]
//! ```

use core::fmt;

use hw::bytes::ByteSource;

/// `EXCEPT_MAX_HDR_SIZE`: a larger `totalsize` means the dump is bogus.
pub const EXCEPT_MAX_HDR_SIZE: u32 = 0x400;
/// `HDA_DSP_STACK_DUMP_SIZE`: the stack words read.
pub const STACK_WORDS: usize = 32;
/// `sizeof(struct sof_ipc_dsp_oops_xtensa)` without the AR registers.
pub const XTENSA_OOPS_SIZE: usize = 124;
/// `sizeof(struct sof_ipc_panic_info)`.
pub const PANIC_INFO_SIZE: usize = 44;
/// `SOF_TRACE_FILENAME_SIZE`.
pub const FILENAME_SIZE: usize = 32;

/// `struct sof_ipc_dsp_oops_xtensa` (the AR array is not read, as in Linux).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct XtensaOops {
    /// `arch_hdr.arch`.
    pub arch: u32,
    /// `arch_hdr.totalsize`: the dump's size; the panic info follows it.
    pub totalsize: u32,
    /// `plat_hdr.stackptr`.
    pub stackptr: u32,
    /// `EXCCAUSE`.
    pub exccause: u32,
    /// `EXCVADDR`.
    pub excvaddr: u32,
    /// `PS`.
    pub ps: u32,
    /// `EPC1..EPC7`.
    pub epc: [u32; 7],
    /// `EPS2..EPS7`.
    pub eps: [u32; 6],
    /// `DEPC`.
    pub depc: u32,
    /// `INTENABLE`.
    pub intenable: u32,
    /// `INTERRUPT`.
    pub interrupt: u32,
    /// `SAR`.
    pub sar: u32,
    /// `DEBUGCAUSE`.
    pub debugcause: u32,
    /// `WINDOWBASE`.
    pub windowbase: u32,
    /// `WINDOWSTART`.
    pub windowstart: u32,
    /// `EXCSAVE1`.
    pub excsave1: u32,
}

impl XtensaOops {
    /// Decode from `src` at `at`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        let w = |i: usize| src.u32_at(at + 4 * i);
        let mut epc = [0; 7];
        for (i, e) in epc.iter_mut().enumerate() {
            *e = w(10 + i);
        }
        let mut eps = [0; 6];
        for (i, e) in eps.iter_mut().enumerate() {
            *e = w(17 + i);
        }
        Self {
            arch: w(0),
            totalsize: w(1),
            stackptr: w(6),
            exccause: w(7),
            excvaddr: w(8),
            ps: w(9),
            epc,
            eps,
            depc: w(23),
            intenable: w(24),
            interrupt: w(25),
            sar: w(26),
            debugcause: w(27),
            windowbase: w(28),
            windowstart: w(29),
            excsave1: w(30),
        }
    }

    /// Encode (firmware side), `XTENSA_OOPS_SIZE` bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; XTENSA_OOPS_SIZE] {
        let mut words = [0u32; XTENSA_OOPS_SIZE / 4];
        words[0] = self.arch;
        words[1] = self.totalsize;
        words[6] = self.stackptr;
        words[7] = self.exccause;
        words[8] = self.excvaddr;
        words[9] = self.ps;
        words[10..17].copy_from_slice(&self.epc);
        words[17..23].copy_from_slice(&self.eps);
        words[23] = self.depc;
        words[24] = self.intenable;
        words[25] = self.interrupt;
        words[26] = self.sar;
        words[27] = self.debugcause;
        words[28] = self.windowbase;
        words[29] = self.windowstart;
        words[30] = self.excsave1;
        let mut b = [0; XTENSA_OOPS_SIZE];
        for (c, w) in b.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            c.copy_from_slice(&w.to_le_bytes());
        }
        b
    }

    /// Is the dump's size sane (`totalsize <= EXCEPT_MAX_HDR_SIZE`)?
    #[must_use]
    pub const fn is_sane(&self) -> bool {
        self.totalsize <= EXCEPT_MAX_HDR_SIZE
    }

    /// `xtensa_exception_causes[]`: the cause's name and description.
    #[must_use]
    pub fn cause(&self) -> Option<(&'static str, &'static str)> {
        CAUSES
            .iter()
            .find(|(c, ..)| *c == self.exccause)
            .map(|(_, n, d)| (*n, *d))
    }
}

const CAUSES: &[(u32, &str, &str)] = &[
    (0, "IllegalInstructionCause", "Illegal instruction"),
    (1, "SyscallCause", "SYSCALL instruction"),
    (
        2,
        "InstructionFetchErrorCause",
        "Processor internal physical address or data error during instruction fetch",
    ),
    (
        3,
        "LoadStoreErrorCause",
        "Processor internal physical address or data error during load or store",
    ),
    (
        4,
        "Level1InterruptCause",
        "Level-1 interrupt as indicated by set level-1 bits in the INTERRUPT register",
    ),
    (
        5,
        "AllocaCause",
        "MOVSP instruction, if caller`s registers are not in the register file",
    ),
    (
        6,
        "IntegerDivideByZeroCause",
        "QUOS: QUOU, REMS: or REMU divisor operand is zero",
    ),
    (
        8,
        "PrivilegedCause",
        "Attempt to execute a privileged operation when CRING ? 0",
    ),
    (
        9,
        "LoadStoreAlignmentCause",
        "Load or store to an unaligned address",
    ),
    (
        12,
        "InstrPIFDataErrorCause",
        "PIF data error during instruction fetch",
    ),
    (
        13,
        "LoadStorePIFDataErrorCause",
        "Synchronous PIF data error during LoadStore access",
    ),
    (
        14,
        "InstrPIFAddrErrorCause",
        "PIF address error during instruction fetch",
    ),
    (
        15,
        "LoadStorePIFAddrErrorCause",
        "Synchronous PIF address error during LoadStore access",
    ),
    (
        16,
        "InstTLBMissCause",
        "Error during Instruction TLB refill",
    ),
    (
        17,
        "InstTLBMultiHitCause",
        "Multiple instruction TLB entries matched",
    ),
    (
        18,
        "InstFetchPrivilegeCause",
        "An instruction fetch referenced a virtual address at a ring level less than CRING",
    ),
    (
        20,
        "InstFetchProhibitedCause",
        "An instruction fetch referenced a page mapped with an attribute that does not permit instruction fetch",
    ),
    (
        24,
        "LoadStoreTLBMissCause",
        "Error during TLB refill for a load or store",
    ),
    (
        25,
        "LoadStoreTLBMultiHitCause",
        "Multiple TLB entries matched for a load or store",
    ),
    (
        26,
        "LoadStorePrivilegeCause",
        "A load or store referenced a virtual address at a ring level less than CRING",
    ),
    (
        28,
        "LoadProhibitedCause",
        "A load referenced a page mapped with an attribute that does not permit loads",
    ),
    (
        32,
        "Coprocessor0Disabled",
        "Coprocessor 0 instruction when cp0 disabled",
    ),
    (
        33,
        "Coprocessor1Disabled",
        "Coprocessor 1 instruction when cp1 disabled",
    ),
    (
        34,
        "Coprocessor2Disabled",
        "Coprocessor 2 instruction when cp2 disabled",
    ),
    (
        35,
        "Coprocessor3Disabled",
        "Coprocessor 3 instruction when cp3 disabled",
    ),
    (
        36,
        "Coprocessor4Disabled",
        "Coprocessor 4 instruction when cp4 disabled",
    ),
    (
        37,
        "Coprocessor5Disabled",
        "Coprocessor 5 instruction when cp5 disabled",
    ),
    (
        38,
        "Coprocessor6Disabled",
        "Coprocessor 6 instruction when cp6 disabled",
    ),
    (
        39,
        "Coprocessor7Disabled",
        "Coprocessor 7 instruction when cp7 disabled",
    ),
];

/// `struct sof_ipc_panic_info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PanicInfo {
    /// `SOF_IPC_PANIC_*`.
    pub code: u32,
    /// The source file (not NUL-terminated when full).
    pub filename: [u8; FILENAME_SIZE],
    /// The line.
    pub linenum: u32,
}

impl PanicInfo {
    /// Decode from `src` at `at`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        let mut filename = [0; FILENAME_SIZE];
        src.read_into(at + 8, &mut filename);
        Self {
            code: src.u32_at(at + 4),
            filename,
            linenum: src.u32_at(at + 40),
        }
    }

    /// Encode (firmware side).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; PANIC_INFO_SIZE] {
        let mut b = [0; PANIC_INFO_SIZE];
        b[..4].copy_from_slice(&(PANIC_INFO_SIZE as u32).to_le_bytes());
        b[4..8].copy_from_slice(&self.code.to_le_bytes());
        b[8..40].copy_from_slice(&self.filename);
        b[40..44].copy_from_slice(&self.linenum.to_le_bytes());
        b
    }

    /// The file name up to its first NUL (lossy on bad UTF-8).
    #[must_use]
    pub fn file(&self) -> &str {
        let n = self
            .filename
            .iter()
            .position(|&c| c == 0)
            .unwrap_or(FILENAME_SIZE);
        core::str::from_utf8(&self.filename[..n]).unwrap_or("?")
    }
}

impl fmt::Display for PanicInfo {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "panic {:#010x} at {}:{}",
            self.code,
            self.file(),
            self.linenum
        )
    }
}

impl fmt::Display for XtensaOops {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some((name, desc)) = self.cause() {
            write!(f, "{name}: {desc}; ")?;
        }
        write!(
            f,
            "EXCCAUSE {:#010x} EXCVADDR {:#010x} PS {:#010x} SAR {:#010x} EPC1 {:#010x} DEPC {:#010x} stack {:#010x}",
            self.exccause, self.excvaddr, self.ps, self.sar, self.epc[0], self.depc, self.stackptr
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn roundtrips_and_text() {
        let o = XtensaOops {
            arch: 0x1234,
            totalsize: XTENSA_OOPS_SIZE as u32,
            stackptr: 0xbe00_0000,
            exccause: 9,
            excvaddr: 0xdead,
            ps: 0x20,
            epc: [1, 2, 3, 4, 5, 6, 7],
            eps: [8, 9, 10, 11, 12, 13],
            depc: 14,
            intenable: 15,
            interrupt: 16,
            sar: 17,
            debugcause: 18,
            windowbase: 19,
            windowstart: 20,
            excsave1: 21,
        };
        assert_eq!(XtensaOops::read(&o.to_bytes()[..], 0), o);
        assert!(o.is_sane());
        assert_eq!(o.cause().unwrap().0, "LoadStoreAlignmentCause");
        let mut name = [0; 32];
        name[..9].copy_from_slice(b"ipc/ipc.c");
        let p = PanicInfo {
            code: 0x0dea_d002,
            filename: name,
            linenum: 412,
        };
        assert_eq!(PanicInfo::read(&p.to_bytes()[..], 0), p);
        assert_eq!(std::format!("{p}"), "panic 0x0dead002 at ipc/ipc.c:412");
    }

    proptest! {
        #[test]
        fn decoding_any_bytes_is_total(b in proptest::collection::vec(any::<u8>(), XTENSA_OOPS_SIZE + PANIC_INFO_SIZE)) {
            let o = XtensaOops::read(&b[..], 0);
            let p = PanicInfo::read(&b[..], XTENSA_OOPS_SIZE);
            let _ = std::format!("{o} {p}");
            prop_assert_eq!(XtensaOops::read(&o.to_bytes()[..], 0), o);
        }
    }
}
