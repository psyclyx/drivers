//! What a test chooses about the chip.

use std::time::Duration;

/// How the CP gets out of secure mode on this board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SecureExit {
    /// The zap image, then `CP_SET_SECURE_MODE 0`. The trust register is
    /// blocked.
    Zap,
    /// `RBBM_SECVID_TRUST_CNTL = 0` from the host.
    TrustRegister,
}

/// Properties of the chip and its firmware.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// The microcode file, leading dword included. The engine runs only if
    /// it finds everything after that dword at `CP_SQE_INSTR_BASE`.
    pub microcode: Vec<u32>,
    /// The way out of secure mode.
    pub secure_exit: SecureExit,
    /// Core clock while the clocks are on.
    pub core_hz: u64,
    /// Always-on counter value at time zero.
    pub counter_base: u64,
    /// Time the CP takes per packet.
    pub packet: Duration,
    /// Time SPTPRAC takes to switch.
    pub sptprac: Duration,
    /// Time each bus halt step takes to drain.
    pub halt: Duration,
    /// Time the performance counter memory takes to clear.
    pub sram_clear: Duration,
    /// Shortest valid soft reset (`a6xx_gpu_sw_reset()`).
    pub min_reset: Duration,
    /// Input address bits of the built-in [`Mmu`](crate::Mmu).
    pub address_bits: u32,
    /// Register bits this part does not have, as byte offset from the GPU
    /// base and mask. Writes to them are dropped and they read as zero.
    pub unimplemented: Vec<(usize, u32)>,
}

impl ModelConfig {
    /// Adreno 619 holi at its lowest level, with
    /// [`microcode`]`(0x207)`.
    #[must_use]
    pub fn holi() -> Self {
        Self {
            microcode: microcode(0x207),
            secure_exit: SecureExit::Zap,
            core_hz: 253_000_000,
            counter_base: 0x1234_5678,
            packet: Duration::from_micros(1),
            sptprac: Duration::from_micros(20),
            halt: Duration::from_micros(5),
            sram_clear: Duration::from_micros(3),
            min_reset: Duration::from_micros(100),
            address_bits: 39,
            unimplemented: Vec::new(),
        }
    }
}

/// An invented microcode file that carries `version` the way `a630_sqe.fw`
/// does: a leading dword to skip, then the version in the low bits of the
/// first real one. Two pages and a bit, so that a mapping of only the first
/// page is noticed.
#[must_use]
pub fn microcode(version: u32) -> Vec<u32> {
    let mut file = vec![0x0000_0001, 0x016e_e000 | (version & 0xfff)];
    file.extend((0..2100_u32).map(|i| i.wrapping_mul(0x9e37_79b9) ^ 0x5bd1_e995));
    file
}

/// Does microcode with these first dwords (after the leading one) know
/// `CP_WHERE_AM_I`? (`a6xx_ucode_check_version()`)
pub(crate) fn knows_where_am_i(body: &[u32]) -> bool {
    let word = |i: usize| body.get(i).copied().unwrap_or(0);
    let patched = word(0) & 0xf == 0xa && word(2) & 0xf >= 1;
    patched || word(0) & 0xfff >= 0x190
}

/// Something the hardware does that no driver asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// The next this many interrupt causes are never latched.
    DropInterrupts(u32),
    /// At the next `RBBM_INT_CLEAR_CMD` write, work goes on until one more
    /// interrupt cause is raised, just before the clear takes effect.
    RaceClear,
    /// Latch these `RBBM_INT_0_STATUS` bits now.
    Raise(u32),
    /// Latch these `CP_INTERRUPT_STATUS` bits and `CP_HW_ERROR` now.
    RaiseCp(u32),
    /// SPTPRAC never reports off.
    SptpracStaysOn,
    /// SPTPRAC never reports on.
    SptpracStuck,
    /// No bus halt is ever acknowledged.
    HaltStuck,
    /// The microcode never finishes `CP_ME_INIT` and raises nothing.
    MicrocodeDead,
    /// The CP stops making progress now.
    CpStuck,
    /// The performance counter clear never completes.
    SramStuck,
    /// `CP_SET_SECURE_MODE` has no effect.
    SecureStuck,
    /// GX is on but still clamped: its registers do not answer.
    GxClamped,
    /// `CP_WHERE_AM_I` stops updating memory.
    ShadowLost,
    /// Counters advance by this many ticks at every counter register read,
    /// so that the halves of a 64-bit value can tear.
    CounterStep(u32),
    /// Leave the bus.
    Gone,
}
