//! The 8250 register file, named as `include/uapi/linux/serial_reg.h`
//! names it.
//!
//! An 8250-family UART has eight byte registers. Register `n` sits at
//! byte offset `n << regshift` of the port's window (`UPIO_PORT` and
//! `UPIO_MEM` use `regshift 0`; the DesignWare and most SoC blocks use
//! `regshift 2` and dword accesses, `UPIO_MEM32`). [`Regs`] is that view
//! over any [`Mmio`]: a caller hands in a `PortWindow` for the PC's COM
//! ports or a memory window for a BAR, and the driver never knows which.
//!
//! Register 0 and 1 are banked by `LCR.DLAB`: with it set they are the
//! divisor latch (`UART_DLL`, `UART_DLM`); register 2 is `IIR` when read
//! and `FCR` when written, and becomes `EFR` on 16650-class parts when
//! `LCR == 0xbf` (`UART_LCR_CONF_MODE_B`).

use hw::{Mmio, bitfield};

/// `UART_RX`: receive buffer (read, DLAB=0).
pub const UART_RX: u8 = 0;
/// `UART_TX`: transmit holding register (write, DLAB=0).
pub const UART_TX: u8 = 0;
/// `UART_IER`: interrupt enable (DLAB=0).
pub const UART_IER: u8 = 1;
/// `UART_IIR`: interrupt identification (read).
pub const UART_IIR: u8 = 2;
/// `UART_FCR`: FIFO control (write).
pub const UART_FCR: u8 = 2;
/// `UART_EFR`: extended features (16650 and later, `LCR == 0xbf`).
pub const UART_EFR: u8 = 2;
/// `UART_LCR`: line control.
pub const UART_LCR: u8 = 3;
/// `UART_MCR`: modem control.
pub const UART_MCR: u8 = 4;
/// `UART_LSR`: line status.
pub const UART_LSR: u8 = 5;
/// `UART_MSR`: modem status.
pub const UART_MSR: u8 = 6;
/// `UART_SCR`: scratch (16450 and later).
pub const UART_SCR: u8 = 7;
/// `UART_DLL`: divisor latch low (DLAB=1).
pub const UART_DLL: u8 = 0;
/// `UART_DLM`: divisor latch high (DLAB=1).
pub const UART_DLM: u8 = 1;
/// `UART_XON1`..`UART_XOFF2` (`LCR == 0xbf`, 16650-class).
pub const UART_XON1: u8 = 4;
/// `UART_XON2`.
pub const UART_XON2: u8 = 5;
/// `UART_XOFF1`.
pub const UART_XOFF1: u8 = 6;
/// `UART_XOFF2`.
pub const UART_XOFF2: u8 = 7;
/// Highest register index of the standard block.
pub const UART_REG_MAX: u8 = 7;

/// `UART_DIV_MAX`: the 16-bit divisor latch's largest value.
pub const UART_DIV_MAX: u32 = 0xffff;

/// `UART_LCR_CONF_MODE_A`: `LCR.DLAB` set, divisor latch visible.
pub const UART_LCR_CONF_MODE_A: u8 = 0x80;
/// `UART_LCR_CONF_MODE_B`: the 16650-class enhanced register bank.
pub const UART_LCR_CONF_MODE_B: u8 = 0xbf;

bitfield! {
    /// `UART_IER`: interrupt enable register.
    pub struct Ier(u8) {
        /// `UART_IER_RDI`: received data available.
        RDI: [0],
        /// `UART_IER_THRI`: transmitter holding register empty.
        THRI: [1],
        /// `UART_IER_RLSI`: receiver line status.
        RLSI: [2],
        /// `UART_IER_MSI`: modem status.
        MSI: [3],
        /// `UART_IERX_SLEEP` (16650/16750) / `UART_IER_RTOIE` (XScale, Tegra).
        SLEEP: [4],
        /// `UART_IER_NRZE` (XScale).
        NRZE: [5],
        /// `UART_IER_UUE`: UART unit enable (XScale).
        UUE: [6],
        /// `UART_IER_DMAE` (XScale).
        DMAE: [7],
    }
}

impl Ier {
    /// `UART_IER_ALL_INTR`: the four interrupt sources every 8250 has.
    pub const ALL_INTR: u8 = 0x0f;
}

bitfield! {
    /// `UART_IIR`: interrupt identification register (read of register 2).
    pub struct Iir(u8) {
        /// `UART_IIR_NO_INT`: nothing pending.
        NO_INT: [0],
        /// `UART_IIR_ID`: interrupt source (bits 3..1; `UART_IIR_MSI`,
        /// `THRI`, `RDI`, `RLSI`, `BUSY`, `RX_TIMEOUT` over bits 3..0).
        ID: [1..4],
        /// Bit 4: `UART_IIR_XOFF` (OMAP).
        XOFF: [4],
        /// `UART_IIR_64BYTE_FIFO`: 64-byte mode (16750), or `CTS_RTS_DSR` (OMAP).
        FIFO64: [5],
        /// `UART_IIR_FIFO_ENABLED`: FIFO enabled / port type identification.
        FIFO_ENABLED: [6..8],
    }
}

impl Iir {
    /// `UART_IIR_ID` as the datasheet masks it: bits 3..0 (`0x0e` plus
    /// the pending bit) so `BUSY` (`0x07`) and `RX_TIMEOUT` (`0x0c`) can be told apart.
    pub const ID_MASK: u8 = 0x0f;
    /// `UART_IIR_FIFO_ENABLED_8250`: no FIFO.
    pub const FIFO_ENABLED_8250: u8 = 0x00;
    /// `UART_IIR_FIFO_ENABLED_16550`: a FIFO that does not work.
    pub const FIFO_ENABLED_16550: u8 = 0x80;
    /// `UART_IIR_FIFO_ENABLED_16550A`: FIFO enabled.
    pub const FIFO_ENABLED_16550A: u8 = 0xc0;
    /// `UART_IIR_FIFO_ENABLED_16750`: 64-byte FIFO enabled.
    pub const FIFO_ENABLED_16750: u8 = 0xe0;
    /// `UART_IIR_FIFO_ENABLED` mask.
    pub const FIFO_ENABLED_MASK: u8 = 0xc0;
}

bitfield! {
    /// `UART_FCR`: FIFO control register (write of register 2).
    pub struct Fcr(u8) {
        /// `UART_FCR_ENABLE_FIFO`.
        ENABLE_FIFO: [0],
        /// `UART_FCR_CLEAR_RCVR`.
        CLEAR_RCVR: [1],
        /// `UART_FCR_CLEAR_XMIT`.
        CLEAR_XMIT: [2],
        /// `UART_FCR_DMA_SELECT`.
        DMA_SELECT: [3],
        /// `UART_FCR_T_TRIG_*` (16650 and later): transmit trigger.
        T_TRIG: [4..6],
        /// `UART_FCR_R_TRIG_*`: receive trigger level (`UART_FCR_TRIGGER_MASK`).
        R_TRIG: [6..8],
    }
}

impl Fcr {
    /// `UART_FCR7_64BYTE`: 64-byte mode (TI16C750, with `LCR.DLAB` set).
    pub const FCR7_64BYTE: u8 = 0x20;
    /// `UART_FCR_TRIGGER_MASK`.
    pub const TRIGGER_MASK: u8 = 0xc0;
    /// `UART_FCR_TRIGGER_1` (`R_TRIG_00`).
    pub const TRIGGER_1: u8 = 0x00;
    /// `UART_FCR_TRIGGER_4` (`R_TRIG_01`).
    pub const TRIGGER_4: u8 = 0x40;
    /// `UART_FCR_TRIGGER_8` (`R_TRIG_10`).
    pub const TRIGGER_8: u8 = 0x80;
    /// `UART_FCR_TRIGGER_14` (`R_TRIG_11`).
    pub const TRIGGER_14: u8 = 0xc0;
    /// `UART_FCR_R_TRIG_SHIFT`.
    pub const R_TRIG_SHIFT: u32 = 6;
    /// `UART_FCR_R_TRIG_MAX_STATE`: the four trigger levels.
    pub const R_TRIG_MAX_STATE: usize = 4;
    /// `UART_FCR_R_TRIG_BITS(x)`: the trigger level index of an FCR value.
    #[inline]
    #[must_use]
    pub const fn r_trig_bits(fcr: u8) -> u8 {
        (fcr & Self::TRIGGER_MASK) >> Self::R_TRIG_SHIFT
    }
}

bitfield! {
    /// `UART_LCR`: line control register.
    pub struct Lcr(u8) {
        /// `UART_LCR_WLEN5..8`: word length minus five.
        WLEN: [0..2],
        /// `UART_LCR_STOP`: two stop bits (1.5 with five data bits).
        STOP: [2],
        /// `UART_LCR_PARITY`: parity enable.
        PARITY: [3],
        /// `UART_LCR_EPAR`: even parity.
        EPAR: [4],
        /// `UART_LCR_SPAR`: stick parity.
        SPAR: [5],
        /// `UART_LCR_SBC`: set break.
        SBC: [6],
        /// `UART_LCR_DLAB`: divisor latch access.
        DLAB: [7],
    }
}

impl Lcr {
    /// `UART_LCR_WLEN8`.
    pub const WLEN8: u8 = 0x03;
    /// `UART_LCR_DLAB` as a byte.
    pub const DLAB_BIT: u8 = 0x80;
}

bitfield! {
    /// `UART_MCR`: modem control register.
    pub struct Mcr(u8) {
        /// `UART_MCR_DTR`.
        DTR: [0],
        /// `UART_MCR_RTS`.
        RTS: [1],
        /// `UART_MCR_OUT1`.
        OUT1: [2],
        /// `UART_MCR_OUT2` (on a PC: the interrupt gate).
        OUT2: [3],
        /// `UART_MCR_LOOP`: loopback test mode.
        LOOP: [4],
        /// `UART_MCR_AFE`: auto RTS/CTS (TI16C550C, TI16C750) / `XONANY` (TI16C752).
        AFE: [5],
        /// `UART_MCR_TCRTLR` (TI16C752).
        TCRTLR: [6],
        /// `UART_MCR_CLKSEL` (TI16C752).
        CLKSEL: [7],
    }
}

bitfield! {
    /// `UART_LSR`: line status register.
    pub struct Lsr(u8) {
        /// `UART_LSR_DR`: data ready.
        DR: [0],
        /// `UART_LSR_OE`: overrun.
        OE: [1],
        /// `UART_LSR_PE`: parity error.
        PE: [2],
        /// `UART_LSR_FE`: framing error.
        FE: [3],
        /// `UART_LSR_BI`: break.
        BI: [4],
        /// `UART_LSR_THRE`: transmit holding register empty.
        THRE: [5],
        /// `UART_LSR_TEMT`: transmitter empty.
        TEMT: [6],
        /// `UART_LSR_FIFOE`: error in the receive FIFO.
        FIFOE: [7],
    }
}

impl Lsr {
    /// `UART_LSR_BRK_ERROR_BITS`: `BI | FE | PE | OE`.
    pub const BRK_ERROR_BITS: u8 = 0x1e;
    /// `UART_LSR_BOTH_EMPTY`: `TEMT | THRE` (`uart_lsr_tx_empty`).
    pub const BOTH_EMPTY: u8 = 0x60;
    /// `uart_lsr_tx_empty`: both the holding and the shift register are
    /// empty.
    #[inline]
    #[must_use]
    pub const fn tx_empty(self) -> bool {
        self.0 & Self::BOTH_EMPTY == Self::BOTH_EMPTY
    }
}

bitfield! {
    /// `UART_MSR`: modem status register.
    pub struct Msr(u8) {
        /// `UART_MSR_DCTS`: delta CTS.
        DCTS: [0],
        /// `UART_MSR_DDSR`: delta DSR.
        DDSR: [1],
        /// `UART_MSR_TERI`: trailing edge of RI.
        TERI: [2],
        /// `UART_MSR_DDCD`: delta DCD.
        DDCD: [3],
        /// `UART_MSR_CTS`.
        CTS: [4],
        /// `UART_MSR_DSR`.
        DSR: [5],
        /// `UART_MSR_RI`.
        RI: [6],
        /// `UART_MSR_DCD`.
        DCD: [7],
    }
}

impl Msr {
    /// `UART_MSR_ANY_DELTA` (also `MSR_SAVE_FLAGS`).
    pub const ANY_DELTA: u8 = 0x0f;
    /// `UART_MSR_STATUS_BITS`: the four line levels.
    pub const STATUS_BITS: u8 = 0xf0;
}

bitfield! {
    /// `UART_EFR`: extended features register (16650-class).
    pub struct Efr(u8) {
        /// Software flow control selection (low four bits).
        SWFLOW: [0..4],
        /// `UART_EFR_ECB`: enhanced control bit.
        ECB: [4],
        /// `UART_EFR_SCD`: special character detect.
        SCD: [5],
        /// `UART_EFR_RTS`: RTS flow control.
        RTS: [6],
        /// `UART_EFR_CTS`: CTS flow control.
        CTS: [7],
    }
}

/// How the eight registers are reached: byte accesses at `n << regshift`
/// (`UPIO_PORT`, `UPIO_MEM`) or dword accesses (`UPIO_MEM32`, the
/// DesignWare and most SoC blocks). `UPIO_MEM16` is the 16-bit form.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AccessWidth {
    /// 8-bit accesses (`UPIO_PORT`, `UPIO_MEM`).
    #[default]
    Byte,
    /// 16-bit little-endian accesses (`UPIO_MEM16`).
    Word,
    /// 32-bit little-endian accesses (`UPIO_MEM32`).
    Dword,
}

impl AccessWidth {
    /// The smallest `regshift` whose register stride holds one access of
    /// this width, so every access is naturally aligned and no two
    /// registers overlap (`UPIO_MEM16` comes with `regshift >= 1`,
    /// `UPIO_MEM32` with `regshift >= 2`).
    #[inline]
    #[must_use]
    pub const fn min_regshift(self) -> u8 {
        match self {
            Self::Byte => 0,
            Self::Word => 1,
            Self::Dword => 2,
        }
    }
}

/// The register file over the caller's [`Mmio`], with the port's
/// `regshift` and access width applied (Linux `serial_in`/`serial_out`
/// through `mem_serial_in`, `mem32_serial_in`, `io_serial_in`).
#[derive(Debug, Clone, Copy)]
pub struct Regs<M> {
    mmio: M,
    regshift: u8,
    width: AccessWidth,
}

impl<M: Mmio> Regs<M> {
    /// View `mmio` as an 8250 with registers `regshift` apart.
    #[inline]
    pub const fn new(mmio: M, regshift: u8, width: AccessWidth) -> Self {
        Self {
            mmio,
            regshift,
            width,
        }
    }

    /// Byte offset of register `reg` (`offset << regshift`,
    /// `serial_port_out`'s `map_8250_in_reg` for the plain types).
    #[inline(always)]
    #[must_use]
    pub const fn offset(&self, reg: u8) -> usize {
        (reg as usize) << self.regshift
    }

    /// Read register `reg`.
    #[inline(always)]
    pub fn read(&self, reg: u8) -> u8 {
        let off = self.offset(reg);
        match self.width {
            AccessWidth::Byte => self.mmio.read8(off),
            AccessWidth::Word => self.mmio.read16(off) as u8,
            AccessWidth::Dword => self.mmio.read32(off) as u8,
        }
    }

    /// Write register `reg`.
    #[inline(always)]
    pub fn write(&self, reg: u8, value: u8) {
        let off = self.offset(reg);
        match self.width {
            AccessWidth::Byte => self.mmio.write8(off, value),
            AccessWidth::Word => self.mmio.write16(off, u16::from(value)),
            AccessWidth::Dword => self.mmio.write32(off, u32::from(value)),
        }
    }

    /// The register shift.
    #[inline(always)]
    #[must_use]
    pub const fn regshift(&self) -> u8 {
        self.regshift
    }

    /// The access width.
    #[inline(always)]
    #[must_use]
    pub const fn width(&self) -> AccessWidth {
        self.width
    }

    /// The caller's region.
    #[inline(always)]
    pub const fn mmio(&self) -> &M {
        &self.mmio
    }

    /// Read the divisor latch with `LCR.DLAB` already set
    /// (`default_serial_dl_read`).
    #[inline]
    pub fn dl_read(&self) -> u16 {
        u16::from(self.read(UART_DLL)) | (u16::from(self.read(UART_DLM)) << 8)
    }

    /// Write the divisor latch with `LCR.DLAB` already set
    /// (`default_serial_dl_write`).
    #[inline]
    pub fn dl_write(&self, quot: u16) {
        self.write(UART_DLL, quot as u8);
        self.write(UART_DLM, (quot >> 8) as u8);
    }
}

/// The register file at `regshift 0` (a PC COM port, `UPIO_PORT`) as an
/// `hw::regs!` map: what a `probe::Traced` port window decodes with
/// (`wr8 UART_LCR <- {WLEN=3 STOP=0 PARITY=0 .. DLAB=0}`). The driver
/// addresses registers by index through [`Regs`] (the constants above),
/// because the byte offset depends on the port's `regshift`; at `regshift
/// 0` index and offset coincide, which `map_matches_indices` checks.
///
/// Registers sharing an offset (`RX`/`TX`/`DLL`, `IER`/`DLM`, `IIR`/`FCR`/`EFR`,
/// the `LCR == 0xbf` bank) have one row per direction or bank; a lookup
/// names the first.
pub mod map {
    use super::{Efr, Fcr, Ier, Iir, Lcr, Lsr, Mcr, Msr};

    hw::regs! {
        /// The 8250 register file at `regshift 0` (`serial_reg.h`).
        pub map UART8250 {
            /// `UART_RX` (read, DLAB=0); `UART_TX` on write.
            UART_RX: u8 = 0;
            /// `UART_IER` (DLAB=0): interrupt enables never publish memory.
            UART_IER: Ier = 1, unordered;
            /// `UART_IIR` (read).
            UART_IIR: Iir = 2;
            /// `UART_LCR`.
            UART_LCR: Lcr = 3;
            /// `UART_MCR`.
            UART_MCR: Mcr = 4;
            /// `UART_LSR`.
            UART_LSR: Lsr = 5;
            /// `UART_MSR`.
            UART_MSR: Msr = 6;
            /// `UART_SCR`.
            UART_SCR: u8 = 7;
            /// `UART_TX` (write, DLAB=0).
            UART_TX: u8 = 0;
            /// `UART_FCR` (write).
            UART_FCR: Fcr = 2;
            /// `UART_EFR` (`LCR == 0xbf`).
            UART_EFR: Efr = 2;
            /// `UART_DLL` (DLAB=1).
            UART_DLL: u8 = 0;
            /// `UART_DLM` (DLAB=1).
            UART_DLM: u8 = 1;
        }
    }

    use hw::regmap::{RegInfo, RegMap, Width};

    /// [`UART8250`] with every register `1 << regshift` bytes apart and
    /// accessed at `width`: the rows Linux's `map_8250_in_reg` /
    /// `mem32_serial_in` touch on a `regshift != 0` port. The fields are
    /// the same (the register is the low byte of a wider access).
    #[must_use]
    pub const fn strided(regshift: u8, width: Width) -> [RegInfo; UART8250.len()] {
        let mut rows = [UART8250[0]; UART8250.len()];
        let mut i = 0;
        while i < rows.len() {
            rows[i] = UART8250[i];
            rows[i].offset = UART8250[i].offset << regshift;
            rows[i].width = width;
            i += 1;
        }
        rows
    }

    const SHIFT2_ROWS: [RegInfo; UART8250.len()] = strided(2, Width::W8);
    const MEM32_ROWS: [RegInfo; UART8250.len()] = strided(2, Width::W32);

    /// `UPIO_MEM` with `regshift 2`: byte accesses four bytes apart (the
    /// `reg-shift = <2>; reg-io-width = <1>` device-tree ports).
    pub const UART8250_SHIFT2: RegMap = &SHIFT2_ROWS;
    /// `UPIO_MEM32` with `regshift 2`: dword accesses four bytes apart
    /// (DesignWare `8250_dw`, most SoC UARTs, `reg-io-width = <4>`).
    pub const UART8250_MEM32: RegMap = &MEM32_ROWS;

    /// The map for a port with this `regshift` and access width, for
    /// `probe::decode` and `probe::audit`: `None` for the layouts no
    /// Linux platform uses (`UPIO_MEM16` and other shifts).
    #[must_use]
    pub const fn for_port(regshift: u8, width: super::AccessWidth) -> Option<RegMap> {
        match (regshift, width) {
            (0, super::AccessWidth::Byte) => Some(UART8250),
            (2, super::AccessWidth::Byte) => Some(UART8250_SHIFT2),
            (2, super::AccessWidth::Dword) => Some(UART8250_MEM32),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn regshift_and_width_place_registers() {
        let m = ArrayMmio::<8>::new();
        let r = Regs::new(&m, 2, AccessWidth::Dword);
        r.write(UART_LCR, 0x83);
        assert_eq!(m.word(0x0c), 0x83);
        assert_eq!(r.read(UART_LCR), 0x83);
        assert_eq!(r.offset(UART_SCR), 0x1c);
        let r = Regs::new(&m, 0, AccessWidth::Byte);
        r.write(UART_SCR, 0xa5);
        assert_eq!(m.word(4) >> 24, 0xa5);
        assert_eq!(r.read(UART_SCR), 0xa5);
        let r = Regs::new(&m, 1, AccessWidth::Word);
        r.write(UART_IER, 0x0f);
        assert_eq!(m.word(0) >> 16, 0x0f);
        assert_eq!(r.read(UART_IER), 0x0f);
        assert_eq!(r.regshift(), 1);
        assert_eq!(r.width(), AccessWidth::Word);
    }

    #[test]
    fn divisor_latch_is_little_endian() {
        let m = ArrayMmio::<2>::new();
        let r = Regs::new(&m, 0, AccessWidth::Byte);
        r.dl_write(0x1234);
        assert_eq!(m.word(0) & 0xffff, 0x1234);
        assert_eq!(r.dl_read(), 0x1234);
    }

    #[test]
    fn map_matches_indices() {
        let pairs = [
            (map::UART_RX.offset, UART_RX),
            (map::UART_TX.offset, UART_TX),
            (map::UART_IER.offset, UART_IER),
            (map::UART_IIR.offset, UART_IIR),
            (map::UART_FCR.offset, UART_FCR),
            (map::UART_EFR.offset, UART_EFR),
            (map::UART_LCR.offset, UART_LCR),
            (map::UART_MCR.offset, UART_MCR),
            (map::UART_LSR.offset, UART_LSR),
            (map::UART_MSR.offset, UART_MSR),
            (map::UART_SCR.offset, UART_SCR),
            (map::UART_DLL.offset, UART_DLL),
            (map::UART_DLM.offset, UART_DLM),
        ];
        for (off, idx) in pairs {
            assert_eq!(off, usize::from(idx));
        }
        assert_eq!(
            hw::regmap::lookup(map::UART8250, 5).unwrap().reg.name,
            "UART_LSR"
        );
    }

    #[test]
    fn strided_maps_name_what_regs_touches() {
        use hw::regmap::{Width, lookup};
        for (shift, width, w) in [
            (0, AccessWidth::Byte, Width::W8),
            (2, AccessWidth::Byte, Width::W8),
            (2, AccessWidth::Dword, Width::W32),
        ] {
            let m = map::for_port(shift, width).unwrap();
            let a = ArrayMmio::<8>::new();
            let r = Regs::new(&a, shift, width);
            for (idx, name) in [
                (UART_LSR, "UART_LSR"),
                (UART_LCR, "UART_LCR"),
                (UART_SCR, "UART_SCR"),
            ] {
                let hit = lookup(m, r.offset(idx)).unwrap();
                assert_eq!((hit.reg.name, hit.byte, hit.reg.width), (name, 0, w));
            }
            assert_eq!(m.len(), map::UART8250.len());
        }
        assert!(map::for_port(1, AccessWidth::Word).is_none());
        assert!(!lookup(map::UART8250_MEM32, 4).unwrap().reg.ordered); // IER
    }

    #[test]
    fn bit_names_match_serial_reg_h() {
        assert_eq!(Ier::RDI.mask(), 0x01);
        assert_eq!(Ier::THRI.mask(), 0x02);
        assert_eq!(Ier::RLSI.mask(), 0x04);
        assert_eq!(Ier::MSI.mask(), 0x08);
        assert_eq!(Iir::NO_INT.mask(), 0x01);
        assert_eq!(Iir::ID.mask(), 0x0e);
        assert_eq!(Iir::FIFO_ENABLED.mask(), 0xc0);
        assert_eq!(Fcr::R_TRIG.mask(), 0xc0);
        assert_eq!(Fcr::r_trig_bits(0x87), 2);
        assert_eq!(Lcr::DLAB.mask(), 0x80);
        assert_eq!(Lcr::SBC.mask(), 0x40);
        assert_eq!(Mcr::LOOP.mask(), 0x10);
        assert_eq!(Mcr::AFE.mask(), 0x20);
        assert_eq!(Lsr::THRE.mask(), 0x20);
        assert_eq!(Lsr::TEMT.mask(), 0x40);
        assert!(Lsr(0x60).tx_empty());
        assert!(!Lsr(0x20).tx_empty());
        assert_eq!(Msr::CTS.mask(), 0x10);
        assert_eq!(Msr::DCD.mask(), 0x80);
        assert_eq!(Efr::ECB.mask(), 0x10);
        assert_eq!(Efr::CTS.mask(), 0x80);
    }
}
