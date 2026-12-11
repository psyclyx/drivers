//! The 8254 register map, with the names of Linux `include/linux/i8253.h`
//! and the bit layout of the Intel 8254 datasheet (§"Programming the 8254").
//!
//! The chip has four byte-wide registers: three counters and the control
//! word register, at ports `0x40..=0x43` on a PC. The driver sees them as
//! byte offsets 0..=3 of an `Mmio` region (a `hw::PortWindow` at
//! `0x40`). Port `0x61` is the keyboard controller's NMI status/control
//! byte, which carries channel 2's gate and output; it is not a PIT
//! register and only its layout lives here ([`NmiSc`]).

use hw::bitfield;

hw::regs! {
    /// The 8254's four byte ports (`include/linux/i8253.h`), as offsets
    /// from port `0x40`.
    pub map PIT {
        /// Channel 0's counter (`PIT_CH0`, port `0x40`): the system tick (IRQ0).
        PIT_CH0: u8 = 0;
        /// Channel 1's counter (port `0x41`): DRAM refresh on an original PC; unused.
        PIT_CH1: u8 = 1;
        /// Channel 2's counter (`PIT_CH2`, port `0x42`): the speaker, gated by port `0x61`.
        PIT_CH2: u8 = 2;
        /// The control word register (`PIT_MODE`, port `0x43`): write-only.
        PIT_MODE: ControlWord = 3;
        /// The same port written with `SC == 3`: the 8254 read-back command. A
        /// second typed view of [`PIT_MODE`], so each command format goes through
        /// its own `bitfield!` type.
        PIT_READBACK: ReadBack = 3;
    }
}

/// `PIT_TICK_RATE`: the input clock, 1.193182 MHz (`include/linux/timex.h`).
pub const PIT_TICK_RATE: u32 = 1_193_182;
/// Port of channel 0 on a PC; the `Mmio` region starts here.
pub const PIT_PORT_BASE: u16 = 0x40;
/// The NMI status and control port carrying channel 2's gate and output.
pub const NMI_SC_PORT: u16 = 0x61;

bitfield! {
    /// The control word (8254 datasheet "Control Word Format").
    pub struct ControlWord(u8) {
        /// Binary (0) or four-digit BCD (1) counting.
        BCD: [0],
        /// Mode 0..=5 (6 and 7 alias 2 and 3).
        MODE: [1..4],
        /// Read/write: 0 counter latch command, 1 LSB only, 2 MSB only, 3 LSB then MSB.
        RW: [4..6],
        /// Select counter 0..=2; 3 is the read-back command.
        SC: [6..8],
    }
}

bitfield! {
    /// The read-back command (`SC == 3`), 8254 only.
    pub struct ReadBack(u8) {
        /// Select counter 0.
        CNT0: [1],
        /// Select counter 1.
        CNT1: [2],
        /// Select counter 2.
        CNT2: [3],
        /// Zero latches the status of the selected counters.
        NO_STATUS: [4],
        /// Zero latches the count of the selected counters.
        NO_COUNT: [5],
        /// Always 3.
        SC: [6..8],
    }
}

bitfield! {
    /// The status byte a read-back latches (8254 datasheet "Status Byte").
    pub struct Status(u8) {
        /// BCD counting.
        BCD: [0],
        /// Mode.
        MODE: [1..4],
        /// Read/write selection.
        RW: [4..6],
        /// A count was written but not yet loaded into the counting element.
        NULL_COUNT: [6],
        /// The OUT pin.
        OUT: [7],
    }
}

bitfield! {
    /// Port `0x61` (PC/AT "NMI status and control", `arch/x86/kernel/tsc.c`
    /// and QEMU `hw/i386/pc.c` `port92`/`port61`): channel 2's gate and output.
    pub struct NmiSc(u8) {
        /// Channel 2 gate (write): 1 lets channel 2 count.
        TIMER2_GATE: [0],
        /// Speaker data enable (write): 1 drives the speaker from channel 2's output.
        SPEAKER_DATA: [1],
        /// Parity check enable (write).
        PARITY_ENABLE: [2],
        /// I/O channel check enable (write).
        IOCHK_ENABLE: [3],
        /// Refresh request toggle (read): flips every 15 µs on a PC.
        REFRESH: [4],
        /// Channel 2 OUT (read).
        TIMER2_OUT: [5],
        /// I/O channel check (read).
        IOCHK: [6],
        /// Parity check (read).
        PARITY: [7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_constants() {
        assert_eq!(PIT_CH0.offset + usize::from(PIT_PORT_BASE), 0x40);
        assert_eq!(PIT_CH2.offset + usize::from(PIT_PORT_BASE), 0x42);
        assert_eq!(PIT_MODE.offset + usize::from(PIT_PORT_BASE), 0x43);
        assert_eq!(PIT_READBACK.offset, PIT_MODE.offset);
        assert_eq!(PIT_TICK_RATE, 1_193_182);
        // pit_set_periodic: 0x34 = ch0, LSB/MSB, mode 2, binary.
        let w = ControlWord(0x34);
        assert_eq!(w.get(ControlWord::SC), 0);
        assert_eq!(w.get(ControlWord::RW), 3);
        assert_eq!(w.get(ControlWord::MODE), 2);
        assert!(!w.is_set(ControlWord::BCD));
        // pit_calibrate_tsc: 0xb0 = ch2, LSB/MSB, mode 0.
        let w = ControlWord(0xb0);
        assert_eq!(w.get(ControlWord::SC), 2);
        assert_eq!(w.get(ControlWord::MODE), 0);
        // tsc.c: gate high, speaker off; OUT in bit 5.
        let g = NmiSc(0x00).with(NmiSc::TIMER2_GATE, 1);
        assert_eq!(g.raw(), 0x01);
        assert_eq!(NmiSc::TIMER2_OUT.mask(), 0x20);
        assert_eq!(NmiSc::SPEAKER_DATA.mask(), 0x02);
    }
}
