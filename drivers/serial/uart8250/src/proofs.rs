//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-uart8250`. Each harness states a property
//! over *all* inputs of the given width, so where the proptests sample,
//! these exhaust.

use hw::ArrayMmio;

use crate::ctrl::{thre_bug_decision, txen_bug_decision, xmitr_timeout};
use crate::quirks::PortType;
use crate::regs::{AccessWidth, Iir, Lcr, Lsr, Mcr, Msr, Regs, UART_DIV_MAX};
use crate::wire::divisor::{
    BaudRange, Divisor, baud_range, divisor_for, latch, rate_of, uart_get_divisor,
};
use crate::wire::irq::{FifoCode, IrqEvent, IrqSource};
use crate::wire::line::{DataBits, LineSettings, Parity, StopBits};
use crate::wire::status::{Mctrl, ModemStatus, RxFlag, RxStatus};

/// `uart_get_divisor` is `DIV_ROUND_CLOSEST(uartclk, 16 * baud)`: the
/// result is within half a step of the exact quotient, for every clock
/// and rate the 32-bit arithmetic covers.
#[kani::proof]
fn divisor_is_round_closest() {
    let uartclk: u32 = kani::any();
    let baud: u32 = kani::any();
    kani::assume(baud >= 1 && baud <= 1 << 26);
    let q = u64::from(uart_get_divisor(uartclk, baud));
    let d = 16 * u64::from(baud);
    let c = u64::from(uartclk);
    // q is the closest integer to c / d: |q*d - c| <= d/2.
    assert!(q * d <= c + d / 2);
    assert!(c <= q * d + d / 2);
}

/// Every divisor from 1 to 65535 is its own latch value, no other has one,
/// and `UART_BUG_QUOT` moves a zero low byte up by one.
#[kani::proof]
fn latch_values() {
    let (quot, bug_quot): (u32, bool) = (kani::any(), kani::any());
    let moved = u64::from(quot) + u64::from(bug_quot && quot & 0xff == 0);
    match latch(quot, bug_quot) {
        Some(l) => {
            assert!(l != 0 && u64::from(l) == moved);
            assert!(!bug_quot || l & 0xff != 0);
        }
        None => assert!(moved == 0 || moved > u64::from(UART_DIV_MAX)),
    }
}

/// `divisor_for` answers inside `baud_range` only, and there exactly when
/// the divisor has a latch value; it reports the rate of that latch. For
/// any clock: the three functions that divide are replaced by ones that
/// give any value for their arguments, as only [`divisor_is_round_closest`]
/// and the proptests in `wire/divisor.rs` need the real ones.
#[kani::proof]
#[kani::stub(uart_get_divisor, any_divisor)]
#[kani::stub(baud_range, any_range)]
#[kani::stub(rate_of, any_rate)]
fn divisor_for_bounds() {
    let (uartclk, baud): (u32, u32) = (kani::any(), kani::any());
    let (magic, bug_quot): (bool, bool) = (kani::any(), kani::any());
    let quot = if magic && baud >= uartclk / 6 {
        0x8001
    } else if magic && baud >= uartclk / 12 {
        0x8002
    } else {
        any_divisor(uartclk, baud)
    };
    let possible = uartclk != 0 && baud != 0 && any_range(uartclk, magic).contains(baud);
    let quot = if possible {
        latch(quot, bug_quot)
    } else {
        None
    };
    let want = quot.map(|quot| Divisor {
        quot,
        actual: any_rate(uartclk, quot, magic),
    });
    assert_eq!(divisor_for(uartclk, baud, magic, bug_quot), want);
}

/// The range is in order and nothing overflows up to a 4 GHz clock, and a
/// rate is never above the clock.
#[kani::proof]
fn ranges_and_rates() {
    let (uartclk, magic): (u32, bool) = (kani::any(), kani::any());
    kani::assume(uartclk <= 4_000_000_000);
    let range = baud_range(uartclk, magic);
    assert!(range.min <= range.max);
    let quot: u16 = kani::any();
    let rate = rate_of(uartclk, quot, magic);
    assert!(rate <= uartclk && (quot != 0 || rate == 0));
}

fn any_divisor(uartclk: u32, baud: u32) -> u32 {
    uartclk ^ baud.rotate_left(7)
}
fn any_range(uartclk: u32, magic: bool) -> BaudRange {
    let min = if magic { !uartclk } else { uartclk };
    BaudRange {
        min: min & 0xffff,
        max: min.rotate_left(9),
    }
}
fn any_rate(uartclk: u32, quot: u16, magic: bool) -> u32 {
    uartclk ^ u32::from(quot) ^ u32::from(magic) << 31
}

/// `LCR` encoding round-trips every line setting and never touches
/// `DLAB`/`SBC`; decoding ignores them.
#[kani::proof]
fn lcr_roundtrip() {
    let wlen: u8 = kani::any();
    let stop: bool = kani::any();
    let parity: u8 = kani::any();
    kani::assume(wlen < 4 && parity < 5);
    let s = LineSettings {
        data_bits: DataBits::from_wlen(wlen),
        stop_bits: if stop { StopBits::Two } else { StopBits::One },
        parity: match parity {
            0 => Parity::None,
            1 => Parity::Odd,
            2 => Parity::Even,
            3 => Parity::Mark,
            _ => Parity::Space,
        },
    };
    let lcr = s.lcr();
    assert_eq!(lcr.0 & 0xc0, 0);
    assert_eq!(s.data_bits.wlen(), wlen);
    assert_eq!(s.data_bits.bits(), wlen + 5);
    let extra: u8 = kani::any();
    assert_eq!(LineSettings::from_lcr(Lcr(lcr.0 | (extra & 0xc0))), s);
    let fb = s.frame_bits();
    assert!(fb >= 7 && fb <= 12);
    let baud: u32 = kani::any();
    kani::assume(baud >= 1);
    let ft = s.frame_time_ns(baud);
    assert!(ft <= 12_000_000_000);
    assert_eq!(
        xmitr_timeout(0, core::time::Duration::from_micros(7)),
        core::time::Duration::from_micros(7)
    );
    assert_eq!(
        xmitr_timeout(ft.max(1), core::time::Duration::ZERO),
        core::time::Duration::from_nanos(ft.max(1) * 2)
    );
}

/// `IIR` decodes: the pending bit decides, `0x07` is the DesignWare busy
/// code, and every `UART_IIR_*` id lands on its source; the FIFO code is
/// exactly the top two bits.
#[kani::proof]
fn iir_decode() {
    let v: u8 = kani::any();
    let iir = Iir(v);
    let ev = IrqEvent::decode(iir);
    let id = v & 0x0f;
    if id & 1 != 0 {
        if id == 0x07 {
            assert_eq!(ev, IrqEvent::Pending(IrqSource::Busy));
        } else {
            assert_eq!(ev, IrqEvent::None);
        }
    } else {
        assert!(ev.is_pending());
        let want = match id {
            0x06 => IrqSource::LineStatus,
            0x04 => IrqSource::RxData,
            0x0c => IrqSource::RxTimeout,
            0x02 => IrqSource::TxEmpty,
            0x00 => IrqSource::ModemStatus,
            o => IrqSource::Other(o),
        };
        assert_eq!(ev, IrqEvent::Pending(want));
    }
    let code = FifoCode::decode(iir);
    match v & 0xc0 {
        0x00 => assert_eq!(code, FifoCode::None),
        0x80 => assert_eq!(code, FifoCode::Broken),
        0xc0 => assert_eq!(code, FifoCode::Working),
        _ => assert_eq!(code, FifoCode::Unknown),
    }
}

/// `LSR` classification follows `serial8250_read_char()`'s priority and
/// `MSR`/`MCR` codecs round-trip.
#[kani::proof]
fn status_codecs() {
    let v: u8 = kani::any();
    let st = RxStatus::from_lsr(Lsr(v));
    assert_eq!(st.overrun, v & 0x02 != 0);
    if v & 0x10 != 0 {
        assert_eq!(st.flag, RxFlag::Break);
    } else if v & 0x04 != 0 {
        assert_eq!(st.flag, RxFlag::ParityError);
    } else if v & 0x08 != 0 {
        assert_eq!(st.flag, RxFlag::FrameError);
    } else {
        assert_eq!(st.flag, RxFlag::Normal);
    }
    assert_eq!(st.is_error(), v & Lsr::BRK_ERROR_BITS != 0);
    assert_eq!(Lsr(v).tx_empty(), v & 0x60 == 0x60);

    let ms = ModemStatus::from_msr(Msr(v));
    assert_eq!(ms.any_delta(), v & Msr::ANY_DELTA != 0);
    assert_eq!(ms.cts, v & 0x10 != 0);
    assert_eq!(ms.dcd, v & 0x80 != 0);

    let c = Mctrl::from_mcr(Mcr(v));
    assert_eq!(c.mcr().0, v & 0x1f);
    assert_eq!(Mctrl::from_mcr(c.mcr()), c);
    let lb = c.loopback_msr_levels().0;
    assert_eq!(lb & 0x0f, 0);
    assert_eq!(lb & 0x10 != 0, c.rts);
    assert_eq!(lb & 0x20 != 0, c.dtr);
    assert_eq!(lb & 0x40 != 0, c.out1);
    assert_eq!(lb & 0x80 != 0, c.out2);
}

/// `Regs` puts register `n` at `n << regshift` for every shift the
/// driver accepts, at every width, and reads back what it wrote.
#[kani::proof]
fn regs_offsets() {
    let shift: u8 = kani::any();
    let reg: u8 = kani::any();
    kani::assume(shift <= 7 && reg <= 7);
    let m = ArrayMmio::<256>::new();
    let w: u8 = kani::any();
    kani::assume(w < 3);
    let width = match w {
        0 => AccessWidth::Byte,
        1 => AccessWidth::Word,
        _ => AccessWidth::Dword,
    };
    // What `Controller::new` accepts: the stride holds one access.
    kani::assume(shift >= width.min_regshift());
    let r = Regs::new(&m, shift, width);
    assert_eq!(r.offset(reg), usize::from(reg) << shift);
    let v: u8 = kani::any();
    r.write(reg, v);
    assert_eq!(r.read(reg), v);
    let q: u16 = kani::any();
    r.dl_write(q);
    assert_eq!(r.dl_read(), q);
}

/// Every `uart_config[]` row is self-consistent: `tx_loadsz <= fifo_size`
/// except the two Linux exceptions (TruManage's hidden FIFO, where
/// `fifo_size` is 1 and `tx_loadsz` 1024; `fifo_size == 0` for the CIR
/// port), a FIFO implies `UART_CAP_FIFO`, and the Linux number maps back.
#[kani::proof]
#[kani::unwind(42)] // PortType::ALL has 40 rows, plus the exit test and Kani's loop header
fn port_table_consistent() {
    let n: u8 = kani::any();
    let Some(t) = PortType::from_linux(n) else {
        return;
    };
    assert_eq!(t.linux_number(), n);
    let c = t.config();
    if c.fifo_size > 1 {
        assert!(c.caps.contains(crate::quirks::Caps::FIFO));
        assert!(c.tx_loadsz <= c.fifo_size);
        assert!(c.fcr & 1 != 0);
    }
    assert!(!c.name.is_empty());
    let bugs = thre_bug_decision(kani::any(), kani::any());
    let _ = bugs;
    assert!(!txen_bug_decision(false, true));
    assert!(txen_bug_decision(true, true));
}
