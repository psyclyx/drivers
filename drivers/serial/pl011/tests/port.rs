//! The UART against the model: attach reads only, startup and line setting
//! write the registers `pl011_startup`/`pl011_set_termios` write in their
//! order, transmit at the programmed rate, receive with the FIFO trigger
//! and the timeout, the interrupt handler's classification, the ST split
//! `LCRH`, SBSA's fixed options, shutdown.

mod common;

use common::*;
use hw::Mmio;
use pl011::regs::{self, Cr, Fr, Irq, LcrH};
use pl011::{
    Config, DataBits, Error, Invalid, LineControl, Mctrl, Parity, Port, StopBits, Unsupported,
};
use pl011_model::{Modem, Variant};
use sim::{Access, Width};

#[test]
fn attach_reads_only_and_identifies() {
    let (sim, port) = world(Variant::Arm { rev: 1 });
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "Port::new wrote: {trace:?}"
    );
    assert_eq!(port.config().id.0, 0x0014_1011);
    assert_eq!(port.fifosize(), 16);
    assert_eq!(port.irq_mask(), Irq(0));
    assert_eq!(port.baud(), 0, "no divisors yet");
    let (_, p3) = world(Variant::Arm { rev: 3 });
    assert_eq!(p3.fifosize(), 32);
    let (_, st) = world(Variant::St);
    assert_eq!(st.fifosize(), 64);
}

#[test]
fn startup_matches_pl011_startup() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    sim.clear_trace();
    port.startup();
    let t = sim.trace();
    // hwinit: ICR (errors|RT|RX), IMSC read, IMSC = RT|RX; allocate_irq: IMSC = im;
    // IFLS; CR; FR read; enable_interrupts: ICR RT|RX, IMSC RT|RX.
    let icr = writes(&t, regs::ICR.offset);
    assert_eq!(icr, vec![(Width::W32, 0x7d0), (Width::W32, 0x50)]);
    let imsc = writes(&t, regs::IMSC.offset);
    assert_eq!(
        imsc,
        vec![(Width::W32, 0x50), (Width::W32, 0), (Width::W32, 0x50)]
    );
    let ifls = find_write(&t, regs::IFLS.offset, |v| v == 0x12).unwrap();
    let cr = find_write(&t, regs::CR.offset, |v| v == 0x301).unwrap();
    let last_imsc = t.len()
        - 1
        - t.iter()
            .rev()
            .position(|a| matches!(a, Access::Write { offset, .. } if *offset == regs::IMSC.offset))
            .unwrap();
    assert!(ifls < cr && cr < last_imsc, "IFLS, CR, then the interrupts");
    assert_eq!(port.irq_mask(), Irq::RX_ENABLE);
    assert!(port.regs().read(regs::CR).is_set(Cr::UARTEN));
    // RTS/DTR are preserved across startup.
    port.set_mctrl(Mctrl {
        dtr: true,
        rts: true,
        ..Mctrl::default()
    });
    port.startup();
    let cr: Cr = port.regs().read(regs::CR);
    assert!(cr.is_set(Cr::RTS) && cr.is_set(Cr::DTR) && cr.is_set(Cr::TXE));
}

#[test]
fn set_line_writes_divisors_then_lcrh_then_cr() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    port.startup();
    sim.clear_trace();
    let baud = port.set_line(115_200, LineControl::N8_1, false).unwrap();
    assert_eq!(baud, 115_246);
    assert_eq!(port.baud(), 115_246);
    let t = sim.trace();
    let fbrd = find_write(&t, regs::FBRD.offset, |v| v == 1).unwrap();
    let ibrd = find_write(&t, regs::IBRD.offset, |v| v == 13).unwrap();
    let lcrh = find_write(&t, regs::LCRH.offset, |v| v == 0x70).unwrap();
    let cr = find_write(&t, regs::CR.offset, |_| true).unwrap();
    assert!(fbrd < ibrd && ibrd < lcrh && lcrh < cr);
    assert_eq!(count_writes(&t, regs::ST_LCRH_RX.offset), 0);
    let bit_ns = sim.with_device(|m, _| m.bit_ns());
    assert_eq!(bit_ns, 8_677, "the model times bits from the divisors");
    // Flow control bits and other line settings.
    port.set_mctrl(Mctrl {
        rts: true,
        ..Mctrl::default()
    });
    port.set_line(
        9_600,
        LineControl {
            data_bits: DataBits::Seven,
            stop_bits: StopBits::Two,
            parity: Parity::Even,
            fifo: true,
        },
        true,
    )
    .unwrap();
    let cr: Cr = port.regs().read(regs::CR);
    assert!(cr.is_set(Cr::CTSEN) && cr.is_set(Cr::RTSEN) && cr.is_set(Cr::RXE));
    assert_eq!(
        port.regs().read(regs::LCRH),
        LcrH(0x40 | 0x08 | 0x06 | 0x10)
    );
    assert_eq!(port.regs().read32(regs::IBRD.offset), 156);
    assert_eq!(port.regs().read32(regs::FBRD.offset), 16);
    port.set_line(9_600, LineControl::N8_1, false).unwrap();
    assert!(!port.regs().read(regs::CR).is_set(Cr::CTSEN));
    assert_eq!(
        port.set_line(3_000_000, LineControl::N8_1, false),
        Err(Error::Invalid(Invalid::Baud {
            baud: 3_000_000,
            uartclk: UARTCLK
        }))
    );
}

#[test]
fn transmits_in_order_at_the_rate_and_flushes() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    bring_up(&mut port);
    let msg = b"0123456789abcdefXYZ";
    let mut accepted = 0;
    for &b in msg {
        if port.put(b) {
            accepted += 1;
        }
    }
    assert_eq!(accepted, 16, "FIFO depth");
    assert!(port.tx_full());
    assert!(!port.tx_empty());
    assert!(port.flags().is_set(Fr::BUSY));
    let t0 = sim.now();
    sim.run(port.flush(&sim)).unwrap();
    let dt = sim.now().since(t0);
    // 16 characters of 10 bits at 115246 baud: 1.388 ms.
    assert!(dt >= ms(1) && dt < ms(2), "{dt:?}");
    assert!(port.tx_empty());
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()),
        msg[..16].to_vec()
    );
    // TXIS: enable with start_tx, fill, drain to the trigger, see the event.
    port.start_tx();
    assert!(port.irq_mask().is_set(Irq::TX));
    for b in 0..16u8 {
        assert!(port.put(b));
    }
    assert!(!sim.irq_asserted(), "above the trigger");
    sim.advance(us(87 * 9));
    assert!(sim.irq_asserted());
    let ev = port.take_irq();
    assert!(ev.tx && !ev.rx && !ev.modem);
    port.stop_tx();
    assert!(!sim.irq_asserted());
    sim.run(port.flush(&sim)).unwrap();
}

#[test]
fn receives_with_trigger_timeout_and_flags() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    bring_up(&mut port);
    assert!(port.rx_empty());
    assert_eq!(port.get(), None);
    sim.with_device(|m, _| m.inject_rx(b"abcdefg"));
    assert!(!sim.irq_asserted(), "7 of 16 is below the 4/8 trigger");
    assert_eq!(port.take_irq().status, Irq(0));
    sim.with_device(|m, _| m.inject_rx(b"h"));
    assert!(sim.irq_asserted());
    // The IRQ context's handle sees the same status without the port.
    let irq = port.irq_handle();
    assert_eq!(irq.irq_status(), Irq::RX_IRQ);
    assert_eq!(port.irq_status(), Irq::RX_IRQ);
    let ev = irq.take_irq();
    assert!(ev.rx && !ev.tx);
    assert_eq!(ev.status, Irq::RX_IRQ);
    let mut got = Vec::new();
    while let Some(b) = port.get() {
        assert!(!b.has_error());
        got.push(b.data);
    }
    assert_eq!(got, b"abcdefgh");
    // Below the trigger, the timeout delivers.
    sim.with_device(|m, _| m.inject_rx(b"xy"));
    assert!(!sim.irq_asserted());
    sim.advance(us(300));
    assert!(sim.irq_asserted());
    let ev = port.take_irq();
    assert!(ev.rx);
    assert_eq!(ev.status, Irq::RT_IRQ);
    assert_eq!(port.get().unwrap().data, b'x');
    assert_eq!(port.get().unwrap().data, b'y');
    assert!(!sim.irq_asserted());
    // Flags travel with the character; errors are acknowledged by the handler.
    port.enable_ms();
    sim.with_device(|m, _| {
        m.inject_break();
        m.inject_rx_with(
            b'q',
            pl011_model::RxFlags {
                pe: true,
                ..Default::default()
            },
        );
    });
    sim.advance(us(300));
    let ev = port.take_irq();
    assert!(ev.rx);
    // The handler acknowledges BE/PE through ICR but not RX/RT.
    let icr = writes(&sim.trace(), regs::ICR.offset);
    let last = icr.last().unwrap().1;
    assert_eq!(last & 0x70, 0, "RX/RT/TX never written to ICR");
    let b = port.get().unwrap();
    assert!(b.brk && b.data == 0);
    let q = port.get().unwrap();
    assert!(q.parity_error && q.data == b'q');
    // Modem change.
    sim.with_device(|m, _| {
        m.set_modem(Modem {
            cts: true,
            ..Modem::default()
        });
    });
    let ev = port.take_irq();
    assert!(ev.modem);
    let (delta, status) = port.modem_status();
    assert_eq!((delta, status), (1, 1));
    assert_eq!(port.modem_status().0, 0);
    port.stop_rx();
    assert_eq!(port.irq_mask(), Irq::MODEM);
    sim.with_device(|m, _| m.inject_rx(&[0u8; 16]));
    assert!(!sim.irq_asserted(), "receive interrupts masked");
    // Nothing is lost by waiting, and nothing else changes.
    port.start_rx();
    assert_eq!(port.irq_mask(), Irq::MODEM.or(Irq::RX_ENABLE));
    assert!(sim.irq_asserted());
    assert!(port.take_irq().rx);
    assert_eq!(core::iter::from_fn(|| port.get()).count(), 16);
}

#[test]
fn st_variant_splits_lcrh_and_applies_the_cts_workaround() {
    let model = pl011_model::ModelConfig {
        variant: Variant::St,
        uartclk: 48_000_000,
    };
    let (sim, mut port) = world_with(model, config_for(model));
    port.startup();
    assert_eq!(
        writes(&sim.trace(), regs::IFLS.offset),
        vec![(Width::W32, 0x2d)]
    );
    sim.clear_trace();
    port.set_line(115_200, LineControl::N8_1, false).unwrap();
    let t = sim.trace();
    let rx = find_write(&t, regs::ST_LCRH_RX.offset, |v| v == 0x70).unwrap();
    let tx = find_write(&t, regs::LCRH.offset, |v| v == 0x70).unwrap();
    assert!(rx < tx);
    let dummies = t[rx..tx]
        .iter()
        .filter(|a| matches!(a, Access::Write { offset, value: 0xff, .. } if *offset == regs::MIS.offset))
        .count();
    assert_eq!(dummies, 10, "ten PCLKs between the two LCRH writes");
    assert!(!port.regs().read(regs::CR).is_set(Cr::OVSFACT));
    // Oversampling above uartclk/16.
    let b = port.set_line(4_000_000, LineControl::N8_1, false).unwrap();
    assert!(port.regs().read(regs::CR).is_set(Cr::OVSFACT));
    assert!((3_900_000..=4_100_000).contains(&b), "{b}");
    assert_eq!(
        port.regs().read32(regs::IBRD.offset) * 64 + port.regs().read32(regs::FBRD.offset),
        94,
        "96 - 2"
    );
    // The CTS workaround writes ICR 0 and reads it twice before the real ack.
    sim.with_device(|m, _| m.inject_rx(&[1u8; 40]));
    sim.clear_trace();
    let ev = port.take_irq();
    assert!(ev.rx);
    let t = sim.trace();
    assert!(matches!(t[1], Access::Write { offset, value: 0, .. } if offset == regs::ICR.offset));
    assert!(matches!(t[2], Access::Read { offset, .. } if offset == regs::ICR.offset));
    assert!(matches!(t[3], Access::Read { offset, .. } if offset == regs::ICR.offset));
    port.break_ctl(true);
    assert!(port.regs().read(regs::LCRH).is_set(LcrH::BRK));
    assert!(
        !port.regs().read(regs::ST_LCRH_RX).is_set(LcrH::BRK),
        "break is a transmit-side bit"
    );
    port.break_ctl(false);
    port.shutdown();
    assert!(!port.regs().read(regs::ST_LCRH_RX).is_set(LcrH::FEN));
    assert!(!port.regs().read(regs::LCRH).is_set(LcrH::FEN));
}

#[test]
fn shutdown_matches_pl011_shutdown() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    bring_up(&mut port);
    port.set_mctrl(Mctrl {
        dtr: true,
        rts: true,
        ..Mctrl::default()
    });
    port.start_tx();
    sim.clear_trace();
    port.shutdown();
    let t = sim.trace();
    assert_eq!(writes(&t, regs::IMSC.offset), vec![(Width::W32, 0)]);
    assert_eq!(writes(&t, regs::ICR.offset), vec![(Width::W32, 0x7ff)]);
    let cr: Cr = port.regs().read(regs::CR);
    assert_eq!(
        cr.0,
        Cr::RTS.mask() | Cr::DTR.mask() | Cr::UARTEN.mask() | Cr::TXE.mask()
    );
    assert!(!cr.is_set(Cr::RXE));
    let l: LcrH = port.regs().read(regs::LCRH);
    assert_eq!(l.0, 0x60, "FEN and BRK cleared, word length kept");
    assert_eq!(port.irq_mask(), Irq(0));
    // Still printable: the console keeps working after shutdown.
    assert!(port.put(b'!'));
    let regs = port.into_regs();
    assert_eq!(regs.read32(regs::IFLS.offset), 0x12);
}

#[test]
fn sbsa_has_fixed_options() {
    let (sim, _) = world(Variant::Arm { rev: 1 });
    let cfg = Config::sbsa(None, None);
    assert_eq!(
        (cfg.fifosize, cfg.fixed_baud, cfg.uartclk),
        (32, Some(115_200), 0)
    );
    let mut port = Port::new(sim.mmio(), cfg).unwrap();
    assert_eq!(port.baud(), 115_200);
    sim.clear_trace();
    port.startup();
    assert_eq!(
        count_writes(&sim.trace(), regs::CR.offset),
        0,
        "sbsa_uart_startup leaves CR alone"
    );
    assert_eq!(count_writes(&sim.trace(), regs::IFLS.offset), 0);
    assert_eq!(
        port.set_line(9600, LineControl::N8_1, false),
        Err(Error::Unsupported(Unsupported::FixedOptions))
    );
    sim.clear_trace();
    port.shutdown();
    assert_eq!(
        count_writes(&sim.trace(), regs::CR.offset),
        0,
        "always enabled"
    );
    assert_eq!(count_writes(&sim.trace(), regs::LCRH.offset), 0);
}
