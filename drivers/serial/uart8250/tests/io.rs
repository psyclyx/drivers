//! The data path against the model: loopback round trips through the
//! FIFO, received-byte classification, `IIR` reporting, modem status.

mod common;

use common::*;
use uart8250::regs::Ier;
use uart8250::wire::{IrqEvent, IrqSource, Mctrl, RxFlag};
use uart8250::{Error, Wait};
use uart8250_model::{Chip, Inputs, ModelConfig, RxError};

#[test]
fn loopback_round_trip_through_the_fifo() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    loopback(&mut ctrl, true);
    let data: Vec<u8> = (0..16u8).map(|i| i.wrapping_mul(17) ^ 0x5a).collect();
    assert!(ctrl.tx_ready());
    assert_eq!(
        ctrl.write_fifo(&data),
        16,
        "a 16550A takes tx_loadsz at once"
    );
    assert_eq!(ctrl.write_fifo(&data), 0, "holding register full");
    assert!(!ctrl.tx_ready());
    // 16 frames of 10 bits at 115200 baud: 1.39 ms.
    let got = drain_rx(&sim, &mut ctrl, 16, ms(5));
    let bytes: Vec<u8> = got.iter().map(|(b, _)| *b).collect();
    assert_eq!(bytes, data);
    assert!(got.iter().all(|(_, s)| !s.is_error()));
    let elapsed = sim.now().since(sim::Instant::ZERO);
    assert!(elapsed >= us(1300) && elapsed < ms(3), "{elapsed:?}");
    assert!(ctrl.tx_empty());
    assert_eq!(ctrl.read_byte(), None);
    sim.with_device(|m, _| {
        assert_eq!(m.stats().tx_sent, 16);
        assert_eq!(m.stats().rx_read, 16);
        assert_eq!(m.stats().tx_dropped, 0);
        assert!(m.take_tx().is_empty(), "nothing left the chip in loopback");
    });
    loopback(&mut ctrl, false);
    ctrl.write_fifo(b"hi");
    sim.advance(ms(1));
    sim.with_device(|m, _| assert_eq!(m.take_tx(), b"hi"));
}

#[test]
fn fifo_less_port_writes_one_byte_at_a_time() {
    let (sim, mut ctrl) = world(ModelConfig {
        chip: Chip::U16450,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    loopback(&mut ctrl, true);
    assert_eq!(ctrl.detected().tx_loadsz, 1);
    assert_eq!(ctrl.write_fifo(b"abc"), 1);
    // The first byte moves to the shift register at once, so the holding
    // register takes one more; the third must wait.
    assert_eq!(ctrl.write_fifo(b"bc"), 1);
    assert_eq!(ctrl.write_fifo(b"c"), 0);
    let got = drain_rx(&sim, &mut ctrl, 2, ms(2));
    assert_eq!(got.iter().map(|(b, _)| *b).collect::<Vec<_>>(), b"ab");
    assert!(ctrl.tx_ready());
}

#[test]
fn blocking_helpers_wait_on_the_clock() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    loopback(&mut ctrl, true);
    for b in b"pure" {
        sim.run(ctrl.write_byte_blocking(&sim, *b)).expect("write");
    }
    let mut out = Vec::new();
    for _ in 0..4 {
        let (b, st) = sim
            .run(ctrl.read_byte_blocking(&sim, ms(10)))
            .expect("read");
        assert!(!st.is_error());
        out.push(b);
    }
    assert_eq!(out, b"pure");
    let r = sim.run(ctrl.read_byte_blocking(&sim, ms(1)));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::RxReady,
            ..
        })
    ));
}

#[test]
fn received_bytes_carry_their_line_status() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.push_rx(&[0x11]);
        m.push_rx_with(
            0x22,
            RxError {
                parity: true,
                ..RxError::default()
            },
        );
        m.push_rx_with(
            0x33,
            RxError {
                framing: true,
                ..RxError::default()
            },
        );
        m.push_break();
        m.push_rx(&[0x44]);
    });
    assert!(ctrl.rx_ready());
    let got = drain_rx(&sim, &mut ctrl, 5, ms(1));
    assert_eq!(got.len(), 5);
    assert_eq!(got[0].0, 0x11);
    assert_eq!(got[0].1.flag, RxFlag::Normal);
    assert_eq!(got[1].0, 0x22);
    assert_eq!(got[1].1.flag, RxFlag::ParityError);
    assert_eq!(got[2].1.flag, RxFlag::FrameError);
    assert_eq!(
        got[3],
        (
            0,
            uart8250::RxStatus {
                flag: RxFlag::Break,
                overrun: false
            }
        )
    );
    assert_eq!(got[4].0, 0x44);
    assert!(!got[4].1.is_error(), "errors do not leak to the next byte");
}

#[test]
fn overrun_is_reported_once() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.push_rx(&[0u8; 20]);
        assert_eq!(m.stats().rx_overruns, 4);
    });
    let got = drain_rx(&sim, &mut ctrl, 16, ms(1));
    assert_eq!(got.len(), 16);
    assert!(
        got[0].1.overrun,
        "OE on the first byte read after the overrun"
    );
    assert!(got[1..].iter().all(|(_, s)| !s.overrun));
}

/// One interrupt through the IRQ triple: take (IIR, LSR), apply.
fn irq(ctrl: &mut Ctrl) -> IrqEvent {
    let i = ctrl.take_irq();
    ctrl.on_irq(i);
    i.event
}

#[test]
fn iir_reports_sources_in_priority() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    assert_eq!(irq(&mut ctrl), IrqEvent::None);
    ctrl.set_interrupts(Ier(Ier::ALL_INTR));
    assert_eq!(ctrl.ier().0, 0x0f);
    // THRI is pending right after enabling with an empty transmitter.
    assert_eq!(irq(&mut ctrl), IrqEvent::Pending(IrqSource::TxEmpty));
    assert_eq!(irq(&mut ctrl), IrqEvent::None, "reading IIR clears THRI");
    // Below the trigger level (8) nothing until four frame times pass.
    sim.with_device(|m, _| m.push_rx(&[1, 2, 3]));
    assert_eq!(irq(&mut ctrl), IrqEvent::None);
    sim.advance(us(400));
    assert_eq!(irq(&mut ctrl), IrqEvent::Pending(IrqSource::RxTimeout));
    sim.with_device(|m, _| m.push_rx(&[4, 5, 6, 7, 8]));
    assert_eq!(irq(&mut ctrl), IrqEvent::Pending(IrqSource::RxData));
    // A line error outranks data.
    sim.with_device(|m, _| m.push_break());
    drain_rx(&sim, &mut ctrl, 8, ms(1));
    assert_eq!(irq(&mut ctrl), IrqEvent::Pending(IrqSource::LineStatus));
    drain_rx(&sim, &mut ctrl, 1, ms(1));
    // Modem status after a line change.
    sim.with_device(|m, _| {
        m.set_inputs(Inputs {
            cts: true,
            ..Inputs::default()
        });
    });
    assert_eq!(irq(&mut ctrl), IrqEvent::Pending(IrqSource::ModemStatus));
    let ms_ = ctrl.modem_status();
    assert!(ms_.cts && ms_.cts_changed && !ms_.dsr);
    assert_eq!(irq(&mut ctrl), IrqEvent::None);
    // The interrupt line follows OUT2 on a PC.
    sim.with_device(|m, _| m.push_rx(&[0u8; 8]));
    assert!(!sim.irq_asserted(), "OUT2 low: the line is gated");
    ctrl.set_mctrl(Mctrl {
        out2: true,
        ..Mctrl::NONE
    });
    assert!(sim.irq_asserted());
}

#[test]
fn modem_lines_mirror_outputs_under_loopback() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    ctrl.set_mctrl(Mctrl {
        loopback: true,
        ..Mctrl::NONE
    });
    let m = ctrl.modem_status();
    assert!(!m.cts && !m.dsr && !m.ri && !m.dcd);
    ctrl.set_mctrl(Mctrl {
        rts: true,
        dtr: true,
        loopback: true,
        ..Mctrl::NONE
    });
    let m = ctrl.get_mctrl();
    assert!(m.cts && m.dsr && !m.ri && !m.dcd);
    assert!(m.cts_changed && m.dsr_changed);
    ctrl.set_mctrl(Mctrl {
        out1: true,
        out2: true,
        loopback: true,
        ..Mctrl::NONE
    });
    let m = ctrl.modem_status();
    assert!(!m.cts && !m.dsr && m.ri && m.dcd);
    // Leaving loopback shows the cable again (nothing connected).
    ctrl.set_mctrl(Mctrl::NONE);
    let m = ctrl.modem_status();
    assert!(!m.cts && !m.dsr && !m.ri && !m.dcd);
    assert!(m.ri_trailing_edge && m.dcd_changed);
    // msr_peek saves deltas for the next modem_status.
    sim.with_device(|m, _| {
        m.set_inputs(Inputs {
            dcd: true,
            ..Inputs::default()
        });
    });
    let peek = ctrl.msr_peek();
    assert_eq!(peek.0 & 0x88, 0x88);
    let m = ctrl.modem_status();
    assert!(m.dcd && m.dcd_changed, "delta carried over from the peek");
}

#[test]
fn regshift_two_dword_port() {
    let cfg = uart8250::Config {
        regshift: 2,
        width: uart8250::AccessWidth::Dword,
        ..uart8250::Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            regshift: 2,
            ..ModelConfig::default()
        },
        cfg,
    );
    assert_eq!(bring_up(&sim, &mut ctrl), uart8250::PortType::Port16550A);
    loopback(&mut ctrl, true);
    ctrl.write_fifo(b"dw");
    let got = drain_rx(&sim, &mut ctrl, 2, ms(2));
    assert_eq!(got.iter().map(|(b, _)| *b).collect::<Vec<_>>(), b"dw");
    sim.with_device(|m, _| {
        assert_eq!(m.stats().bad_width, 0);
        assert_eq!(m.stats().bad_offset, 0);
    });
    assert!(sim.trace().iter().all(|a| matches!(
        a,
        sim::Access::Read {
            width: sim::Width::W32,
            ..
        } | sim::Access::Write {
            width: sim::Width::W32,
            ..
        }
    )));
}

#[test]
fn irq_handle_takes_and_the_owner_applies() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let handle = ctrl.irq_handle();
    ctrl.set_interrupts(Ier(Ier::RLSI.mask() | Ier::RDI.mask()));
    assert_eq!(handle.take_irq().event, IrqEvent::None);
    assert_eq!(ctrl.on_irq(handle.take_irq()), uart8250::Work::NONE);
    // A break: the handle's LSR read acknowledges it, the owner keeps the
    // error bits for the byte it reads next.
    sim.with_device(|m, _| m.push_break());
    let irq = handle.take_irq();
    assert_eq!(irq.event, IrqEvent::Pending(IrqSource::LineStatus));
    let w = ctrl.on_irq(irq);
    assert!(w.rx && !w.tx && !w.modem, "{w:?}");
    let (_, st) = ctrl.read_byte().expect("the break reads as a byte");
    assert_eq!(st.flag, RxFlag::Break);
}
