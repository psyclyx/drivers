//! Transfers through the `I2c` trait and the SMBus emulation against the
//! model with an EEPROM behind it: combined write/read, long transfers
//! through small FIFOs, SMBus block reads (`I2C_M_RECV_LEN`, with PEC),
//! 10-bit addressing, `I2C_M_STOP` splits, the message checks, and the
//! interrupt-driven split API.

mod common;

use common::*;
use i2c::smbus::msg_pec;
use i2c::{Addr, BusError, Client, Emulated, ErrorKind, I2c, Msg, MsgFlags};
use i2c_designware::regs::{IC_CON, IC_DATA_CMD, IC_TAR};
use i2c_designware::{Error, Fault, Invalid, Irq, Progress};
use i2c_designware_model::{DesignWareModel, ModelConfig};
use i2c_model::{BusEvent, Eeprom};

#[test]
fn eeprom_write_then_read_back() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.run(dw.transfer(&sim, &mut [Msg::write(EEPROM, &[0x10, 1, 2, 3])]))
        .expect("write");
    let mut out = [0u8; 5];
    let c = Client::new(EEPROM);
    sim.run(c.write_read(&mut dw, &sim, &[0x0f], &mut out))
        .expect("write_read");
    assert_eq!(out, [0x0f ^ 0x5a, 1, 2, 3, 0x13 ^ 0x5a]);
    sim.with_device(|d, _| {
        assert_eq!(d.bus().target::<Eeprom>(EEPROM).unwrap().data[0x12], 3);
        assert_eq!(d.stats().ignored_writes, 0);
        assert!(!d.is_enabled(), "disabled after every transfer");
        // START, offset, RESTART, reads, STOP: one transaction.
        let ev = d.bus().events();
        let starts = ev
            .iter()
            .filter(|e| matches!(e, BusEvent::Start { .. }))
            .count();
        let stops = ev.iter().filter(|e| matches!(e, BusEvent::Stop)).count();
        assert_eq!((starts, stops), (3, 2));
    });
    // The command stream: the last read carries STOP, the first RESTART.
    let t = sim.trace();
    let cmds = writes(&t, IC_DATA_CMD.offset);
    let n = cmds.len();
    assert_eq!(cmds[n - 6].1, 0x0f);
    assert_eq!(cmds[n - 5].1, 0x100 | 0x400);
    assert_eq!(cmds[n - 1].1, 0x100 | 0x200);
}

#[test]
fn transfers_longer_than_the_fifo() {
    let (sim, mut dw) = world(small_fifo());
    bring_up(&sim, &mut dw);
    assert_eq!(dw.info().geometry.tx_fifo_depth, 8);
    let data: Vec<u8> = (0..=255u8).map(|i| i.wrapping_mul(7)).collect();
    let mut w = vec![0u8];
    w.extend_from_slice(&data[..255]);
    sim.run(dw.transfer(&sim, &mut [Msg::write(EEPROM, &w)]))
        .expect("long write");
    let mut back = vec![0u8; 255];
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut back))
        .expect("long read");
    assert_eq!(back, data[..255]);
    sim.with_device(|d, _| {
        let s = d.stats();
        assert_eq!((s.tx_overflows, s.rx_overflows, s.rx_underflows), (0, 0, 0));
        assert!(s.max_tx_level <= 8);
        assert_eq!(s.bytes_read, 255);
    });
}

#[test]
fn fifo_of_two_still_moves_everything() {
    let m = ModelConfig {
        tx_fifo_depth: 2,
        rx_fifo_depth: 2,
        ..ModelConfig::default()
    };
    let (sim, mut dw) = world(m);
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 40];
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0x80], &mut out))
        .unwrap();
    assert!(
        out.iter()
            .enumerate()
            .all(|(i, b)| *b == (0x80 + i as u8) ^ 0x5a)
    );
}

#[test]
fn smbus_emulation_byte_word_and_i2c_block() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    let c = Client::new(EEPROM);
    let mut emu = Emulated(&mut dw);
    sim.run(c.write_byte_data(&mut emu, &sim, 0x30, 0xab))
        .unwrap();
    assert_eq!(
        sim.run(c.read_byte_data(&mut emu, &sim, 0x30)).unwrap(),
        0xab
    );
    sim.run(c.write_word_data(&mut emu, &sim, 0x31, 0xbeef))
        .unwrap();
    assert_eq!(
        sim.run(c.read_word_data(&mut emu, &sim, 0x31)).unwrap(),
        0xbeef
    );
    sim.run(c.write_i2c_block_data(&mut emu, &sim, 0x40, &[9, 8, 7, 6]))
        .unwrap();
    let mut b = [0u8; 4];
    assert_eq!(
        sim.run(c.read_i2c_block_data(&mut emu, &sim, 0x40, &mut b))
            .unwrap(),
        4
    );
    assert_eq!(b, [9, 8, 7, 6]);
    // Receive Byte streams from the current offset.
    assert_eq!(sim.run(c.read_byte(&mut emu, &sim)).unwrap(), 0x44 ^ 0x5a);
}

/// An EEPROM laid out as an SMBus block at `cmd`: count, then payload.
fn block_eeprom(cmd: u8, payload: &[u8], extra: &[u8]) -> Eeprom {
    let mut e = eeprom();
    let o = usize::from(cmd);
    e.data[o] = payload.len() as u8;
    e.data[o + 1..o + 1 + payload.len()].copy_from_slice(payload);
    let p = o + 1 + payload.len();
    e.data[p..p + extra.len()].copy_from_slice(extra);
    e
}

#[test]
fn smbus_block_read_uses_recv_len() {
    let payload = [0x11, 0x22, 0x33, 0x44, 0x55];
    let model = DesignWareModel::new(small_fifo()).with(EEPROM, block_eeprom(0x20, &payload, &[]));
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 32];
    let n = sim
        .run(Client::new(EEPROM).read_block_data(&mut Emulated(&mut dw), &sim, 0x20, &mut out))
        .unwrap();
    assert_eq!(&out[..n], &payload);
    sim.with_device(|d, _| {
        // Count byte plus five: no extra byte was clocked.
        assert_eq!(d.stats().bytes_read, 6);
        assert_eq!(d.stats().rx_underflows, 0);
    });
    // A full 32-byte block through an 8-deep FIFO.
    let big: Vec<u8> = (0..32).collect();
    let model = DesignWareModel::new(small_fifo()).with(EEPROM, block_eeprom(0x60, &big, &[]));
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let n = sim
        .run(Client::new(EEPROM).read_block_data(&mut Emulated(&mut dw), &sim, 0x60, &mut out))
        .unwrap();
    assert_eq!(&out[..n], &big[..]);
}

#[test]
fn smbus_block_read_with_pec() {
    let payload = [0xde, 0xad, 0xbe];
    let partial = msg_pec(0, EEPROM.wire_byte(false), &[0x20]);
    let mut frame = vec![3u8];
    frame.extend_from_slice(&payload);
    let pec = msg_pec(partial, EEPROM.wire_byte(true), &frame);
    let model = DesignWareModel::new(ModelConfig::default())
        .with(EEPROM, block_eeprom(0x20, &payload, &[pec]));
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let c = Client::new(EEPROM).with_pec(true);
    let mut out = [0u8; 32];
    let n = sim
        .run(c.read_block_data(&mut Emulated(&mut dw), &sim, 0x20, &mut out))
        .unwrap();
    assert_eq!(&out[..n], &payload);
    sim.with_device(|d, _| assert_eq!(d.stats().bytes_read, 5));
}

#[test]
fn invalid_block_count_reads_one_byte_like_linux() {
    // A count of 0: Linux substitutes 1 and reads one more byte with STOP.
    let mut e = eeprom();
    e.data[0x70] = 0;
    e.data[0x71] = 0x99;
    let model = DesignWareModel::new(ModelConfig::default()).with(EEPROM, e);
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 32];
    let n = sim
        .run(Client::new(EEPROM).read_block_data(&mut Emulated(&mut dw), &sim, 0x70, &mut out))
        .unwrap();
    assert_eq!((n, out[0]), (1, 0x99));
    // A block that does not fit a short RECV_LEN buffer: reported, bus finished.
    let mut e = eeprom();
    e.data[0x70] = 20;
    let model = DesignWareModel::new(ModelConfig::default()).with(EEPROM, e);
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let mut short = [0u8; 8];
    let r = sim.run(dw.transfer(
        &sim,
        &mut [
            Msg::write(EEPROM, &[0x70]),
            Msg::read(EEPROM, &mut short).with_flags(MsgFlags::RECV_LEN),
        ],
    ));
    assert_eq!(r, Err(Error::Device(Fault::BlockOverflow { len: 21 })));
    assert_eq!(r.unwrap_err().bus_kind(), ErrorKind::Overflow);
    sim.with_device(|d, _| {
        assert!(!d.is_master_active());
        assert!(matches!(d.bus().events().last(), Some(BusEvent::Stop)));
    });
}

#[test]
fn ten_bit_address() {
    let ten = Addr::ten(0x2a5).unwrap();
    let model = DesignWareModel::new(ModelConfig::default()).with(ten, eeprom());
    let (sim, mut dw) = world_with(model, cfg());
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 3];
    sim.run(Client::new(ten).write_read(&mut dw, &sim, &[0x05], &mut out))
        .unwrap();
    assert_eq!(out, [0x05 ^ 0x5a, 0x06 ^ 0x5a, 0x07 ^ 0x5a]);
    let t = sim.trace();
    assert!(find_write(&t, IC_TAR.offset, |v| v == 0x2a5 | 1 << 12).is_some());
    assert!(find_write(&t, IC_CON.offset, |v| v & 1 << 4 != 0).is_some());
    // Back to 7-bit: IC_CON's 10-bit bit cleared again.
    let mut b = [0u8; 1];
    let r = sim.run(Client::new(EEPROM).recv(&mut dw, &sim, &mut b));
    assert_eq!(r.unwrap_err().bus_kind(), ErrorKind::NoAck);
    let t = sim.trace();
    let cons = writes(&t, IC_CON.offset);
    assert_eq!(cons.last().unwrap().1 & 1 << 4, 0);
}

#[test]
fn stop_flag_splits_the_transaction() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.bus_mut().clear_events());
    let mut out = [0u8; 2];
    sim.run(dw.transfer(
        &sim,
        &mut [
            Msg::write(EEPROM, &[0x08]).with_flags(MsgFlags::STOP),
            Msg::read(EEPROM, &mut out),
        ],
    ))
    .unwrap();
    assert_eq!(out, [0x08 ^ 0x5a, 0x09 ^ 0x5a]);
    sim.with_device(|d, _| {
        let stops = d
            .bus()
            .events()
            .iter()
            .filter(|e| matches!(e, BusEvent::Stop))
            .count();
        assert_eq!(stops, 2);
    });
}

#[test]
fn consecutive_writes_get_a_restart() {
    // Two writes in one transaction: allowed on a controller that holds
    // the bus with an empty FIFO; the second starts with RESTART.
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.bus_mut().clear_events());
    sim.run(dw.transfer(
        &sim,
        &mut [
            Msg::write(EEPROM, &[0x90, 1]),
            Msg::write(EEPROM, &[0x95, 2]),
        ],
    ))
    .unwrap();
    sim.with_device(|d, _| {
        let e = d.bus().target::<Eeprom>(EEPROM).unwrap();
        assert_eq!((e.data[0x90], e.data[0x95]), (1, 2));
        let starts = d
            .bus()
            .events()
            .iter()
            .filter(|e| matches!(e, BusEvent::Start { .. }))
            .count();
        assert_eq!(starts, 2);
    });
    // Without that ability the transaction is refused before the bus.
    let mut c = cfg();
    c.emptyfifo_hold_master = false;
    let (sim, mut dw) = world_with(DesignWareModel::new(ModelConfig::default()), c);
    bring_up(&sim, &mut dw);
    let r = sim.run(dw.transfer(
        &sim,
        &mut [Msg::write(EEPROM, &[0x90]), Msg::write(EEPROM, &[0x95])],
    ));
    assert_eq!(r, Err(Error::Invalid(Invalid::NoRestart { index: 1 })));
}

#[test]
fn message_checks() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.clear_trace();
    let mut b = [0u8; 1];
    let r = sim.run(dw.transfer(
        &sim,
        &mut [Msg::write(EEPROM, &[0]), Msg::read(EEPROM, &mut [])],
    ));
    assert_eq!(r, Err(Error::Invalid(Invalid::ZeroLength { index: 1 })));
    let r = sim.run(dw.transfer(
        &sim,
        &mut [Msg::write(EEPROM, &[0]), Msg::read(Addr::new(0x51), &mut b)],
    ));
    assert_eq!(r, Err(Error::Invalid(Invalid::AddressChange { index: 1 })));
    let mut tiny = [0u8; 1];
    let r = sim.run(dw.transfer(
        &sim,
        &mut [Msg::read(EEPROM, &mut tiny).with_flags(MsgFlags::RECV_LEN | MsgFlags::PEC)],
    ));
    assert_eq!(
        r,
        Err(Error::Invalid(Invalid::BufferTooSmall { need: 2, have: 1 }))
    );
    assert!(
        sim.trace().is_empty(),
        "rejected before touching the controller"
    );
    assert_eq!(sim.run(dw.transfer(&sim, &mut [])), Ok(()));
}

#[test]
fn interrupt_driven_split_api() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 16];
    let mut msgs = [Msg::write(EEPROM, &[0x20]), Msg::read(EEPROM, &mut out)];
    sim.run(dw.begin(&sim, &msgs)).unwrap();
    // The interrupt context holds only the register handle.
    let irq = dw.irq_handle();
    let mut irqs = 0;
    loop {
        sim.advance(us(5));
        if !sim.irq_asserted() {
            continue;
        }
        irqs += 1;
        let i = irq.take_irq();
        assert_ne!(i, Irq::None);
        assert!(!sim.irq_asserted(), "take_irq silences the line");
        if dw.on_irq(i, &mut msgs) == Progress::Done {
            break;
        }
        assert!(irqs < 100);
    }
    sim.run(dw.end(&sim)).unwrap();
    assert!(
        out.iter()
            .enumerate()
            .all(|(i, b)| *b == (0x20 + i as u8) ^ 0x5a)
    );
    // One RX_FULL for the burst plus TX_EMPTY and STOP: a handful, not one per byte.
    assert!(irqs <= 4, "{irqs} interrupts");
    assert!(!sim.irq_asserted());
}

#[test]
fn intr_mask_quirk_still_transfers() {
    let mut c = cfg();
    c.board.flags |= i2c_designware::Flags::INTR_MASK;
    let (sim, mut dw) = world_with(DesignWareModel::new(small_fifo()).with(EEPROM, eeprom()), c);
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 20];
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut out))
        .unwrap();
    assert_eq!(out[19], 0x13 ^ 0x5a);
}
