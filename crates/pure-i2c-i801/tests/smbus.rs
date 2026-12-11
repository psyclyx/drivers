//! Scenario tests: every transaction type against the q35 model, with
//! Linux's register sequences.

#![allow(clippy::many_single_char_names, clippy::verbose_bit_mask)]

mod common;

use common::*;
use pure_i2c::smbus::pec;
use pure_i2c::{Adapter, Addr, Client, Data, Func, Protocol, ReadWrite, Smbus as _, Xfer};
use pure_i2c_i801::regs::{
    SMBAUXCTL, SMBBLKDAT, SMBHSTADD, SMBHSTCMD, SMBHSTCNT, SMBHSTDAT0, SMBHSTDAT1, SMBHSTSTS,
    SMBSLVCMD, SMBSLVSTS, pci::SMBHSTCFG,
};
use pure_i2c_i801::{Error, Features, quirks::FEATURES_ICH5};
use pure_i2c_model::{CrcEcho, Eeprom};
use pure_sim::{Access, Width};

#[test]
fn attach_reads_the_table_and_writes_nothing() {
    let (sim, smbus) = world();
    assert_eq!(smbus.config().features, FEATURES_ICH5);
    assert!(
        sim.trace()
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
    // The all-ones test reads SMBHSTCNT, not SMBHSTSTS (whose read takes
    // the INUSE semaphore).
    assert_eq!(sim.with_device(|d, _| d.status()), 0);
    let f = smbus.functionality();
    for want in [
        Func::SMBUS_QUICK,
        Func::SMBUS_BYTE_DATA,
        Func::SMBUS_WORD_DATA,
        Func::SMBUS_BLOCK_DATA,
        Func::SMBUS_I2C_BLOCK,
        Func::SMBUS_PEC,
        Func::SMBUS_BLOCK_PROC_CALL,
        Func::SMBUS_HOST_NOTIFY,
    ] {
        assert!(f.contains(want), "{want:?}");
    }
    assert!(!f.contains(Func::I2C));
}

#[test]
fn init_pci_enables_the_host_with_smbus_timing_and_saves_state() {
    let mut m = q35_model();
    m.config_write32(0x40, 0x04); // firmware left I2C_EN set and the host off
    let (sim, mut smbus) = world_with(m, |c| c);
    sim.with_device(|d, _| d.config_write32(0x40, 0x04));
    let saved = smbus.init_pci(&sim).unwrap();
    assert_eq!(saved.hstcfg, 0x04);
    assert_eq!(
        sim.with_device(|d, _| d.hstcfg().0),
        0x01,
        "HST_EN, I2C_EN clear"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("enabling SMBus device"))
    );
    // AUXCTL CRC and E32B cleared.
    let t = sim.trace();
    assert!(find_write(&t, SMBAUXCTL.offset, |v| v & 3 == 0).is_some());
    smbus.restore();
    assert_eq!(sim.with_device(|d, _| d.hstcfg().0), 0x04, "restored");
}

#[test]
fn quick_probe_finds_exactly_the_eeproms() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let mut found = vec![];
    for a in 0x08..0x78u8 {
        let c = Client::new(Addr::new(a));
        match sim.run(c.quick(&mut smbus, &sim, ReadWrite::Write)) {
            Ok(()) => found.push(a),
            Err(e) => assert_eq!(
                pure_i2c::BusError::kind(&e),
                pure_i2c::ErrorKind::NoAck,
                "{a:#x}: {e}"
            ),
        }
    }
    assert_eq!(
        found,
        [0x2c, 0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57]
    );
}

#[test]
fn byte_data_follows_linuxs_register_sequence() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.clear_trace();
    let b = sim
        .run(spd0().read_byte_data(&mut smbus, &sim, 0x42))
        .unwrap();
    assert_eq!(b, 0x42);
    let t = sim.trace();
    // i801_check_pre reads the status first; then AUXCTL (CRC off), the
    // address with R, the command, START with I801_BYTE_DATA, polling,
    // DAT0, and the final INUSE | STATUS_FLAGS write.
    assert!(matches!(t[0], Access::Read { offset: 0, .. }));
    let add = find_write(&t, SMBHSTADD.offset, |v| v == 0xa1).unwrap();
    let cmd = find_write(&t, SMBHSTCMD.offset, |v| v == 0x42).unwrap();
    let start = find_write(&t, SMBHSTCNT.offset, |v| v == 0x48).unwrap();
    assert!(add < cmd && cmd < start);
    let last = t
        .iter()
        .rposition(|a| matches!(a, Access::Write { offset: 0, .. }))
        .unwrap();
    assert_eq!(
        writes(&t, SMBHSTSTS.offset).last(),
        Some(&(Width::W8, 0xde))
    );
    assert_eq!(last, t.len() - 1);

    sim.run(spd0().write_byte_data(&mut smbus, &sim, 0x80, 0x99))
        .unwrap();
    assert_eq!(spd0_data(&sim)[0x80], 0x99);
}

#[test]
fn word_byte_and_process_call() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = spd0();
    assert_eq!(
        sim.run(c.read_word_data(&mut smbus, &sim, 0x10)).unwrap(),
        0x1110
    );
    sim.run(c.write_word_data(&mut smbus, &sim, 0x20, 0xbeef))
        .unwrap();
    assert_eq!(&spd0_data(&sim)[0x20..0x22], &[0xef, 0xbe]);
    // Send Byte sets the EEPROM's offset; Receive Byte streams from it.
    sim.run(c.write_byte(&mut smbus, &sim, 0x30)).unwrap();
    assert_eq!(sim.run(c.read_byte(&mut smbus, &sim)).unwrap(), 0x30);
    assert_eq!(sim.run(c.read_byte(&mut smbus, &sim)).unwrap(), 0x31);
    // Process call: write cmd, word; read a word back (the EEPROM answers
    // from after what was written).
    let w = sim
        .run(c.process_call(&mut smbus, &sim, 0x40, 0x1234))
        .unwrap();
    assert_eq!(&spd0_data(&sim)[0x40..0x42], &[0x34, 0x12]);
    assert_eq!(w, 0x4342);
    let t = sim.trace();
    assert!(
        find_write(&t, SMBHSTCNT.offset, |v| v == 0x50).is_some(),
        "I801_PROC_CALL"
    );
}

#[test]
fn block_write_and_read_through_the_block_buffer() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = spd0();
    let payload: Vec<u8> = (0..32).map(|i| 0xa0 ^ i).collect();
    sim.clear_trace();
    sim.run(c.write_block_data(&mut smbus, &sim, 0x60, &payload))
        .unwrap();
    let t = sim.trace();
    assert_eq!(count_writes(&t, SMBBLKDAT.offset), 32);
    assert!(
        find_write(&t, SMBAUXCTL.offset, |v| v & 2 != 0).is_some(),
        "E32B on"
    );
    assert_eq!(
        writes(&t, SMBAUXCTL.offset).last().unwrap().1 & 2,
        0,
        "E32B off"
    );
    let d = spd0_data(&sim);
    assert_eq!(d[0x60], 32);
    assert_eq!(&d[0x61..0x81], &payload[..]);
    // Block read at the count byte gives the block back.
    let mut out = [0u8; 32];
    let n = sim
        .run(c.read_block_data(&mut smbus, &sim, 0x60, &mut out))
        .unwrap();
    assert_eq!(n, 32);
    assert_eq!(&out[..], &payload[..]);
    let short = sim.run(c.read_block_data(&mut smbus, &sim, 0x60, &mut [0u8; 4]));
    assert_eq!(
        short.map_err(|e| pure_i2c::BusError::kind(&e)),
        Err(pure_i2c::ErrorKind::Overflow)
    );
}

#[test]
fn block_read_byte_by_byte_learns_the_length_from_dat0() {
    let (sim, mut smbus) = world_no_buffer();
    bring_up(&sim, &mut smbus);
    assert!(!smbus.features().contains(Features::BLOCK_BUFFER));
    assert!(
        !smbus.features().contains(Features::BLOCK_PROC),
        "needs the buffer"
    );
    let c = spd0();
    sim.run(c.write_block_data(&mut smbus, &sim, 0x10, &[7, 8, 9]))
        .unwrap();
    let d = spd0_data(&sim);
    assert_eq!(&d[0x10..0x14], &[3, 7, 8, 9]);
    sim.clear_trace();
    let mut out = [0u8; 32];
    let n = sim
        .run(c.read_block_data(&mut smbus, &sim, 0x10, &mut out))
        .unwrap();
    assert_eq!(&out[..n], &[7, 8, 9]);
    let t = sim.trace();
    assert!(
        find_write(&t, SMBHSTCNT.offset, |v| v == 0x54).is_some(),
        "BLOCK_DATA|START"
    );
    assert!(
        find_write(&t, SMBHSTCNT.offset, |v| v == 0x34).is_some(),
        "LAST_BYTE"
    );
    assert_eq!(
        writes(&t, SMBHSTSTS.offset)
            .iter()
            .filter(|w| w.1 == 0x80)
            .count(),
        3,
        "one BYTE_DONE per byte"
    );
    // Block process call needs the buffer.
    let r = sim.run(c.block_process_call(&mut smbus, &sim, 0, &[1], &mut out));
    assert!(matches!(
        r,
        Err(pure_i2c::SmbusError::Bus(Error::Unsupported(_)))
    ));
}

#[test]
fn i2c_block_read_and_write() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = spd0();
    for len in [1usize, 2, 5, 32] {
        let mut out = vec![0u8; len];
        sim.clear_trace();
        let n = sim
            .run(c.read_i2c_block_data(&mut smbus, &sim, 0x90, &mut out))
            .unwrap();
        assert_eq!(n, len);
        let want: Vec<u8> = (0x90..0x90 + len as u8).collect();
        assert_eq!(out, want, "len {len}");
        let t = sim.trace();
        // The command goes in DAT1 and R/W# stays clear (no SPD_WD).
        assert!(find_write(&t, SMBHSTDAT1.offset, |v| v == 0x90).is_some());
        assert!(find_write(&t, SMBHSTADD.offset, |v| v == 0xa0).is_some());
        let first_start = find_write(&t, SMBHSTCNT.offset, |v| v & 0x40 != 0).unwrap();
        let Access::Write { value, .. } = t[first_start] else {
            unreachable!()
        };
        assert_eq!(
            value & 0x20 != 0,
            len == 1,
            "LAST_BYTE up front only for one byte"
        );
    }
    // I2C block write: I2C_EN around it, restored after.
    let before = sim.with_device(|d, _| d.hstcfg().0);
    sim.run(c.write_i2c_block_data(&mut smbus, &sim, 0xc0, &[1, 2, 3, 4]))
        .unwrap();
    assert_eq!(
        &spd0_data(&sim)[0xc0..0xc4],
        &[1, 2, 3, 4],
        "no count byte with I2C_EN"
    );
    assert_eq!(sim.with_device(|d, _| d.stats().i2c_en_starts), 1);
    assert_eq!(sim.with_device(|d, _| d.hstcfg().0), before);
}

#[test]
fn block_process_call_through_the_buffer() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = spd0();
    // The EEPROM stores [count, bytes] at 0x20 and answers from 0x23:
    // pre-load a block there.
    sim.run(c.write_block_data(&mut smbus, &sim, 0x23, &[0xd0, 0xd1]))
        .unwrap();
    let mut out = [0u8; 32];
    let n = sim
        .run(c.block_process_call(&mut smbus, &sim, 0x20, &[5, 6], &mut out))
        .unwrap();
    assert_eq!(&out[..n], &[0xd0, 0xd1]);
    assert_eq!(&spd0_data(&sim)[0x20..0x23], &[2, 5, 6]);
}

#[test]
fn hardware_pec_on_writes_and_reads() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = Client::new(ECHO).with_pec(true);
    sim.clear_trace();
    sim.run(c.write_byte_data(&mut smbus, &sim, 0x01, 0x55))
        .unwrap();
    let t = sim.trace();
    assert!(
        find_write(&t, SMBAUXCTL.offset, |v| v & 1 != 0).is_some(),
        "CRC on"
    );
    assert_eq!(
        writes(&t, SMBAUXCTL.offset).last().unwrap().1 & 1,
        0,
        "CRC off after"
    );
    let echo = sim.with_device(|d, _| d.bus().target::<CrcEcho>(ECHO).unwrap().clone());
    assert_eq!(echo.last_write_pec_ok, Some(true));
    assert_eq!(echo.last_write_len, 3);
    // Reads: the echo target is PEC-correct for any length.
    let b = sim.run(c.read_byte_data(&mut smbus, &sim, 0x07)).unwrap();
    assert_eq!(b, pec(0, &[0x58, 0x07, 0x59]));
    sim.run(c.read_word_data(&mut smbus, &sim, 0x07)).unwrap();
    // Without PEC nothing extra is read and CRC stays off.
    sim.clear_trace();
    Client::new(ECHO)
        .read_byte_data(&mut smbus, &sim, 0)
        .pipe(|f| sim.run(f))
        .unwrap();
    assert!(find_write(&sim.trace(), SMBAUXCTL.offset, |v| v & 1 != 0).is_none());
}

#[test]
fn raw_xfer_and_data_layout() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let x = Xfer::new(SPD0, ReadWrite::Read, 0x05, Protocol::WordData);
    let mut d = Data::new();
    sim.run(smbus.smbus_xfer(&sim, &x, &mut d)).unwrap();
    assert_eq!(d.word(), 0x0605);
    let mut d = Data::with_len(0);
    let x = Xfer::new(SPD0, ReadWrite::Write, 0, Protocol::BlockData);
    assert_eq!(
        sim.run(smbus.smbus_xfer(&sim, &x, &mut d)),
        Err(Error::Invalid(pure_i2c_i801::Invalid::BlockLength(0)))
    );
    let x = Xfer::new(
        Addr::ten(0x150).unwrap(),
        ReadWrite::Read,
        0,
        Protocol::ByteData,
    );
    assert!(matches!(
        sim.run(smbus.smbus_xfer(&sim, &x, &mut Data::new())),
        Err(Error::Unsupported(_))
    ));
}

#[test]
fn host_notify_is_latched_acknowledged_and_restored() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    assert!(smbus.enable_host_notify());
    let t = sim.trace();
    assert_eq!(writes(&t, SMBSLVCMD.offset).last().unwrap().1, 0x05);
    assert!(find_write(&t, SMBSLVSTS.offset, |v| v == 1).is_some());
    assert_eq!(smbus.poll_host_notify(), None);
    sim.with_device(|d, _| d.host_notify(0x2a, 0x1234));
    assert!(sim.irq_asserted());
    let n = smbus.poll_host_notify().unwrap();
    assert_eq!(n.addr, Addr::new(0x2a));
    assert_eq!(n.data, 0x1234);
    assert!(!sim.irq_asserted(), "acknowledged");
    assert_eq!(smbus.poll_host_notify(), None);
    smbus.restore();
    assert_eq!(sim.with_device(|d, _| d.slvcmd()), 0);
}

#[test]
fn no_irq_line_means_no_host_notify() {
    let (sim, mut smbus) = world_with(q35_model(), |c| c.with_irq(false));
    bring_up(&sim, &mut smbus);
    assert!(!smbus.features().contains(Features::HOST_NOTIFY));
    assert!(!smbus.enable_host_notify());
    assert!(!smbus.functionality().contains(Func::SMBUS_HOST_NOTIFY));
}

#[test]
fn spd_write_disable_sets_the_read_bit_and_blocks_writes() {
    let (sim, mut smbus) = world_with(spd_wd_model(), |c| c);
    bring_up(&sim, &mut smbus);
    assert!(smbus.spd_write_disabled());
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("SPD Write Disable"))
    );
    sim.clear_trace();
    let mut out = [0u8; 4];
    sim.run(spd0().read_i2c_block_data(&mut smbus, &sim, 0x10, &mut out))
        .unwrap();
    assert_eq!(out, [0x10, 0x11, 0x12, 0x13]);
    assert!(find_write(&sim.trace(), SMBHSTADD.offset, |v| v == 0xa1).is_some());
    let r = sim.run(spd0().write_byte_data(&mut smbus, &sim, 0, 0));
    assert!(r.is_err());
    assert_eq!(spd0_data(&sim)[0], 0);
}

#[test]
fn eeprom_contents_survive_many_transactions() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = Client::new(Addr::new(0x57));
    for i in 0..=255u8 {
        sim.run(c.write_byte_data(&mut smbus, &sim, i, i.wrapping_mul(7)))
            .unwrap();
    }
    let mut all = vec![];
    for off in (0..=255u8).step_by(32) {
        let mut b = [0u8; 32];
        sim.run(c.read_i2c_block_data(&mut smbus, &sim, off, &mut b))
            .unwrap();
        all.extend_from_slice(&b);
    }
    let want: Vec<u8> = (0..=255u8).map(|i| i.wrapping_mul(7)).collect();
    assert_eq!(all, want);
    let e = sim.with_device(|d, _| d.bus().target::<Eeprom>(Addr::new(0x57)).unwrap().writes);
    assert_eq!(e, 512 + 8, "two per byte write, one offset per block read");
    // SMBHSTDAT0 carried every byte written.
    assert!(count_writes(&sim.trace(), SMBHSTDAT0.offset) >= 256);
    let _ = SMBHSTCFG;
}

trait Pipe: Sized {
    fn pipe<R>(self, f: impl FnOnce(Self) -> R) -> R {
        f(self)
    }
}
impl<T> Pipe for T {}

/// QEMU's `pm_smbus` ends an I2C block read with `INTR` instead of a last
/// `BYTE_DONE`; the driver must not time out there (found running the
/// q35 scenario).
#[test]
fn i2c_block_read_survives_qemus_last_byte_semantics() {
    let mut m = pure_i2c_i801_model::I801Model::new(pure_i2c_i801_model::ModelConfig {
        qemu_last_byte: true,
        ..pure_i2c_i801_model::ModelConfig::q35()
    });
    m.bus_mut().attach(SPD0, Eeprom::from_fn(|i| i));
    let (sim, mut smbus) = world_with(m, |c| c);
    bring_up(&sim, &mut smbus);
    for len in [1usize, 2, 16, 32] {
        let mut out = vec![0u8; len];
        let t0 = sim.now();
        sim.run(spd0().read_i2c_block_data(&mut smbus, &sim, 0x40, &mut out))
            .unwrap();
        assert_eq!(
            out,
            (0x40..0x40 + len as u8).collect::<Vec<_>>(),
            "len {len}"
        );
        assert!(sim.now() - t0 < ms(20), "no timeout");
    }
}
