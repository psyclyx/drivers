//! Property tests: the pure decisions against reference models, and
//! random transaction sequences through the controller model against a
//! reference EEPROM.

mod common;

use common::*;
use i2c::{Addr, Data, I2C_SMBUS_BLOCK_MAX, Protocol, ReadWrite, Xfer};
use i2c_i801::quirks::{DISABLEABLE, FEATURES_ICH5, apply_disable, apply_probe};
use i2c_i801::regs::*;
use i2c_i801::xfer::{Mode, SMBUS_LEN_SENTINEL, classify, plan};
use i2c_i801::{Error, Fault, Features};
use proptest::prelude::*;

fn protocol() -> impl Strategy<Value = Protocol> {
    prop::sample::select(Protocol::ALL.to_vec())
}

proptest! {
    /// `plan` against a reference written as a table of what
    /// `i801_access` does per (protocol, direction, features).
    #[test]
    fn plan_matches_reference(
        a in 0u8..0x80, read: bool, pec: bool, proto in protocol(), n: u8,
        feats in 0u32..0x40, spd_wd: bool,
    ) {
        let f = apply_disable(Features(feats), Features::NONE);
        let x = Xfer { addr: Addr::new(a), pec, rw: if read { ReadWrite::Read } else { ReadWrite::Write }, command: 0x11, protocol: proto };
        let got = plan(&x, &Data::with_len(n), f, spd_wd);
        let buffer = f.contains(Features::BLOCK_BUFFER);
        let len_ok = (1..=32).contains(&n);
        let hwpec = f.contains(Features::SMBUS_PEC) && pec && !matches!(proto, Protocol::Quick | Protocol::I2cBlockData);
        let want: Result<(u8, Mode, u8, bool, u8), &str> = match proto {
            Protocol::Quick => Ok((I801_QUICK, Mode::Simple, read as u8, false, 0)),
            Protocol::Byte => Ok((I801_BYTE, Mode::Simple, read as u8, false, 0)),
            Protocol::ByteData => Ok((I801_BYTE_DATA, Mode::Simple, read as u8, false, 0)),
            Protocol::WordData => Ok((I801_WORD_DATA, Mode::Simple, read as u8, false, 0)),
            Protocol::ProcCall => Ok((I801_PROC_CALL, Mode::Simple, 0, false, 0)),
            Protocol::BlockData if read && buffer => Ok((I801_BLOCK_DATA, Mode::BlockBuffer, 1, false, 0)),
            Protocol::BlockData if read => Ok((I801_BLOCK_DATA, Mode::ByteByByte, 1, false, SMBUS_LEN_SENTINEL)),
            Protocol::BlockData | Protocol::BlockProcCall | Protocol::I2cBlockData if !len_ok => Err("len"),
            Protocol::BlockData => Ok((I801_BLOCK_DATA, if buffer { Mode::BlockBuffer } else { Mode::ByteByByte }, 0, false, n)),
            Protocol::BlockProcCall if !buffer => Err("unsupported"),
            Protocol::BlockProcCall => Ok((I801_BLOCK_PROC_CALL, Mode::BlockBuffer, 0, false, n)),
            Protocol::I2cBlockData if read && !f.contains(Features::I2C_BLOCK_READ) => Err("unsupported"),
            Protocol::I2cBlockData if read => Ok((I801_I2C_BLOCK_DATA, Mode::ByteByByte, spd_wd as u8, false, n)),
            Protocol::I2cBlockData => Ok((I801_BLOCK_DATA, Mode::ByteByByte, 0, true, n)),
        };
        match (got, want) {
            (Ok(p), Ok((xact, mode, rbit, i2c_en, len))) => {
                prop_assert_eq!(p.xact, xact);
                prop_assert_eq!(p.mode, mode);
                prop_assert_eq!(p.hstadd, (a << 1) | rbit);
                prop_assert_eq!(p.i2c_en, i2c_en);
                prop_assert_eq!(p.len, len);
                prop_assert_eq!(p.hwpec, hwpec);
            }
            (Err(Error::Invalid(_)), Err("len")) | (Err(Error::Unsupported(_)), Err("unsupported")) => {}
            (g, w) => prop_assert!(false, "got {:?} want {:?}", g, w),
        }
    }

    /// The feature rules: disable only clears the six user bits, BLOCK_PROC
    /// never survives without BLOCK_BUFFER, and probe never adds a bit.
    #[test]
    fn feature_rules(table: u32, disable: u32, smi: bool, irq: bool) {
        let t = Features(table);
        let d = apply_disable(t, Features(disable));
        prop_assert_eq!(d.0 & !DISABLEABLE.0, table & !DISABLEABLE.0);
        prop_assert_eq!(d.0 & !t.0, 0);
        prop_assert!(!d.contains(Features::BLOCK_PROC) || d.contains(Features::BLOCK_BUFFER));
        let p = apply_probe(d, smi, irq);
        prop_assert_eq!(p.0 & !d.0, 0);
        prop_assert_eq!(p.contains(Features::IRQ), d.contains(Features::IRQ) && irq && !smi);
        prop_assert!(!p.contains(Features::HOST_NOTIFY) || p.contains(Features::IRQ));
    }
}

/// `classify` against Linux's ladder written as sequential overrides,
/// over every status byte.
#[test]
fn classify_matches_check_post_for_every_status() {
    for s in 0..=255u8 {
        for crce in [false, true] {
            let mut r: Result<(), Error> = Ok(());
            if s & 0x10 != 0 {
                r = Err(Error::Device(Fault::Killed));
            }
            if s & 0x04 != 0 {
                r = Err(if crce {
                    Error::Device(Fault::Pec)
                } else {
                    Error::Device(Fault::NoResponse)
                });
            }
            if s & 0x08 != 0 {
                r = Err(Error::Device(Fault::ArbitrationLost));
            }
            assert_eq!(classify(s & STATUS_ERROR_FLAGS, crce), r, "{s:#x} {crce}");
        }
    }
}

#[derive(Debug, Clone)]
enum Op {
    WriteByte(u8, u8),
    ReadByte(u8),
    WriteWord(u8, u16),
    ReadWord(u8),
    WriteBlock(u8, Vec<u8>),
    ReadBlock(u8),
    ReadI2c(u8, usize),
    WriteI2c(u8, Vec<u8>),
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (any::<u8>(), any::<u8>()).prop_map(|(a, b)| Op::WriteByte(a, b)),
        any::<u8>().prop_map(Op::ReadByte),
        (any::<u8>(), any::<u16>()).prop_map(|(a, w)| Op::WriteWord(a, w)),
        any::<u8>().prop_map(Op::ReadWord),
        (
            any::<u8>(),
            prop::collection::vec(any::<u8>(), 1..=I2C_SMBUS_BLOCK_MAX)
        )
            .prop_map(|(a, v)| Op::WriteBlock(a, v)),
        any::<u8>().prop_map(Op::ReadBlock),
        (any::<u8>(), 1usize..=32).prop_map(|(a, n)| Op::ReadI2c(a, n)),
        (
            any::<u8>(),
            prop::collection::vec(any::<u8>(), 1..=I2C_SMBUS_BLOCK_MAX)
        )
            .prop_map(|(a, v)| Op::WriteI2c(a, v)),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 48, ..ProptestConfig::default() })]

    /// Random SMBus traffic to an EEPROM through the driver and the
    /// controller model agrees with a plain array, with and without the
    /// block buffer.
    #[test]
    fn eeprom_traffic_matches_reference(ops in prop::collection::vec(op(), 1..24), buffer: bool) {
        let (sim, mut smbus) = if buffer { world() } else { world_no_buffer() };
        bring_up(&sim, &mut smbus);
        let mut mem: [u8; 256] = core::array::from_fn(|i| i as u8);
        let c = spd0();
        let at = |o: u8, i: usize| usize::from(o.wrapping_add(i as u8));
        for op in ops {
            match op {
                Op::WriteByte(o, b) => {
                    sim.run(c.write_byte_data(&mut smbus, &sim, o, b)).unwrap();
                    mem[usize::from(o)] = b;
                }
                Op::ReadByte(o) => {
                    prop_assert_eq!(sim.run(c.read_byte_data(&mut smbus, &sim, o)).unwrap(), mem[usize::from(o)]);
                }
                Op::WriteWord(o, w) => {
                    sim.run(c.write_word_data(&mut smbus, &sim, o, w)).unwrap();
                    mem[at(o, 0)] = w as u8;
                    mem[at(o, 1)] = (w >> 8) as u8;
                }
                Op::ReadWord(o) => {
                    let w = sim.run(c.read_word_data(&mut smbus, &sim, o)).unwrap();
                    prop_assert_eq!(w, u16::from_le_bytes([mem[at(o, 0)], mem[at(o, 1)]]));
                }
                Op::WriteBlock(o, v) => {
                    sim.run(c.write_block_data(&mut smbus, &sim, o, &v)).unwrap();
                    mem[at(o, 0)] = v.len() as u8;
                    for (i, b) in v.iter().enumerate() {
                        mem[at(o, i + 1)] = *b;
                    }
                }
                Op::ReadBlock(o) => {
                    let mut out = [0u8; 32];
                    let r = sim.run(c.read_block_data(&mut smbus, &sim, o, &mut out));
                    let n = mem[usize::from(o)];
                    if (1..=32).contains(&n) {
                        let got = r.unwrap();
                        prop_assert_eq!(got, usize::from(n));
                        for i in 0..got {
                            prop_assert_eq!(out[i], mem[at(o, i + 1)]);
                        }
                    } else {
                        prop_assert!(r.is_err());
                    }
                }
                Op::ReadI2c(o, n) => {
                    let mut out = vec![0u8; n];
                    sim.run(c.read_i2c_block_data(&mut smbus, &sim, o, &mut out)).unwrap();
                    for (i, b) in out.iter().enumerate() {
                        prop_assert_eq!(*b, mem[at(o, i)]);
                    }
                }
                Op::WriteI2c(o, v) => {
                    sim.run(c.write_i2c_block_data(&mut smbus, &sim, o, &v)).unwrap();
                    for (i, b) in v.iter().enumerate() {
                        mem[at(o, i)] = *b;
                    }
                }
            }
        }
        prop_assert_eq!(spd0_data(&sim), mem);
        prop_assert_eq!(sim.with_device(|d, _| d.status()) & 1, 0);
    }
}

#[test]
fn ich5_features_are_the_first_six_bits() {
    assert_eq!(FEATURES_ICH5, DISABLEABLE);
}
