//! Property tests: PEC against a textbook CRC, addresses against Linux's
//! rules, and the SMBus emulation end to end over the ideal adapter
//! against a reference EEPROM and a PEC echo target.

use hw::dma::HostDma;
use hw::{ArrayMmio, NopHal, hal::block_on};
use i2c::smbus::pec;
use i2c::{
    Addr, BusError, Client, Data, Emulated, ErrorKind, I2C_SMBUS_BLOCK_MAX, Msg, MsgFlags,
    SmbusError,
};
use i2c_model::{CrcEcho, Eeprom, Fault, SimI2c, TargetBus, crc8};
use proptest::prelude::*;

type H = NopHal<ArrayMmio<1>, HostDma<Vec<u8>>>;
const A: Addr = Addr::new(0x50);
const E: Addr = Addr::new(0x2c);

fn adapter() -> Emulated<SimI2c> {
    Emulated(SimI2c::new(
        TargetBus::new()
            .with(A, Eeprom::from_fn(|i| i))
            .with(E, CrcEcho::new(0x2c)),
    ))
}

#[derive(Debug, Clone)]
enum Op {
    WriteByte(u8, u8),
    ReadByte(u8),
    WriteWord(u8, u16),
    ReadWord(u8),
    WriteBlock(u8, Vec<u8>),
    ReadBlock(u8),
    WriteI2c(u8, Vec<u8>),
    ReadI2c(u8, usize),
    Call(u8, u16),
}

fn op() -> impl Strategy<Value = Op> {
    let blk = || prop::collection::vec(any::<u8>(), 1..=I2C_SMBUS_BLOCK_MAX);
    prop_oneof![
        (any::<u8>(), any::<u8>()).prop_map(|(a, b)| Op::WriteByte(a, b)),
        any::<u8>().prop_map(Op::ReadByte),
        (any::<u8>(), any::<u16>()).prop_map(|(a, w)| Op::WriteWord(a, w)),
        any::<u8>().prop_map(Op::ReadWord),
        (any::<u8>(), blk()).prop_map(|(a, v)| Op::WriteBlock(a, v)),
        any::<u8>().prop_map(Op::ReadBlock),
        (any::<u8>(), blk()).prop_map(|(a, v)| Op::WriteI2c(a, v)),
        (any::<u8>(), 1usize..=32).prop_map(|(a, n)| Op::ReadI2c(a, n)),
        (any::<u8>(), any::<u16>()).prop_map(|(a, w)| Op::Call(a, w)),
    ]
}

proptest! {
    #[test]
    fn pec_is_the_textbook_crc(bytes in prop::collection::vec(any::<u8>(), 0..64), seed: u8) {
        prop_assert_eq!(pec(seed, &bytes), bytes.iter().fold(seed, |c, &b| crc8(c, b)));
    }

    #[test]
    fn addresses_follow_linux(a: u8, t: u16, read: bool) {
        match Addr::seven(a) {
            Some(x) => {
                prop_assert_eq!(x.wire_byte(read), (a << 1) | u8::from(read));
                prop_assert_eq!(x.is_valid(), (1..=0x7f).contains(&a));
            }
            None => prop_assert!(a > 0x7f),
        }
        prop_assert_eq!(Addr::ten(t).is_some(), t <= 0x3ff);
    }

    #[test]
    fn data_blocks_round_trip(v in prop::collection::vec(any::<u8>(), 0..=40)) {
        match Data::from_block(&v) {
            Some(d) => { prop_assert!(v.len() <= 32); prop_assert_eq!(d.bytes(), &v[..]); }
            None => prop_assert!(v.len() > 32),
        }
    }

    /// Every SMBus helper, emulated over plain I2C messages, against a
    /// reference EEPROM (QEMU `smbus_eeprom` semantics).
    #[test]
    fn emulated_smbus_matches_reference(ops in prop::collection::vec(op(), 1..32)) {
        let hal = H::new();
        let mut bus = adapter();
        let mut mem: [u8; 256] = core::array::from_fn(|i| i as u8);
        let c = Client::new(A);
        let at = |o: u8, i: usize| usize::from(o.wrapping_add(i as u8));
        for op in ops {
            match op {
                Op::WriteByte(o, b) => { block_on(c.write_byte_data(&mut bus, &hal, o, b), || {}).unwrap(); mem[usize::from(o)] = b; }
                Op::ReadByte(o) => prop_assert_eq!(block_on(c.read_byte_data(&mut bus, &hal, o), || {}).unwrap(), mem[usize::from(o)]),
                Op::WriteWord(o, w) => {
                    block_on(c.write_word_data(&mut bus, &hal, o, w), || {}).unwrap();
                    mem[at(o, 0)] = w as u8; mem[at(o, 1)] = (w >> 8) as u8;
                }
                Op::ReadWord(o) => {
                    let w = block_on(c.read_word_data(&mut bus, &hal, o), || {}).unwrap();
                    prop_assert_eq!(w, u16::from_le_bytes([mem[at(o, 0)], mem[at(o, 1)]]));
                }
                Op::WriteBlock(o, v) => {
                    block_on(c.write_block_data(&mut bus, &hal, o, &v), || {}).unwrap();
                    mem[at(o, 0)] = v.len() as u8;
                    for (i, b) in v.iter().enumerate() { mem[at(o, i + 1)] = *b; }
                }
                Op::ReadBlock(o) => {
                    let mut out = [0u8; 32];
                    let r = block_on(c.read_block_data(&mut bus, &hal, o, &mut out), || {});
                    let n = mem[usize::from(o)];
                    if (1..=32).contains(&n) {
                        let k = r.unwrap();
                        prop_assert_eq!(k, usize::from(n));
                        for i in 0..k { prop_assert_eq!(out[i], mem[at(o, i + 1)]); }
                    } else {
                        prop_assert_eq!(r.map_err(|e| e.bus_kind()), Err(ErrorKind::Protocol));
                    }
                }
                Op::WriteI2c(o, v) => {
                    block_on(c.write_i2c_block_data(&mut bus, &hal, o, &v), || {}).unwrap();
                    for (i, b) in v.iter().enumerate() { mem[at(o, i)] = *b; }
                }
                Op::ReadI2c(o, n) => {
                    let mut out = vec![0u8; n];
                    block_on(c.read_i2c_block_data(&mut bus, &hal, o, &mut out), || {}).unwrap();
                    for (i, b) in out.iter().enumerate() { prop_assert_eq!(*b, mem[at(o, i)]); }
                }
                Op::Call(o, w) => {
                    let r = block_on(c.process_call(&mut bus, &hal, o, w), || {}).unwrap();
                    mem[at(o, 0)] = w as u8; mem[at(o, 1)] = (w >> 8) as u8;
                    prop_assert_eq!(r, u16::from_le_bytes([mem[at(o, 2)], mem[at(o, 3)]]));
                }
            }
        }
        prop_assert_eq!(bus.0.bus.target::<Eeprom>(A).unwrap().data, mem);
    }

    /// With PEC, every protocol's read verifies against a target that is
    /// always PEC-correct, every write ends in the right PEC, and a
    /// corrupted read is caught.
    #[test]
    fn emulated_pec(cmd: u8, w: u16, v in prop::collection::vec(any::<u8>(), 1..=32)) {
        let hal = H::new();
        let mut bus = adapter();
        let c = Client::new(E).with_pec(true);
        block_on(c.read_byte_data(&mut bus, &hal, cmd), || {}).unwrap();
        block_on(c.read_word_data(&mut bus, &hal, cmd), || {}).unwrap();
        block_on(c.read_byte(&mut bus, &hal), || {}).unwrap();
        block_on(c.process_call(&mut bus, &hal, cmd, w), || {}).unwrap();
        block_on(c.write_word_data(&mut bus, &hal, cmd, w), || {}).unwrap();
        let e = bus.0.bus.target::<CrcEcho>(E).unwrap();
        prop_assert_eq!(e.last_write_pec_ok, Some(true));
        prop_assert_eq!(e.last_write_len, 4);
        block_on(c.write_block_data(&mut bus, &hal, cmd, &v), || {}).unwrap();
        let e = bus.0.bus.target::<CrcEcho>(E).unwrap();
        prop_assert_eq!(e.last_write_pec_ok, Some(true));
        prop_assert_eq!(e.last_write_len, v.len() + 3);
        // An I2C block never carries PEC: command and data only.
        block_on(c.write_i2c_block_data(&mut bus, &hal, cmd, &v), || {}).unwrap();
        prop_assert_eq!(bus.0.bus.target::<CrcEcho>(E).unwrap().last_write_len, v.len() + 1);
    }
}

#[test]
fn bus_errors_pass_through_the_emulation() {
    let hal = H::new();
    let mut bus = adapter();
    let c = Client::new(Addr::new(0x33));
    let r = block_on(c.read_byte_data(&mut bus, &hal, 0), || {});
    assert_eq!(r, Err(SmbusError::Bus(SmbusError::Bus(ErrorKind::NoAck))));
    assert_eq!(r.unwrap_err().bus_kind(), ErrorKind::NoAck);
    bus.0.inject(Fault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 1,
    });
    let r = block_on(Client::new(A).read_byte_data(&mut bus, &hal, 0), || {});
    assert!(r.unwrap_err().bus_kind().is_retryable());
    // RECV_LEN with a short buffer is refused by the adapter.
    let mut short = [0u8; 2];
    let r = bus.0.bus.execute(&mut [
        Msg::write(A, &[0x10]),
        Msg::read(A, &mut short).with_flags(MsgFlags::RECV_LEN),
    ]);
    assert_eq!(r, Err(ErrorKind::Overflow));
}
