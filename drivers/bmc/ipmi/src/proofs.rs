//! Kani bounded proofs for the pure functions and the state machines.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-ipmi`. Each harness states a property over all
//! inputs of the given width; symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.
//!
//! The state-machine harnesses drive `KcsSm`/`BtSm` through their public
//! API only (`start`, `event` under `step`, `take_result`) with a register
//! file whose every byte is symbolic at every step: whatever a BMC (or a
//! bus returning garbage) puts in the status and data registers, a step
//! never panics, never indexes outside its buffers, and `take_result`
//! never claims more bytes than it wrote.

#![allow(dead_code)]

use hw::{ArrayMmio, Mmio};

use crate::bt::{BtSm, BtState, BtTiming, MAX_BT_REQUEST};
use crate::kcs::{KcsSm, KcsState, KcsTiming, MAX_KCS_WRITE_SIZE};
use crate::regs::{BT_DATA, KcsStatus, RegLayout, kcs_state};
use crate::sm::{SmResult, StartError, SystemInterface};
use crate::wire::device_id::{BT_CAPABILITIES_LEN, DEVICE_ID_FULL_LEN, DEVICE_ID_MIN_LEN};
use crate::wire::msg::{EncodeError, netfn_lun, split_netfn_lun};
use crate::wire::{BtCapabilities, CompletionCode, DeviceId, Request, Response};

/// The netfn/LUN byte splits and joins losslessly for every byte, and a
/// joined value always masks the LUN to two bits.
#[kani::proof]
fn netfn_lun_roundtrip() {
    let b: u8 = kani::any();
    let (netfn, lun) = split_netfn_lun(b);
    assert!(netfn < 0x40 && lun < 4);
    assert_eq!(netfn_lun(netfn, lun), b);
    let n: u8 = kani::any();
    let l: u8 = kani::any();
    kani::assume(n < 0x40);
    assert_eq!(split_netfn_lun(netfn_lun(n, l)), (n, l & 3));
}

/// `kcs_state` is the `STATE` field of the status bitfield, `GET_STATUS_STATE`.
#[kani::proof]
fn kcs_state_is_the_field() {
    let s: u8 = kani::any();
    assert_eq!(kcs_state(s), KcsStatus(s).get(KcsStatus::STATE));
    assert!(kcs_state(s) < 4);
}

/// For every valid layout, register `n` (of the three BT uses) sits at
/// `n * regspacing`, the span covers each access, and a write is read back
/// through the same layout.
#[kani::proof]
fn reg_layout_roundtrip() {
    let layout = RegLayout {
        regspacing: kani::any(),
        regsize: kani::any(),
        regshift: kani::any(),
    };
    kani::assume(layout.regspacing <= 4);
    if !layout.is_valid() {
        return;
    }
    assert!(matches!(layout.regsize, 1 | 2 | 4));
    assert!(layout.regshift < layout.regsize * 8);
    let idx: u8 = kani::any();
    kani::assume(idx < 3);
    let off = layout.offset(idx);
    assert_eq!(off, usize::from(idx) * usize::from(layout.regspacing));
    assert!(off + usize::from(layout.regsize) <= layout.span(3));
    assert_eq!(
        layout.span(3),
        2 * usize::from(layout.regspacing) + usize::from(layout.regsize)
    );
    // Natural alignment of the access (spacing is a multiple of size here).
    kani::assume(layout.regspacing % layout.regsize == 0);
    let m = ArrayMmio::<4>::new();
    let v: u8 = kani::any();
    layout.write(&m, idx, v);
    assert_eq!(layout.read(&m, idx), v);
}

/// `firmware_minor` is the two decimal digits of a valid BCD byte and
/// `None` for any other.
#[kani::proof]
fn firmware_minor_is_bcd_or_none() {
    let b: u8 = kani::any();
    let d = DeviceId::decode(&[0, 0, 0, b, 0x02, 0]).unwrap();
    match d.firmware_minor() {
        Some(v) => {
            assert!((b >> 4) <= 9 && (b & 0xf) <= 9);
            assert_eq!(v, (b >> 4) * 10 + (b & 0xf));
        }
        None => assert!((b >> 4) > 9 || (b & 0xf) > 9),
    }
}

/// `Request::encode` either fails for exactly Linux's reasons or writes
/// `2 + data.len()` bytes that `Request::decode` reads back unchanged.
#[kani::proof]
#[kani::unwind(10)]
fn request_encode_decode() {
    let data: [u8; 4] = kani::any();
    let dlen: usize = kani::any();
    kani::assume(dlen <= 4);
    let req = Request {
        netfn: kani::any(),
        lun: kani::any(),
        cmd: kani::any(),
        data: &data[..dlen],
    };
    let mut out = [0u8; 8];
    let olen: usize = kani::any();
    kani::assume(olen <= 8);
    match req.encode(&mut out[..olen]) {
        Ok(n) => {
            assert!(req.is_valid());
            assert_eq!(n, 2 + dlen);
            assert_eq!(Request::decode(&out[..n]), Some(req));
        }
        Err(EncodeError::FieldOutOfRange) => assert!(req.netfn >= 0x40 || req.lun >= 4),
        Err(EncodeError::BufferTooSmall { need, have }) => {
            assert_eq!((need, have), (2 + dlen, olen));
            assert!(olen < need);
        }
        Err(EncodeError::TooLong { .. }) => unreachable!(),
    }
}

/// `Response::decode` accepts exactly 3.. bytes, re-encodes to the same
/// bytes, and `answers` is the netfn+1/cmd rule.
#[kani::proof]
#[kani::unwind(10)]
fn response_decode_encode() {
    let bytes: [u8; 8] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 8);
    match Response::decode(&bytes[..len]) {
        None => assert!(len < 3),
        Some(r) => {
            assert!(len >= 3);
            assert_eq!(r.len(), len);
            assert_eq!(r.is_ok(), bytes[2] == 0);
            let mut out = [0u8; 8];
            assert_eq!(r.encode(&mut out), Ok(len));
            assert_eq!(&out[..len], &bytes[..len]);
            let req = Request::new(kani::any(), kani::any());
            kani::assume(req.netfn < 0x40);
            assert_eq!(
                r.answers(&req),
                r.netfn == (req.netfn | 1) && r.cmd == req.cmd
            );
        }
    }
}

/// `ipmi_demangle_device_id`: anything of 6.. bytes decodes; the ids are
/// present from 11 bytes, the aux revision from 15; encode reproduces the
/// bytes it was decoded from (up to the length encode chooses).
#[kani::proof]
#[kani::unwind(17)]
fn device_id_decode_encode() {
    let bytes: [u8; DEVICE_ID_FULL_LEN] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= DEVICE_ID_FULL_LEN);
    match DeviceId::decode(&bytes[..len]) {
        Err(_) => assert!(len < DEVICE_ID_MIN_LEN),
        Ok(d) => {
            assert!(len >= DEVICE_ID_MIN_LEN);
            assert_eq!(d.aux_firmware_revision.is_some(), len == DEVICE_ID_FULL_LEN);
            assert!(d.manufacturer_id < 1 << 24);
            assert!(
                d.ipmi_major() < 16
                    && d.ipmi_minor() < 16
                    && d.firmware_minor().is_none_or(|v| v <= 99)
            );
            let (enc, n) = d.encode();
            assert_eq!(DeviceId::decode(&enc[..n]), Ok(d));
            // The mandatory six bytes always survive; the ids only when
            // present (a 6..=10-byte answer re-encodes them as zero).
            assert_eq!(&enc[..DEVICE_ID_MIN_LEN], &bytes[..DEVICE_ID_MIN_LEN]);
            if len >= 11 {
                assert_eq!(&enc[..n], &bytes[..n]);
            }
        }
    }
}

/// Get BT Interface Capabilities decodes from 5.. bytes and round-trips.
#[kani::proof]
#[kani::unwind(8)]
fn bt_capabilities_roundtrip() {
    let bytes: [u8; 6] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 6);
    match BtCapabilities::decode(&bytes[..len]) {
        None => assert!(len < BT_CAPABILITIES_LEN),
        Some(c) => {
            assert_eq!(
                c.encode(),
                [bytes[0], bytes[1], bytes[2], bytes[3], bytes[4]]
            );
            assert_eq!(BtCapabilities::decode(&c.encode()), Some(c));
        }
    }
}

/// The refusals map to four distinct completion codes, none of them success.
#[kani::proof]
fn start_error_codes_distinct() {
    let all = [
        StartError::TooShort,
        StartError::TooLong,
        StartError::NotIdle,
        StartError::Busy,
    ];
    let i: usize = kani::any();
    let j: usize = kani::any();
    kani::assume(i < 4 && j < 4);
    let (a, b) = (all[i].completion_code(), all[j].completion_code());
    assert!(!a.is_ok());
    assert_eq!(a == b, i == j);
    assert_ne!(a, CompletionCode(0));
}

fn kcs() -> KcsSm {
    KcsSm::new(RegLayout::DEFAULT, KcsTiming::LINUX)
}

fn bt() -> BtSm {
    BtSm::new(RegLayout::DEFAULT, BtTiming::LINUX)
}

/// Fill the register window with symbolic bytes (status/control, data,
/// interrupt mask, all garbage the device might present).
fn symbolic_regs(m: &ArrayMmio<1>) {
    m.set_word(0, kani::any());
}

/// `start_kcs_transaction`: refuses short, long and busy requests and
/// otherwise arms `START_OP` with the whole request to write.
#[kani::proof]
#[kani::unwind(6)]
fn kcs_start_rules() {
    let mut k = kcs();
    let data: [u8; 4] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 4);
    let r = k.start(&data[..len]);
    if len < 2 {
        assert_eq!(r, Err(StartError::TooShort));
        assert!(k.is_idle());
    } else {
        assert_eq!(r, Ok(()));
        assert_eq!(k.state(), KcsState::StartOp);
        assert_eq!(k.write_remaining(), len);
        assert_eq!(k.start(&data[..len]), Err(StartError::NotIdle));
    }
    let big = [0u8; MAX_KCS_WRITE_SIZE + 1];
    assert_eq!(kcs().start(&big), Err(StartError::TooLong));
}

fn any_kcs_state() -> KcsState {
    const ALL: [KcsState; 11] = [
        KcsState::Idle,
        KcsState::StartOp,
        KcsState::WaitWriteStart,
        KcsState::WaitWrite,
        KcsState::WaitWriteEnd,
        KcsState::WaitRead,
        KcsState::Error0,
        KcsState::Error1,
        KcsState::Error2,
        KcsState::Error3,
        KcsState::Hosed,
    ];
    let i: usize = kani::any();
    kani::assume(i < ALL.len());
    ALL[i]
}

fn any_bt_state() -> BtState {
    const ALL: [BtState; 13] = [
        BtState::Idle,
        BtState::XactionStart,
        BtState::WriteBytes,
        BtState::WriteConsume,
        BtState::ReadWait,
        BtState::ClearB2h,
        BtState::ReadBytes,
        BtState::Reset1,
        BtState::Reset2,
        BtState::Reset3,
        BtState::Restart,
        BtState::PrintMe,
        BtState::LongBusy,
    ];
    let i: usize = kani::any();
    kani::assume(i < ALL.len());
    ALL[i]
}

/// From any state of a loaded transaction, three `kcs_event`s against
/// arbitrary register contents and arbitrary elapsed times never panic,
/// never write past the request or read past the response buffer, and
/// leave a result of at least the three bytes `get_kcs_result` promises.
#[kani::proof]
#[kani::unwind(6)]
fn kcs_steps_are_total() {
    let m = ArrayMmio::<1>::new();
    let mut k = kcs();
    let req: [u8; 3] = kani::any();
    let len: usize = kani::any();
    kani::assume((2..=3).contains(&len));
    k.start(&req[..len]).unwrap();
    k.force_state(any_kcs_state());
    let mut i = 0;
    while i < 3 {
        symbolic_regs(&m);
        let t: i64 = kani::any();
        kani::assume((0..=10_000_000).contains(&t));
        let r = k.event(&m, t);
        assert!(k.write_remaining() <= len);
        assert!(k.read_len() <= MAX_KCS_WRITE_SIZE);
        if r == SmResult::Hosed {
            assert!(k.is_idle());
        }
        i += 1;
    }
    let mut out = [0u8; 8];
    let olen: usize = kani::any();
    kani::assume(olen <= 8);
    let n = k.take_result(&mut out[..olen]);
    assert!(n <= olen);
    if olen >= 3 {
        assert!(n >= 3);
    }
}

/// `bt_start_transaction` frames `[len + 1, netfn/lun, seq, cmd, ..]`,
/// bumps the sequence number, and refuses short or busy requests.
#[kani::proof]
#[kani::unwind(6)]
fn bt_start_rules() {
    let mut b = bt();
    let data: [u8; 4] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 4);
    let seq = b.seq();
    let r = b.start(&data[..len]);
    if len < 2 {
        assert_eq!(r, Err(StartError::TooShort));
        assert_eq!(b.seq(), seq);
    } else {
        assert_eq!(r, Ok(()));
        assert_eq!(b.state(), BtState::XactionStart);
        assert_eq!(b.seq(), seq.wrapping_add(1));
        assert_eq!(b.start(&data[..len]), Err(StartError::NotIdle));
        // Until the BMC answers, the result is the pre-forced "unspecified".
        let mut out = [0u8; 4];
        assert_eq!(b.take_result(&mut out), 3);
        assert_eq!(
            out[..3],
            [data[0] | 4, data[1], CompletionCode::UNSPECIFIED.0]
        );
    }
    // The length byte cannot wrap: one past `MAX_BT_REQUEST` is refused.
    let big = [0u8; MAX_BT_REQUEST + 1];
    assert_eq!(bt().start(&big), Err(StartError::TooLong));
}

/// Registers that read as anything every time, but for a data register that
/// never says more than `most`, which bounds the read and drain loops.
struct AnyRegs {
    most: u8,
}
impl Mmio for AnyRegs {
    fn read8(&self, offset: usize) -> u8 {
        let v = kani::any();
        kani::assume(offset != usize::from(BT_DATA) || v <= self.most);
        v
    }
    fn write8(&self, _: usize, _: u8) {}
    fn read16(&self, _: usize) -> u16 {
        unreachable!()
    }
    fn write16(&self, _: usize, _: u16) {
        unreachable!()
    }
    fn read32(&self, _: usize) -> u32 {
        unreachable!()
    }
    fn write32(&self, _: usize, _: u32) {
        unreachable!()
    }
}

/// One `bt_event` from any state (`PRINTME` and the reset states included)
/// against arbitrary registers, after any time: it never panics and leaves
/// such a state, so any number of them do. `bt_result_fits` takes it from
/// there.
#[kani::proof]
#[kani::unwind(10)]
fn bt_steps_are_total() {
    let mut b = BtSm::any(RegLayout::DEFAULT, any_bt_state());
    let t: i64 = kani::any();
    kani::assume((0..=BtSm::LONGEST).contains(&t));
    let _ = b.event(&AnyRegs { most: 6 }, t);
    assert!(b.valid());
}

/// From any state, `take_result` stays within `out` and returns at least the
/// three bytes it promises, or nothing if they do not fit.
#[kani::proof]
#[kani::unwind(10)]
fn bt_result_fits() {
    let mut b = BtSm::any(RegLayout::DEFAULT, any_bt_state());
    let mut out = [0u8; 8];
    let olen: usize = kani::any();
    kani::assume(olen <= 8);
    let n = b.take_result(&mut out[..olen]);
    assert!(n <= olen);
    assert_eq!(n >= 3, olen >= 3);
    assert!(b.valid());
}

/// `step(now)` turns the caller's clock into Linux's elapsed-microsecond
/// countdown unit: for every pair of instants it is total, never negative,
/// zero for a first step or a clock that went backwards, and exactly the
/// whole microseconds between them otherwise.
#[kani::proof]
fn elapsed_us_is_the_microseconds_between_steps() {
    let last: u64 = kani::any();
    let now: u64 = kani::any();
    let e = crate::sm::elapsed_us(
        Some(hw::Instant::from_nanos(last)),
        hw::Instant::from_nanos(now),
    );
    assert!((0..=BtSm::LONGEST).contains(&e));
    if now <= last {
        assert_eq!(e, 0);
    } else {
        assert_eq!(e as u64, (now - last) / 1000);
    }
    assert_eq!(crate::sm::elapsed_us(None, hw::Instant::from_nanos(now)), 0);
}
