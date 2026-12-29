//! Kani bounded proofs (run with `scripts/kani.sh -p halos-usb-uas`).
//!
//! Each harness exhausts its inputs rather than sampling like the
//! proptests. Symbolic lengths are bounded with `kani::assume` before any
//! arithmetic, and every loop has an explicit unwind bound.

use scsi::Lun;
use usb::wire::ch9::Speed;

use crate::detect::{
    Decline, DeviceInfo, Pipe, PipeSource, Pipes, UasInterface, ss_max_streams, use_uas_driver,
};
use crate::quirks::{ScsiHints, UasFlags};
use crate::tags::{
    Action, Cmd, CmdPhase, DataPhase, Kind, TOKEN_INDEX_MAX, decode_token, residue, token,
};
use crate::wire::desc::{PipeId, pipe_usage_id};
use crate::wire::iu::HostIu;
use crate::wire::{
    CommandIu, ResponseCode, SENSE_BUFFERSIZE, SenseIu, StatusIu, TaskAttribute, TaskManagementIu,
    TmFunction,
};

fn any_kind() -> Kind {
    match kani::any::<u8>() % 5 {
        0 => Kind::Command,
        1 => Kind::Status,
        2 => Kind::DataIn,
        3 => Kind::DataOut,
        _ => Kind::TaskManagement,
    }
}

/// Every Command IU (any tag, priority, attribute, additional length,
/// LUN, CDB) decodes back to itself.
#[kani::proof]
fn command_iu_roundtrip() {
    let prio: u8 = kani::any();
    let attr: u8 = kani::any();
    let add: u8 = kani::any();
    kani::assume(prio < 16 && attr < 8 && add % 4 == 0);
    let iu = CommandIu {
        tag: kani::any(),
        priority: prio,
        attribute: TaskAttribute::from_raw(attr),
        add_cdb_len: add,
        lun: Lun(kani::any()),
        cdb: kani::any(),
    };
    assert_eq!(HostIu::parse(&iu.to_bytes()), Ok(HostIu::Command(iu)));
    assert!(iu.wire_len() >= CommandIu::SIZE && iu.wire_len() <= CommandIu::SIZE + 252);
}

/// Every Task Management IU decodes back to itself, and the function
/// byte survives `from_raw`/`raw`.
#[kani::proof]
fn tm_iu_roundtrip() {
    let f: u8 = kani::any();
    let iu = TaskManagementIu {
        tag: kani::any(),
        function: TmFunction::from_raw(f),
        task_tag: kani::any(),
        lun: Lun(kani::any()),
    };
    assert_eq!(
        HostIu::parse(&iu.to_bytes()),
        Ok(HostIu::TaskManagement(iu))
    );
    assert_eq!(TmFunction::from_raw(f).raw(), f);
    assert_eq!(ResponseCode::from_raw(f).raw(), f);
    assert_eq!(TaskAttribute::from_raw(f).raw(), f & 7);
}

/// The status-pipe decoder is total for any 16 header bytes, and the
/// tag it reports is bytes 2..4.
#[kani::proof]
fn status_iu_total() {
    let h: [u8; 16] = kani::any();
    let iu = StatusIu::from_header(&h);
    assert_eq!(iu.tag(), u16::from_be_bytes([h[2], h[3]]));
    match iu {
        StatusIu::Sense(s) => assert!(h[0] == 3 && s.status == h[6]),
        StatusIu::Response(r) => assert!(h[0] == 4 && r.code.raw() == h[7]),
        StatusIu::ReadReady { .. } => assert_eq!(h[0], 6),
        StatusIu::WriteReady { .. } => assert_eq!(h[0], 7),
        StatusIu::Unknown { id, .. } => assert!(id == h[0] && !matches!(id, 3 | 4 | 6 | 7)),
    }
}

/// `uas_sense`: the sense length never exceeds what arrived after the
/// header nor the sense buffer, equals the IU's LENGTH when it agrees,
/// and is zero when only the header (or less) arrived.
#[kani::proof]
fn sense_len_bounds() {
    let length: u16 = kani::any();
    let actual: usize = kani::any();
    kani::assume(actual <= 1 << 20);
    let s = SenseIu {
        tag: 1,
        status_qualifier: 0,
        status: 2,
        length,
    };
    let n = s.sense_len(actual);
    assert!(n <= SENSE_BUFFERSIZE);
    if actual <= SenseIu::HEADER {
        assert_eq!(n, 0);
    } else {
        assert!(n <= actual - SenseIu::HEADER);
        if usize::from(length) + SenseIu::HEADER == actual
            && usize::from(length) <= SENSE_BUFFERSIZE
        {
            assert_eq!(n, usize::from(length));
        }
    }
}

/// Tokens round-trip for every kind and index, and decoding is total and
/// injective over all 32-bit values.
#[kani::proof]
fn token_roundtrip() {
    let k = any_kind();
    let i: u16 = kani::any();
    kani::assume(i <= TOKEN_INDEX_MAX);
    assert_eq!(decode_token(token(k, i)), Some((k, i)));
    let t: u32 = kani::any();
    if let Some((k, i)) = decode_token(t) {
        assert_eq!(token(k, i), t);
    }
}

/// `residue` never exceeds the length and adds up when nothing overflowed.
#[kani::proof]
fn residue_bound() {
    let len: u32 = kani::any();
    let actual: u32 = kani::any();
    let r = residue(len, actual);
    assert!(r <= len);
    if actual <= len {
        assert_eq!(r + actual, len);
    } else {
        assert_eq!(r, 0);
    }
}

/// `bPipeID` decoding: exactly 1..=4 name a pipe, and the index is id - 1.
#[kani::proof]
fn pipe_id_decode() {
    let v: u8 = kani::any();
    match PipeId::from_raw(v) {
        Some(p) => {
            assert!((1..=4).contains(&v));
            assert_eq!(p.index(), usize::from(v) - 1);
            assert_eq!(p.is_in(), v == 2 || v == 3);
        }
        None => assert!(v == 0 || v > 4),
    }
}

/// The `uas_find_endpoints` descriptor walk (over `usb::DescriptorHeaders`)
/// terminates on any 12-byte blob and range (Linux would loop on a zero
/// `bLength`), and what it
/// returns is the third byte of a Pipe Usage header inside the range.
#[kani::proof]
#[kani::unwind(14)]
fn pipe_walk_terminates() {
    let blob: [u8; 12] = kani::any();
    let start: usize = kani::any();
    let end: usize = kani::any();
    kani::assume(start <= 16 && end <= 16);
    if let Some(id) = pipe_usage_id(&blob, start..end) {
        // Some offset in range has the header.
        let mut found = false;
        let mut i = start;
        while i + 3 <= end.min(12) {
            if blob[i + 1] == 0x24 && blob[i + 2] == id {
                found = true;
            }
            i += 1;
        }
        assert!(found);
    }
}

/// `usb_ss_max_streams` is 0 or a power of two no larger than 2^31.
#[kani::proof]
fn ss_max_streams_pow2() {
    let a: Option<u8> = kani::any();
    let n = ss_max_streams(a);
    assert!(n == 0 || n.is_power_of_two());
    assert_eq!(n == 0, a.is_none_or(|a| a & 0x1f == 0));
}

/// `uas_use_uas_driver`: IGNORE_UAS (given, or set by the ASMedia /
/// HIKSEMI rules) always declines; otherwise a SuperSpeed device on a
/// host without streams declines; else it binds, adding only
/// MAX_SECTORS_240 / NO_ATA_1X to the flags given.
#[kani::proof]
fn use_uas_driver_decision() {
    let speed = match kani::any::<u8>() % 4 {
        0 => Speed::Full,
        1 => Speed::High,
        2 => Speed::Super,
        _ => Speed::SuperPlus,
    };
    let status_streams: u32 = kani::any();
    let intf = UasInterface {
        interface: 0,
        alt: 1,
        pipes: Pipes {
            status: Pipe {
                address: 0x82,
                max_streams: status_streams,
            },
            ..Pipes::default()
        },
        source: PipeSource::Descriptors,
    };
    let dev = DeviceInfo {
        vendor: kani::any(),
        product: kani::any(),
        speed,
        max_power: kani::any(),
        manufacturer: None,
        product_name: None,
    };
    let flags = UasFlags(kani::any());
    let streams: bool = kani::any();
    let asmedia = dev.vendor == 0x174c && (dev.product == 0x5106 || dev.product == 0x55aa);
    let asm1051 = asmedia && dev.max_power != 0 && (speed < Speed::Super || status_streams == 32);
    match use_uas_driver(&intf, &dev, flags, streams) {
        Err(Decline::IgnoreUas) => assert!(flags.contains(UasFlags::IGNORE_UAS) || asm1051),
        Err(Decline::NoStreams) => {
            assert!(!flags.contains(UasFlags::IGNORE_UAS) && !asm1051);
            assert!(speed >= Speed::Super && !streams);
        }
        Err(_) => panic!(),
        Ok(f) => {
            assert!(!f.contains(UasFlags::IGNORE_UAS));
            assert!(speed < Speed::Super || streams);
            assert_eq!(
                f.0 & !(UasFlags::MAX_SECTORS_240.0 | UasFlags::NO_ATA_1X.0),
                flags.0 & !(UasFlags::MAX_SECTORS_240.0 | UasFlags::NO_ATA_1X.0)
            );
        }
    }
}

/// `uas_sdev_configure` hints never panic and the queue depth is
/// `qdepth - 2` (saturating).
#[kani::proof]
fn scsi_hints_total() {
    let q: u16 = kani::any();
    let h = ScsiHints::from_flags(UasFlags(kani::any()), q);
    assert_eq!(h.queue_depth, q.saturating_sub(2));
    assert!(h.read_before_ms);
    assert!(matches!(h.max_hw_sectors, None | Some(64 | 240)));
}

fn any_cmd() -> Cmd {
    Cmd {
        phase: match kani::any::<u8>() % 4 {
            0 => CmdPhase::Queued,
            1 => CmdPhase::Issued,
            2 => CmdPhase::Ended,
            _ => CmdPhase::Aborted,
        },
        data: match kani::any::<u8>() % 4 {
            0 => DataPhase::Idle,
            1 => DataPhase::Submit,
            2 => DataPhase::InFlight,
            _ => DataPhase::Unlink,
        },
        status_read: kani::any(),
        command_urb: kani::any(),
        retry: kani::any(),
    }
}

/// The pending-action list of every command state is `uas_submit_urbs`'s
/// order (status read, data, Command IU), holds exactly the due
/// transfers, and a command with anything pending or outstanding is never
/// reported (`uas_try_complete`).
#[kani::proof]
#[kani::unwind(5)]
fn pending_actions_in_linux_order() {
    let c = any_cmd();
    let mut list = [None; 3];
    let mut n = 0;
    for a in c.pending() {
        list[n] = Some(a);
        n += 1;
    }
    let want = [
        c.status_read.then_some(Action::StatusRead),
        (c.data == DataPhase::Submit).then_some(Action::Data),
        (c.phase == CmdPhase::Queued).then_some(Action::Command),
    ];
    let mut k = 0;
    for w in want.into_iter().flatten() {
        assert_eq!(list[k], Some(w));
        k += 1;
    }
    assert_eq!(k, n);
    assert_eq!(c.pending().is_empty(), n == 0);
    if n != 0 || c.command_urb || c.data.with_host() || c.phase.expects_iu() {
        assert!(c.busy());
    }
    assert_eq!(
        c.busy(),
        !(c.phase == CmdPhase::Ended
            && c.data == DataPhase::Idle
            && !c.command_urb
            && !c.status_read)
    );
}
