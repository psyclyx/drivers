//! Kani bounded proofs for the pure building blocks: codecs, flow
//! control, the reply handlers and the bring-up decisions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-bt-hci`.

#![allow(dead_code)]

use crate::ctrl::{Config, Control};
use crate::data::{Data, Inbound};
use crate::demux::Demux;
use crate::flow::{CmdFlow, Credits, DataFlow, LinkType};
use crate::info::ControllerInfo;
use crate::init::{self, Host};
use crate::quirks::Quirks;
use crate::transport::Packet;
use crate::wire::data::{AclFragments, AclHeader, IsoHeader, ScoHeader};
use crate::wire::event::{Event, LeEvent};
use crate::wire::{CommandHeader, Opcode, PacketType, encode_command};
use hw::Instant;

/// `Opcode::new(ogf, ocf)` inverts `ogf()`/`ocf()` for every opcode.
#[kani::proof]
fn opcode_pack_roundtrip() {
    let o = Opcode(kani::any());
    assert_eq!(Opcode::new(o.ogf(), o.ocf()), o);
    assert!(o.ogf() < 64 && o.ocf() < 1024);
}

/// ACL, SCO and ISO headers round-trip for every in-range field.
#[kani::proof]
fn data_headers_roundtrip() {
    let handle: u16 = kani::any();
    let f: u8 = kani::any();
    kani::assume(handle < 0x1000 && f < 4);
    let a = AclHeader {
        handle,
        pb: f,
        bc: kani::any(),
        dlen: kani::any(),
    };
    kani::assume(a.bc < 4);
    assert_eq!(AclHeader::parse(&a.to_bytes()), Some(a));
    let s = ScoHeader {
        handle,
        status: f,
        dlen: kani::any(),
    };
    assert_eq!(ScoHeader::parse(&s.to_bytes()), Some(s));
    let d: u16 = kani::any();
    kani::assume(d < 0x4000);
    let i = IsoHeader {
        handle,
        pb: f,
        ts: kani::any(),
        dlen: d,
    };
    assert_eq!(IsoHeader::parse(&i.to_bytes()), Some(i));
}

/// A command packet is header plus parameters, and its header decodes
/// back, for every opcode and parameter byte at the lengths 0, 3 and 8
/// (concrete lengths: a symbolic-length copy is what makes CBMC slow;
/// the proptest covers every length to 255).
#[kani::proof]
#[kani::unwind(10)]
fn command_encode_roundtrip() {
    let params: [u8; 8] = kani::any();
    let op = Opcode(kani::any());
    let mut out = [0u8; 11];
    for n in [0usize, 3, 8] {
        let len = encode_command(&mut out, op, &params[..n]).unwrap();
        assert_eq!(len, 3 + n);
        let h = CommandHeader::parse(&out).unwrap();
        assert_eq!(h.opcode, op);
        assert_eq!(usize::from(h.plen), n);
        for k in 0..n {
            assert_eq!(out[3 + k], params[k]);
        }
    }
    assert!(encode_command(&mut out[..10], op, &params).is_err());
}

/// `payload_len` never reads past the header and never exceeds the
/// field's width.
#[kani::proof]
fn payload_len_total() {
    let b: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 4);
    let Some(t) = PacketType::from_u8(kani::any()) else {
        return;
    };
    match t.payload_len(&b[..n]) {
        Some(l) => {
            assert!(n >= t.header_len());
            assert!(l <= 0xffff);
        }
        None => assert!(n < t.header_len()),
    }
}

/// Event decoding is total over any 12-byte packet; a Command Complete's
/// parameters and a Number Of Completed Packets' pairs stay inside it.
#[kani::proof]
#[kani::unwind(5)]
fn event_parse_total() {
    let b: [u8; 12] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 12);
    match Event::parse(&b[..n]) {
        Ok(Event::CmdComplete { params, .. }) => assert!(params.len() + 5 == n),
        Ok(Event::NumCompPkts(c)) => {
            assert!(1 + 4 * c.len() <= n);
            assert_eq!(c.iter().count(), c.len());
        }
        _ => {}
    }
}

/// Advertising reports: every report the iterator yields lies inside the
/// event and carries at most 31 data bytes.
#[kani::proof]
#[kani::unwind(4)]
fn adv_reports_in_bounds() {
    let b: [u8; 16] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 16);
    if let Ok(LeEvent::AdvertisingReport(r)) = LeEvent::parse(0x02, &b[..n]) {
        let mut total = 0usize;
        for a in r.iter().take(2) {
            assert!(a.data.len() <= 31);
            total += 10 + a.data.len();
        }
        assert!(total + 1 <= n);
    }
}

/// The fragment plan tiles the PDU in MTU-sized pieces.
#[kani::proof]
#[kani::unwind(18)]
fn fragments_tile() {
    let total: usize = kani::any();
    let mtu: u16 = kani::any();
    kani::assume(total <= 16 && mtu >= 1 && mtu <= 16);
    let mut off = 0usize;
    let mut k = 0usize;
    for f in AclFragments::new(total, mtu, 0x02) {
        assert_eq!(f.offset, off);
        assert!(f.len <= mtu);
        assert_eq!(f.pb, if k == 0 { 0x02 } else { 0x01 });
        off += usize::from(f.len);
        k += 1;
    }
    assert_eq!(off, total);
    assert_eq!(k, AclFragments::count(total, mtu));
}

/// Command credits are 0 or 1, a command is only sent with a credit, and
/// a timeout always restores sending.
#[kani::proof]
#[kani::unwind(5)]
fn cmd_flow_credits() {
    let mut f = CmdFlow::new();
    for _ in 0..4 {
        let op = Opcode(kani::any());
        match kani::any::<u8>() % 3 {
            0 => {
                let could = f.can_send();
                assert_eq!(f.sent(op), could);
            }
            1 => {
                f.answered(op, kani::any(), Instant::from_nanos(kani::any()));
            }
            _ => {
                f.forget();
                assert!(f.can_send() && f.outstanding().is_none());
            }
        }
    }
}

/// `give_back` clamps at the pool size.
#[kani::proof]
fn credits_clamped() {
    let pkts: u16 = kani::any();
    let cnt: u16 = kani::any();
    kani::assume(cnt <= pkts);
    let mut c = Credits { pkts, cnt };
    c.give_back(kani::any());
    assert!(c.cnt <= c.pkts && c.cnt >= cnt);
}

/// One connection on a pool of up to 4: free plus in flight stays equal
/// to the pool while the controller completes no more than was sent, and
/// sending never succeeds without a free buffer.
#[kani::proof]
#[kani::unwind(5)]
fn data_flow_conservation() {
    let pkts: u16 = kani::any();
    kani::assume(pkts <= 4);
    let mut d: DataFlow<2> = DataFlow::new();
    d.configure(pkts, 0, 0, 0);
    d.add(1, LinkType::Acl).unwrap();
    for _ in 0..4 {
        if kani::any() {
            let before = d.acl.cnt;
            let r = d.try_send(1, Instant::ZERO);
            assert_eq!(r.is_ok(), before > 0);
        } else {
            let sent = d.conn(1).unwrap().sent;
            let c: u16 = kani::any();
            kani::assume(c <= sent);
            assert!(d.completed(1, c));
        }
        assert_eq!(d.acl.cnt + d.conn(1).unwrap().sent, pkts);
    }
    d.remove(1);
    assert_eq!(d.acl.cnt, pkts);
}

/// `hci_cc_read_buffer_size`: a successful reply always leaves usable ACL
/// buffers; `FIXUP_BUFFER_SIZE` with voice support gives 64/8 SCO.
#[kani::proof]
fn buffer_size_reply() {
    let rp: [u8; 8] = kani::any();
    let q = Quirks(kani::any());
    let mut i = ControllerInfo::NEW;
    i.commands.0[9] = kani::any();
    let s = i.apply(Opcode::READ_BUFFER_SIZE, &rp, q);
    if s == 0 {
        assert!(i.acl_mtu > 0 && i.acl_pkts > 0);
        if !i.read_voice_setting_capable(q) {
            assert_eq!(i.sco_pkts, 0);
        } else if q.contains(Quirks::FIXUP_BUFFER_SIZE) {
            assert_eq!((i.sco_mtu, i.sco_pkts), (64, 8));
        }
    } else if rp[0] != 0 {
        assert_eq!(s, rp[0]);
    }
}

/// `hci_cc_le_read_buffer_size`: a successful reply has no LE MTU or one
/// of at least 27 bytes.
#[kani::proof]
fn le_buffer_size_reply() {
    let rp: [u8; 4] = kani::any();
    let mut i = ControllerInfo::NEW;
    if i.apply(Opcode::LE_READ_BUFFER_SIZE, &rp, Quirks::NONE) == 0 {
        assert!(i.le_mtu == 0 || i.le_mtu >= 27);
    }
}

/// The page-1 event mask of a 1.2+ controller always unmasks Command
/// Complete, Command Status and Hardware Error, and a pre-1.2 controller
/// gets none.
#[kani::proof]
fn event_mask_essentials() {
    let mut i = ControllerInfo::NEW;
    i.version.hci_ver = kani::any();
    i.features.pages[0] = kani::any();
    i.commands.0[0] = kani::any();
    i.commands.0[2] = kani::any();
    i.le_features.0 = kani::any();
    let h = Host {
        suspended: kani::any(),
        ..Host::LINUX
    };
    match init::event_mask(&i, Quirks(kani::any()), &h) {
        Some(e) => {
            assert!(i.version.hci_ver >= 2);
            assert_eq!(e[1] & 0xe0, 0xe0);
            if i.features.le() {
                assert_eq!(e[7] & 0x20, 0x20);
            }
        }
        None => assert!(i.version.hci_ver < 2),
    }
}

/// The default PHY always includes 1M and never Coded under
/// `BROKEN_LE_CODED`.
#[kani::proof]
fn default_phy_sane() {
    let mut i = ControllerInfo::NEW;
    i.commands.0[35] = kani::any();
    i.le_features.0 = kani::any();
    let q = Quirks(kani::any());
    if let Some((all, tx, rx)) = init::default_phy(&i, q) {
        assert_eq!(all, 0);
        assert_eq!(tx, rx);
        assert!(tx & 0x01 != 0 && tx & !0x07 == 0);
        if q.contains(Quirks::BROKEN_LE_CODED) {
            assert_eq!(tx & 0x04, 0);
        }
    }
}

/// `Demux` routes a data packet to `Data` alone: whatever its bytes, the
/// command channel is untouched, and the packet comes back decoded only
/// when its header's length matches.
#[kani::proof]
#[kani::unwind(9)]
fn demux_data_leaves_control_alone() {
    let mut ctl = Control::new(Config::LINUX);
    let mut data: Data<2> = Data::new();
    let bytes: [u8; 8] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 8);
    let kind = match kani::any::<u8>() % 3 {
        0 => PacketType::Acl,
        1 => PacketType::Sco,
        _ => PacketType::Iso,
    };
    let (stats, cmd) = (*ctl.stats(), *ctl.cmd_flow());
    let p = Packet {
        kind,
        bytes: &bytes[..len],
    };
    let inb = Demux::new(&mut ctl, &mut data).push(Instant::ZERO, p);
    assert!(*ctl.stats() == stats && *ctl.cmd_flow() == cmd);
    let s = data.stats();
    assert_eq!(s.acl_rx + s.sync_rx + s.err_rx, 1);
    match inb {
        Inbound::Acl { header, payload } => {
            assert!(kind == PacketType::Acl && usize::from(header.dlen) == payload.len());
            assert_eq!(payload.len() + 4, len);
        }
        Inbound::Sco { header, payload } => {
            assert!(kind == PacketType::Sco && usize::from(header.dlen) == payload.len());
            assert_eq!(payload.len() + 3, len);
        }
        Inbound::Iso { header, payload } => {
            assert!(kind == PacketType::Iso && usize::from(header.dlen) == payload.len());
            assert_eq!(payload.len() + 4, len);
        }
        Inbound::Malformed { .. } => assert_eq!(s.err_rx, 1),
        Inbound::Event(_) => unreachable!(),
    }
}

/// The command channel's sync pair: a submitted command's Command Status,
/// pushed through `Demux`, is taken exactly once, and an answer carrying
/// a credit makes the next command sendable.
#[kani::proof]
fn submit_reply_once() {
    let mut ctl = Control::new(Config::LINUX);
    let mut data: Data<1> = Data::new();
    // `open` without a transport: the state the async `open` leaves.
    ctl.force_open();
    let op = Opcode(kani::any());
    kani::assume(!op.is_nop());
    let cmd = ctl.submit(op, &[]).unwrap().unwrap();
    assert_eq!(cmd.opcode(), op);
    assert!(!ctl.cmd_flow().can_send());
    let (status, ncmd): (u8, u8) = (kani::any(), kani::any());
    let o = op.0.to_le_bytes();
    let ev = [0x0f, 4, status, ncmd, o[0], o[1]];
    let p = Packet {
        kind: PacketType::Event,
        bytes: &ev,
    };
    let _ = Demux::new(&mut ctl, &mut data).push(Instant::ZERO, p);
    let r = ctl.take_reply().unwrap();
    assert!(r.status == status && r.params.is_empty());
    assert!(ctl.take_reply().is_none());
    assert_eq!(ctl.cmd_flow().can_send(), ncmd > 0);
}
