//! Kani harnesses for the pure parts: the doorbell and header codecs, the
//! panic decode, the code loader's BDL plan and Skylake fills, the ROM
//! status fields, the core-mask arithmetic, and the bounds of the parsers
//! that read firmware-supplied bytes (tuples, manifests, the Reef container, the
//! window list). Symbolic widths are bounded before any arithmetic.

use crate::dsp::{cores_enabled, cores_field};
use crate::ipc::rom_purge;
use crate::quirks::{IPC_BUSY, TGL};
use crate::wire::bdl::{SKL_CLDMA_MAX_BUFFER, cl_plan, skl_buffer, skl_chunk};
use crate::wire::fsr::Fsr;
use crate::wire::image::{
    BlocksOf, ExtManifest, Modules, REEF_HDR_SIZE, REEF_SUB_HDR_SIZE, Reef, next_block,
};
use crate::wire::ipc3::{self, Boxes, CmdHdr, PanicCode, Region, WindowElem, panic_of};
use crate::wire::ipc4::{self, Header, Notification, Tuples};

/// One Skylake fill at any point of any payload stays inside the payload
/// and the buffer, and only the fill that reaches the end is the last.
#[kani::proof]
fn skl_chunk_in_bounds() {
    let (total, done, buf): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    match skl_chunk(total, done, buf) {
        None => assert!(buf == 0 || done >= total),
        Some(c) => {
            assert!(c.offset == done);
            assert!(c.len > 0 && c.len <= buf);
            assert!(c.len <= total - done);
            assert!(c.last == (c.len == total - done));
            assert!(c.last || c.len == buf);
        }
    }
}

/// The Skylake buffer is aligned, within Linux's 128 KiB and the caller's
/// buffer, and its fills partition a payload of up to four buffers: full
/// buffers, then the last.
#[kani::proof]
#[kani::unwind(6)]
fn skl_fills_partition_the_payload() {
    let len: usize = kani::any();
    kani::assume(len <= 1 << 20);
    let Some(b) = skl_buffer(len) else {
        assert!(len < 128);
        return;
    };
    assert!(b >= 128 && b <= SKL_CLDMA_MAX_BUFFER && b % 128 == 0 && b as usize <= len);
    let total: u32 = kani::any();
    kani::assume(total > 0 && total <= 4 * b);
    let (mut done, mut n) = (0u32, 0u32);
    while let Some(c) = skl_chunk(total, done, b) {
        assert!(c.offset == done && c.len <= b);
        assert!(c.last || c.len == b);
        done += c.len;
        n += 1;
        if c.last {
            break;
        }
    }
    assert!(done == total);
    assert!(n <= 4);
}

/// A reply built for any request answers it and carries its status; a
/// request never answers itself.
#[kani::proof]
fn ipc4_reply_answers_request() {
    let p: u32 = kani::any();
    let e: u32 = kani::any();
    let s: u32 = kani::any();
    kani::assume(s < (1 << 24));
    let req = Header::new(p & !(1 << 29), e);
    let rep = req.reply(s, 0);
    assert!(rep.answers(req));
    assert!(!req.answers(req));
    assert!(rep.status().0 == s);
    assert!(rep.ty() == req.ty());
    assert!(rep.primary & !ipc4::MSG_MASK == 0);
}

/// The notification type round-trips through its decode, and only a
/// firmware-generic `NOTIFICATION` request is one.
#[kani::proof]
fn ipc4_notification_types_roundtrip() {
    let p: u32 = kani::any();
    let h = Header::new(p, 0);
    match h.notification_kind() {
        Some(n) => {
            assert!(!h.is_reply());
            assert!(h.ty() == ipc4::GlobalType::Notification as u8);
            assert!(u32::from(n.code()) == (p >> 16) & 0xff);
        }
        None => assert!(!h.is_notification()),
    }
    let ty: u8 = kani::any();
    let n = Notification::decode(u32::from(ty) << 16);
    assert!(n.code() == ty);
}

/// `panic_of` accepts exactly the magic, and every code round-trips.
#[kani::proof]
fn ipc3_panic_doorbell() {
    let v: u32 = kani::any();
    assert!(panic_of(v).is_some() == (v & ipc3::panic::MAGIC_MASK == ipc3::panic::MAGIC));
    let c: u32 = kani::any();
    kani::assume(c < 0x1000);
    let p = PanicCode::decode(c);
    assert!(p.value() == ipc3::panic::MAGIC | c);
    assert!(panic_of(p.value()) == Some(p));
}

/// A command header's fields partition its word.
#[kani::proof]
fn ipc3_cmd_fields_partition() {
    let cmd: u32 = kani::any();
    let size: u32 = kani::any();
    let h = CmdHdr::new(size, cmd);
    assert!(h.glb() | h.cmd_type() | u32::from(h.id()) == cmd);
    assert!(h.glb() & h.cmd_type() == 0);
    assert!(h.size_ok() == (size >= 8 && size <= 384));
}

/// The code loader's plan covers its buffer exactly and contiguously with
/// two or three non-empty entries, IOC on all but a short last one.
#[kani::proof]
#[kani::unwind(4)]
fn cl_plan_covers_buffer() {
    let base: u64 = kani::any();
    let size: u32 = kani::any();
    kani::assume(base < (1 << 48));
    match cl_plan(base, size) {
        None => assert!(size < 2),
        Some(p) => {
            assert!(size >= 2);
            assert!(p.len == 2 || p.len == 3);
            let mut at = base;
            let mut i = 0;
            while i < p.len {
                let e = p.entries[i];
                assert!(e.addr == at);
                assert!(e.len > 0);
                assert!(e.ioc || i == p.len - 1);
                at += u64::from(e.len);
                i += 1;
            }
            assert!(at == base + u64::from(size));
            assert!(p.lvi() as usize == p.len - 1);
        }
    }
}

/// The ROM status register's fields partition the word.
#[kani::proof]
fn fsr_fields_partition() {
    let v: u32 = kani::any();
    let f = Fsr(v);
    let module = (v >> 28) & 7;
    let rebuilt = f.state()
        | (u32::from(f.wait_state()) << 24)
        | (module << 28)
        | if f.halted() { 1 << 31 } else { 0 };
    assert!(rebuilt == v);
}

/// `hda_dsp_core_is_enabled()` on a mask is the conjunction over its
/// cores.
#[kani::proof]
#[kani::unwind(9)]
fn cores_enabled_is_per_core() {
    let v: u32 = kani::any();
    let cores: u8 = kani::any();
    kani::assume(cores != 0);
    let mut all = true;
    let mut i = 0;
    while i < 8 {
        if cores & (1 << i) != 0 && !cores_enabled(v, 1 << i) {
            all = false;
        }
        i += 1;
    }
    assert!(cores_enabled(v, cores) == all);
    assert!(cores_field(24, cores) >> 24 == u32::from(cores));
}

/// The ROM purge doorbell: busy, `ROM_CONTROL`, and the DMA id in bits
/// 13:9 for a cold boot only.
#[kani::proof]
fn rom_purge_fields() {
    let tag: u8 = kani::any();
    kani::assume(tag >= 1 && tag <= 16);
    let cold = rom_purge(tag, false);
    let imr = rom_purge(tag, true);
    assert!(cold & IPC_BUSY != 0 && imr & IPC_BUSY != 0);
    assert!(imr == IPC_BUSY | crate::ipc::ROM_IPC_CONTROL);
    assert!((cold >> 9) & 0x1f == u32::from(tag - 1));
    assert!(cold & crate::ipc::ROM_IPC_PURGE_FW != 0);
}

/// The `FW_CONFIG` tuple walk never reads past its bytes and every tuple
/// it yields lies inside them.
#[kani::proof]
#[kani::unwind(5)]
fn tuples_stay_in_bounds() {
    let bytes: [u8; 24] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 24);
    let mut seen = 0usize;
    for t in Tuples::new(&bytes[..n]) {
        seen += 8 + t.value.len();
        assert!(seen <= n);
    }
}

/// The extended manifest parser accepts only element lists that fill it
/// exactly, and its walk stays inside the file.
#[kani::proof]
#[kani::unwind(6)]
fn ext_manifest_bounds() {
    let mut f: [u8; 40] = kani::any();
    f[..4].copy_from_slice(&crate::wire::image::EXT_MAN_MAGIC.to_le_bytes());
    if let Ok(Some(m)) = ExtManifest::parse(&f) {
        assert!(m.full_size as usize <= f.len());
        let mut total = 0usize;
        for e in m.elements() {
            total += 8 + e.body.len();
        }
        assert!(total <= m.full_size as usize);
    }
}

/// Up to 40 of the bytes, any number of them.
fn some_of(f: &[u8; 40]) -> &[u8] {
    let n: usize = kani::any();
    kani::assume(n <= f.len());
    &f[..n]
}

/// The Reef parser never reads past the file, whatever the counts say. The
/// walk is a sequence of two steps. Each is proved from any state of up to 40
/// bytes, not only from those `parse` has accepted, so the walk needs no proof
/// of its own, which would take an hour. This step takes a
/// module: header, blocks and the rest are exactly what was there.
#[kani::proof]
fn reef_bounds() {
    let f: [u8; 40] = kani::any();
    let (rest, left) = (some_of(&f), kani::any());
    let mut m = Modules { rest, left };
    if let Some((_, blocks)) = m.next() {
        assert!(m.left < left);
        assert!(REEF_SUB_HDR_SIZE + blocks.rest.len() + m.rest.len() == rest.len());
    } else {
        assert!(m.rest.len() == rest.len());
    }
}

/// The other step takes a block, past any empty ones: header, data and the
/// rest fit in what was there.
#[kani::proof]
#[kani::unwind(5)]
fn reef_block_bounds() {
    let f: [u8; 40] = kani::any();
    let (rest, left) = (some_of(&f), kani::any());
    let mut b = BlocksOf { rest, left };
    if let Ok(Some(x)) = next_block(&mut b) {
        assert!(b.left < left);
        assert!(!x.data.is_empty() && x.data.len().is_multiple_of(4));
        assert!(REEF_SUB_HDR_SIZE + x.data.len() + b.rest.len() <= rest.len());
    }
}

/// The header is accepted only in a file of exactly the size it states,
/// and the walk starts behind it with everything else.
#[kani::proof]
#[kani::unwind(6)]
fn reef_header_bounds() {
    let f: [u8; 40] = kani::any();
    let file = some_of(&f);
    if let Ok(r) = Reef::header(file) {
        let m = r.modules();
        let stated = u32::from_le_bytes([f[4], f[5], f[6], f[7]]) as usize;
        assert!(REEF_HDR_SIZE + stated == file.len());
        assert!(m.rest.len() == stated);
        assert!(m.left == r.num_modules);
    }
}

/// `ipc3_get_windows()`: whatever the list, a success has both mailboxes,
/// and an id past the BAR's windows is skipped, never overflows.
#[kani::proof]
#[kani::unwind(4)]
fn windows_fold_safely() {
    let mut list = [WindowElem {
        region: Region::Regs,
        id: 0,
        flags: 0,
        size: 0,
        offset: 0,
    }; 3];
    for w in &mut list {
        let r: u32 = kani::any();
        kani::assume(r < 8);
        w.region = Region::decode(r);
        w.id = kani::any();
        w.size = kani::any();
        w.offset = kani::any();
    }
    if let Ok(b) = Boxes::from_windows(list, |id| TGL.window_of(id)) {
        assert!(b.dsp_box.1 != 0 && b.host_box.1 != 0);
    }
}
