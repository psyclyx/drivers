//! Kani harnesses for the pure parts: TRB ring index arithmetic, the TRB
//! and event codecs, endpoint command encodings, the request shape, the
//! PHY bracket, the derived arithmetic of `GHWPARAMS` and the clocks, the
//! threshold layouts, the version comparisons, the isochronous frame
//! arithmetic, TX FIFO sizing and the TRB control-word rules.

use crate::ctrl::power_down_scale;
use crate::ep::{RequestShape, TrbFlags};
use crate::gadget::PhyGuard;
use crate::regs::Depcmd;
use crate::wire::cmd::{
    CmdDone, ConfigAction, DEPCMD_ENDTRANSFER, EpCmd, EpConfig, EpType, SelTiming,
};
use crate::wire::event::Event;
use crate::wire::fifo::FifoBudget;
use crate::wire::hwparams::{Ip, RefClk, Version, connect_speed, nump, rev};
use crate::wire::isoc::{
    FRNUMBER_MASK, align_frame, future_interval, hs_pcm1, quirk_combo, quirk_frame, refresh_frame,
};
use crate::wire::threshold::{self, Layout};
use crate::wire::trb::{
    LINK_SLOT, Trb, TrbCtrl, TrbSize, TrbType, next_slot, prev_slot, trbs_left,
};

/// A nonempty buffer beginning inside the aperture fits exactly when
/// its last byte lies in the aperture. No wrap at the top of 64 bits.
#[kani::proof]
fn dma_endpoint_range() {
    let width: u8 = kani::any();
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let mut words = [0; 10];
    words[0] = u32::from(width) << 24;
    let hw = crate::wire::hwparams::HwParams(words);
    let bits = if (32..=64).contains(&width) {
        width
    } else {
        32
    };
    assert_eq!(
        hw.can_dma(addr, len),
        u128::from(addr) + u128::from(len.max(1)) <= (1u128 << bits)
    );
}

/// `next_slot` never lands on the Link TRB and `prev_slot` undoes it.
#[kani::proof]
fn next_prev_inverse() {
    let i: u8 = kani::any();
    kani::assume(i < LINK_SLOT);
    let n = next_slot(i);
    assert!(n < LINK_SLOT);
    assert_eq!(prev_slot(n), i);
    assert!(prev_slot(i) < LINK_SLOT);
}

/// `dwc3_calc_trbs_left()` never exceeds the ring, and enqueueing one TRB
/// takes exactly one slot (the inductive step of "equals walking the
/// ring").
#[kani::proof]
fn trbs_left_steps() {
    let enq: u8 = kani::any();
    let deq: u8 = kani::any();
    let busy: bool = kani::any();
    kani::assume(enq < LINK_SLOT && deq < LINK_SLOT);
    let left = trbs_left(enq, deq, busy);
    assert!(left <= u32::from(LINK_SLOT));
    if enq == deq {
        assert_eq!(left, if busy { 0 } else { u32::from(LINK_SLOT) });
    } else {
        assert!(left >= 1);
        let after = trbs_left(next_slot(enq), deq, true);
        assert_eq!(after, left - 1);
    }
}

/// A TRB survives its byte encoding.
#[kani::proof]
fn trb_roundtrip() {
    let t = Trb {
        bpl: kani::any(),
        bph: kani::any(),
        size: TrbSize(kani::any()),
        ctrl: TrbCtrl(kani::any()),
    };
    assert_eq!(Trb::from_bytes(&t.to_bytes()), t);
}

/// Every event word decodes, and re-encoding is a fixed point.
#[kani::proof]
fn event_decode_total() {
    let raw: u32 = kani::any();
    let e = Event::decode(raw);
    let back = e.encode();
    assert_eq!(Event::decode(back), e);
    // Only defined bits survive, and they survive unchanged.
    let kept = if raw & 1 == 0 {
        raw & !(0x3 << 10)
    } else if (raw >> 1) & 0x7f == 0 {
        raw & 0x01ff_0f01
    } else {
        raw
    };
    assert_eq!(back, kept);
}

/// `dwc3_gadget_set_ep_config()`'s fields land where the databook puts
/// them, bInterval_m1 is clamped to 13 and nothing spills.
#[kani::proof]
fn ep_config_fields() {
    let number: u8 = kani::any();
    let mps: u16 = kani::any();
    let burst: u8 = kani::any();
    let interval: u8 = kani::any();
    let kind: u8 = kani::any();
    kani::assume(number < 32 && mps < 2048 && (1..=16).contains(&burst));
    let c = EpConfig {
        number,
        kind: EpType::from_attributes(kind),
        max_packet: mps,
        max_burst: burst,
        interval,
        superspeed: kani::any(),
        full_speed: kani::any(),
        streams: kani::any(),
        action: ConfigAction::Init,
    };
    let [p0, p1, p2] = c.params();
    assert_eq!(p2, 0);
    assert_eq!((p0 >> 3) & 0x7ff, u32::from(mps));
    assert_eq!((p1 >> 25) & 0x1f, u32::from(number));
    assert!((p1 >> 16) & 0xff <= 13);
    assert_eq!(p0 >> 30, 0);
    if c.superspeed {
        assert_eq!((p0 >> 22) & 0xf, u32::from(burst - 1));
    }
}

/// Every command encodes to `CMDACT` unless it is a No Response Update
/// Transfer, carries its resource index, and decodes back.
#[kani::proof]
fn command_encoding() {
    let resource: u8 = kani::any();
    kani::assume(resource < 128);
    let iso: bool = kani::any();
    let u = EpCmd::UpdateTransfer {
        resource,
        isochronous: iso,
    }
    .encode();
    assert_eq!(u.responds(), iso);
    assert!(!u.write_params);
    let e = EpCmd::EndTransfer {
        resource,
        force: kani::any(),
        interrupt: kani::any(),
    }
    .encode();
    assert!(e.responds());
    assert_eq!(e.cmd.get(Depcmd::CMD), DEPCMD_ENDTRANSFER);
    let d = CmdDone::from_reg(0, DEPCMD_ENDTRANSFER, e.cmd);
    assert_eq!(u32::from(d.resource), u32::from(resource));
}

/// The request shape for one packet size: at least one TRB, the bounce TRB
/// exactly when Linux adds it, and an OUT request's TRBs a whole number of
/// packets.
fn request_shape_for(mps: u16) {
    let dir_in: bool = kani::any();
    let total = u32::from(kani::any::<u16>());
    let zero: bool = kani::any();
    let nseg: usize = kani::any();
    kani::assume((1..=4).contains(&nseg));
    let s = RequestShape::new(dir_in, mps, total, zero);
    assert!(s.trbs(nseg) >= 1 && s.trbs(nseg) <= nseg + 1);
    let rem = total % u32::from(mps);
    if !dir_in {
        // Linux applies `zero` whatever the direction.
        assert_eq!(s.bounce, rem != 0 || total == 0 || zero);
        if s.bounce {
            assert_eq!(
                (total * u32::from(s.normal) + s.bounce_len) % u32::from(mps),
                0
            );
        }
    } else {
        assert_eq!(s.bounce, zero && total != 0 && rem == 0);
        assert_eq!(s.bounce_len, 0);
    }
}

/// [`request_shape_for`] at every bulk/interrupt max packet size a
/// descriptor can carry at full, high and SuperSpeed (8..64, 512, 1024),
/// and an odd interrupt size.
#[kani::proof]
fn request_shape() {
    match kani::any::<u8>() % 7 {
        0 => request_shape_for(8),
        1 => request_shape_for(16),
        2 => request_shape_for(32),
        3 => request_shape_for(64),
        4 => request_shape_for(512),
        5 => request_shape_for(1024),
        _ => request_shape_for(13),
    }
}

/// Balanced PHY brackets put back exactly the bits they cleared, whatever
/// else changed in the register meanwhile.
#[kani::proof]
#[kani::unwind(5)]
fn phy_guard_balanced() {
    let reg: u32 = kani::any();
    let other: u32 = kani::any();
    let depth: u8 = kani::any();
    kani::assume((1..=3).contains(&depth));
    let mut g = PhyGuard::default();
    let cur = g.enter(reg).unwrap_or(reg);
    assert_eq!(cur & PhyGuard::BITS, 0);
    for _ in 1..depth {
        assert!(g.enter(cur).is_none());
    }
    let mid = (cur & PhyGuard::BITS) | (other & !PhyGuard::BITS);
    for _ in 1..depth {
        assert!(g.exit(mid).is_none());
    }
    let fin = g.exit(mid).unwrap_or(mid);
    assert_eq!(fin & PhyGuard::BITS, reg & PhyGuard::BITS);
    assert_eq!(fin & !PhyGuard::BITS, other & !PhyGuard::BITS);
    assert_eq!(g.depth(), 0);
    assert!(g.exit(fin).is_none());
}

/// `dwc3_gadget_setup_nump()` never asks for more than 16, for any
/// synthesis parameters.
#[kani::proof]
fn nump_bounded() {
    assert!(nump(kani::any(), kani::any()) <= 16);
}

/// `dwc3_ref_clk_period()`'s fields fit their registers for every period.
#[kani::proof]
fn ref_clk_fields_fit() {
    let period: u32 = kani::any();
    kani::assume((1..=1000).contains(&period));
    let r = RefClk::from_period(period).unwrap();
    assert_eq!(r.period, period);
    assert!(r.fladj < 1 << 14 && r.decr < 1 << 7);
}

/// The threshold layouts change only their own fields.
#[kani::proof]
fn threshold_keeps_other_bits() {
    let reg: u32 = kani::any();
    let n: u8 = kani::any();
    let b: u8 = kani::any();
    let l = match kani::any::<u8>() % 4 {
        0 => Layout::Dwc3Rx,
        1 => Layout::Dwc3Tx,
        2 => Layout::Dwc31,
        _ => Layout::Dwc31Periodic,
    };
    match threshold::apply(reg, l, n, b) {
        None => assert!(n == 0 || b == 0),
        Some(v) => {
            // Bits 31:30 are in no layout.
            assert_eq!(v & (0b11 << 30), reg & (0b11 << 30));
            assert!(n != 0 && b != 0);
        }
    }
}

/// `dwc3_set_power_down_clk_scale()` touches only `PWRDNSCALE`.
#[kani::proof]
fn power_down_scale_field_only() {
    let g: u32 = kani::any();
    let hz: u32 = kani::any();
    if let Some(n) = power_down_scale(g, hz) {
        assert_eq!(n & 0x0007_ffff, g & 0x0007_ffff);
        assert!(hz != 0);
    }
}

/// `DWC3_VER_IS_WITHIN(ip, from, ANY)` is exactly "not prior to `from`".
#[kani::proof]
fn version_comparisons() {
    let v = Version {
        ip: Ip::Dwc3,
        revision: kani::any(),
        version_type: 0,
    };
    let from: u32 = kani::any();
    assert_eq!(
        v.is_within(Ip::Dwc3, from, rev::ANY),
        !v.is_prior(Ip::Dwc3, from)
    );
    assert!(!v.is_within(Ip::Dwc31, rev::ANY, rev::ANY));
    assert!(!v.is_prior(Ip::Dwc32, u32::MAX));
}

/// The SET_SEL periodic parameter never exceeds 125, and a connect speed
/// gives ep0 a 64- or 512-byte max packet.
#[kani::proof]
fn sel_and_connect_speed() {
    let t = SelTiming::from_bytes(&kani::any());
    assert!(t.periodic_param(kani::any(), kani::any()) <= 125);
    if let Some((_, mps)) = connect_speed(kani::any(), kani::any()) {
        assert!(mps == 64 || mps == 512);
    }
}

/// `DWC3_ALIGN_FRAME()`: an interval boundary strictly after the frame and
/// at most `n` intervals ahead, for every power-of-two interval the
/// hardware field allows and every 16-bit frame.
#[kani::proof]
fn isoc_align_frame() {
    let frame = u32::from(kani::any::<u16>());
    let e: u32 = kani::any();
    let n: u32 = kani::any();
    kani::assume(e < 16 && (1..=8).contains(&n));
    let i = 1u32 << e;
    let a = align_frame(frame, i, n);
    assert_eq!(a & (i - 1), 0);
    assert!(a > frame);
    assert!(a <= frame + i * n);
    assert!(a + i > frame + i * n);
}

/// The XferNotReady frame refreshed from `DSTS.SOFFN` keeps DSTS's low
/// 14 bits, never goes back, and moves less than one 14-bit wrap.
#[kani::proof]
fn isoc_refresh_frame() {
    let frame = u32::from(kani::any::<u16>());
    let soffn: u32 = kani::any();
    kani::assume(soffn < 1 << 14);
    let f = refresh_frame(frame, soffn);
    assert_eq!(f & FRNUMBER_MASK, soffn);
    assert!(f >= frame && f - frame < 1 << 14);
    // The attempt schedule only moves forward.
    let b: u8 = kani::any();
    let i: u32 = kani::any();
    kani::assume(i < 5);
    assert!(future_interval(i + 1, b) == future_interval(i, b) + 1);
    assert!(future_interval(0, b) >= 1);
}

/// STAR 9001202023: whichever bits 15:14 are right, the two probes
/// identify them, and the probe frame carries them above the event's low
/// 14 bits at least four (micro)frames ahead.
#[kani::proof]
fn isoc_quirk_combo() {
    let truth: u8 = kani::any();
    kani::assume(truth < 4);
    let pass = |t: u8| t == truth || t == (truth + 1) % 4;
    assert_eq!(quirk_combo(pass(0), pass(1)), truth);
    let frame = u32::from(kani::any::<u16>());
    let e: u32 = kani::any();
    kani::assume(e < 16);
    let f = quirk_frame(frame, truth, 1 << e);
    let base = (frame & FRNUMBER_MASK) | (u32::from(truth) << 14);
    assert!(f >= base + 4 && f - base == (1u32 << e).max(4));
}

/// The high-speed isochronous packet count fits `PCM1` and counts the
/// packets of the request.
#[kani::proof]
fn isoc_pcm1() {
    let len: u32 = kani::any();
    let maxp: u16 = kani::any();
    kani::assume(len <= 3 * 1024 && (1..=1024).contains(&maxp));
    let m = hs_pcm1(len, maxp);
    assert!(m <= 2);
    let maxp = u32::from(maxp);
    if len > 2 * maxp {
        assert_eq!(m, 2);
    } else if len > maxp {
        assert_eq!(m, 1);
    } else {
        assert_eq!(m, 0);
    }
}

/// A granted TX FIFO lies after those before it, inside the RAM, with at
/// least one packet and at most the want.
#[kani::proof]
fn fifo_resize_in_ram() {
    let ram: u32 = kani::any();
    let one: u32 = kani::any();
    let pending: u32 = kani::any();
    let last: u32 = kani::any();
    let want: u32 = kani::any();
    kani::assume(ram < 0x7000 && (1..600).contains(&one) && pending < 32);
    kani::assume(last < 0x7000 && (1..=16).contains(&want));
    let b = FifoBudget {
        ram_depth: ram,
        fifo: one,
        unsized_eps: pending,
        last_depth: last,
        fifo0_start: 0,
        dwc3: kani::any(),
    };
    if let Some((reg, new_last)) = b.resize(want) {
        let depth = b.depth_of(reg);
        assert!(new_last < ram);
        assert_eq!(new_last, last + depth);
        assert_eq!(reg >> 16, last);
        assert!(depth > one && depth <= want * one + 1);
    }
}

/// Every TRB a request puts on the ring is handed over (`HWO`), is
/// isochronous exactly on an isochronous endpoint (first-of-interval at
/// node 0), chains or interrupts but never both unless asked, carries
/// `LST` only as a non-MST stream's last, and the stream id only on a
/// stream endpoint.
#[kani::proof]
fn trb_flags_rules() {
    let kind = EpType::from_attributes(kani::any());
    kani::assume(kind != EpType::Control);
    let f = TrbFlags {
        kind,
        dir_in: kani::any(),
        stream_capable: kani::any(),
        mst: kani::any(),
        short_not_ok: kani::any(),
        no_interrupt: kani::any(),
        is_last: kani::any(),
        stream_id: kani::any(),
    };
    let node: usize = kani::any();
    kani::assume(node < 4);
    let chain: bool = kani::any();
    let c = f.ctrl(node, chain);
    assert!(c.is_set(TrbCtrl::HWO));
    let t = TrbType::from_raw(c.get(TrbCtrl::TRBCTL)).unwrap();
    match kind {
        EpType::Isochronous if node == 0 => assert_eq!(t, TrbType::IsochronousFirst),
        EpType::Isochronous => assert_eq!(t, TrbType::Isochronous),
        _ => assert_eq!(t, TrbType::Normal),
    }
    assert_eq!(c.is_set(TrbCtrl::CHN), chain);
    assert_eq!(c.is_set(TrbCtrl::IOC), !f.no_interrupt && !chain);
    if c.is_set(TrbCtrl::LST) {
        assert!(!chain && f.stream_capable && f.is_last && !f.mst);
    }
    let sid = c.get(TrbCtrl::SID_SOFN);
    if kind == EpType::Bulk && f.stream_capable {
        assert_eq!(sid, u32::from(f.stream_id));
    } else {
        assert_eq!(sid, 0);
    }
    // Continue on Short Packet: OUT without streams, or MST streams.
    assert_eq!(
        c.is_set(TrbCtrl::CSP),
        (!f.dir_in && !f.stream_capable) || (f.stream_capable && f.mst)
    );
}

/// On an isochronous endpoint `zero` adds no TRB; OUT alignment still does,
/// and fills the last packet. For any packet size and any length, given the
/// remainder: dividing by an unknown size is slow, and [`request_shape`]
/// has the division at every usual size.
#[kani::proof]
fn request_shape_isoc() {
    let dir_in: bool = kani::any();
    let mps: u16 = kani::any();
    let (total, rem): (u32, u32) = (kani::any(), kani::any());
    kani::assume(rem < u32::from(mps) && rem <= total);
    let s = RequestShape::with_rem(dir_in, true, mps, total, rem, kani::any());
    if dir_in {
        assert!(!s.bounce && s.normal && s.bounce_len == 0);
    } else {
        assert_eq!(s.normal, total != 0);
        assert_eq!(s.bounce, rem != 0 || total == 0);
        let last = if s.bounce { u32::from(mps) } else { 0 };
        assert_eq!(rem + s.bounce_len, last);
    }
}

/// INCRx never enables an extra fixed size. The permission for
/// undefined-length bursts has its own bit.
#[kani::proof]
fn burst_and_function_fields() {
    let n: u32 = kani::any();
    let undefined: bool = kani::any();
    if let Some(value) = crate::IncrBurst::new(n, undefined) {
        let bits = value.bits();
        assert_eq!(bits & 1 != 0, undefined);
        if n == 1 {
            assert_eq!(bits & 0xfe, 0);
        } else {
            assert_eq!(u32::from(bits & 0xfe) * 2, n);
            assert!(n.is_power_of_two());
        }
    }
    let interface: u8 = kani::any();
    let command = crate::wire::cmd::dgcmd::function_wake(interface);
    assert_eq!(command >> 4, u32::from(interface));
    assert_eq!(command & 15, 1);
}

/// The fixed RAM partition cannot wrap or truncate a field.
#[kani::proof]
fn fixed_partition() {
    let first: u32 = kani::any();
    let used: u32 = kani::any();
    let size: u32 = kani::any();
    let limit: u32 = kani::any();
    if let Some((reg, last)) = crate::wire::fifo::place_fixed(first, used, size, limit) {
        assert_eq!(last, used + size);
        assert!(last < limit);
        assert_eq!(reg & 0xffff, size);
        assert_eq!(reg >> 16, (first >> 16) + used);
        assert!((reg >> 16) + size <= 0x1_0000);
    }
}

/// The interrupter selection never changes packet size or endpoint.
#[kani::proof]
fn offload_command_fields() {
    let interrupt: u8 = kani::any();
    let cfg = EpConfig {
        number: kani::any(),
        kind: EpType::Bulk,
        max_packet: kani::any(),
        max_burst: kani::any(),
        interval: 0,
        superspeed: true,
        full_speed: false,
        streams: kani::any(),
        action: ConfigAction::Init,
    };
    let config = EpCmd::SetOffloadConfig {
        config: cfg,
        interrupt,
    }
    .encode();
    assert_eq!(config.params[0], cfg.params()[0]);
    assert_eq!(config.params[1] & 31, u32::from(interrupt) & 31);
    assert_eq!(config.params[1] & 0xb00, 0xb00);
    assert_eq!((config.params[1] >> 25) & 31, u32::from(cfg.number) & 31);
    let trb: u64 = kani::any();
    let start = EpCmd::StartTransferIoc { trb }.encode();
    assert_eq!(
        (u64::from(start.params[0]) << 32) | u64::from(start.params[1]),
        trb
    );
    assert!(start.cmd.is_set(Depcmd::CMDIOC));
}

/// Root-port power removal never writes one to a reset, enable, link
/// strobe or change field. Every possible root port lies in the window.
#[kani::proof]
fn host_power_preserves_wake_without_replaying_status() {
    use crate::regs::{XHCI_REGS_END, xhci as x};
    let raw: u32 = kani::any();
    let write = x::power_off(raw);
    assert_eq!(
        write & (x::PORT_POWER | 2 | 16 | (0xff << 16) | (1 << 31)),
        0
    );
    assert_eq!(write & (7 << 25), raw & (7 << 25));
    let i: u8 = kani::any();
    let addr = x::caplength(kani::any()) + x::PORTSC_BASE + usize::from(i) * x::PORTSC_STRIDE;
    assert!(addr + 3 <= XHCI_REGS_END);
}
