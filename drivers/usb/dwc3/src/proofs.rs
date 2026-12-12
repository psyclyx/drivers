//! Kani harnesses for the pure parts: TRB ring index arithmetic, the TRB
//! and event codecs, endpoint command encodings, the request shape, the
//! PHY bracket, the derived arithmetic of `GHWPARAMS` and the clocks, the
//! threshold layouts, and the version comparisons.

use crate::ctrl::power_down_scale;
use crate::ep::RequestShape;
use crate::gadget::PhyGuard;
use crate::regs::Depcmd;
use crate::wire::cmd::{
    CmdDone, ConfigAction, DEPCMD_ENDTRANSFER, EpCmd, EpConfig, EpType, SelTiming,
};
use crate::wire::event::Event;
use crate::wire::hwparams::{Ip, RefClk, Version, connect_speed, nump, rev};
use crate::wire::threshold::{self, Layout};
use crate::wire::trb::{LINK_SLOT, Trb, TrbCtrl, TrbSize, next_slot, prev_slot, trbs_left};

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
