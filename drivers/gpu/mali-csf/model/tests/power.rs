//! Rails, reset, L2, flushes and the registers around them.
mod common;

use common::*;
use hw::{Mmio, time::us};
use mali_csf_model::{Injection, Line, ModelConfig, Violation};

#[test]
fn identity_and_reset_values() {
    let w = powered(ModelConfig::default());
    let id = w.r(0);
    assert_eq!((id >> 28, id >> 16 & 0xf), (11, 2));
    assert_eq!(w.r(0x100).count_ones(), 7, "shader cores");
    assert_eq!(w.r(0x14) & 0xffff, 0x2830);
    assert_eq!(w.r(0x18), 0xff, "address spaces");
    assert_eq!(w.mmio.read64(0x120), 1);
    w.clean();
}

#[test]
fn a_masked_reset_interrupt_never_shows() {
    let w = powered(ModelConfig::default());
    w.w(GPU_IRQ_MASK, 0);
    w.w(GPU_CMD, 0x101);
    w.sim.advance(us(1000));
    assert!(!w.model(|m| m.line(Line::Gpu)));
    w.expect(&[Violation::ResetIrqMasked]);
}

#[test]
fn reset_forgets_the_hash() {
    let w = powered(ModelConfig::default());
    w.clean();
    w.reset();
    assert_eq!(w.r(L2_READY), 0);
    w.w(L2_PWRON, 1);
    w.wait(L2_READY, 1, 1);
    w.expect(&[Violation::L2Hash]);
}

#[test]
fn configuration_latches_only_with_l2_off() {
    let w = powered(ModelConfig::default());
    w.w(ASN_HASH, 1);
    assert_eq!(w.r(ASN_HASH), 0x36_db6d);
    w.expect(&[Violation::L2ConfigWhileOn]);
    w.l2_off();
    w.w(ASN_HASH, 1);
    assert_eq!(w.r(ASN_HASH), 1);
    w.clean();
}

#[test]
fn coherency_must_be_switched_off() {
    let w = powered(ModelConfig::default());
    w.l2_off();
    w.w(COHERENCY_ENABLE, 0);
    w.l2_on();
    w.expect(&[Violation::CoherencyProtocol]);
}

#[test]
fn hung_resets() {
    let w = powered(ModelConfig::default());
    w.inject(Injection::HangSoftReset);
    w.w(GPU_CMD, 0x101);
    let done = |w: &World| w.poll(GPU_IRQ_RAWSTAT, RESET_COMPLETED, RESET_COMPLETED, us(5000));
    assert!(!done(&w));
    w.w(GPU_CMD, 0x201);
    assert!(done(&w));
    w.w(GPU_IRQ_CLEAR, !0);
    w.inject(Injection::HangReset);
    w.w(GPU_CMD, 0x201);
    assert!(!done(&w));
    w.model(mali_csf_model::Model::heal);
    w.w(GPU_CMD, 0x201);
    assert!(done(&w));
}

#[test]
fn flushes_one_at_a_time() {
    let w = powered(ModelConfig::default());
    let id = w.r(LATEST_FLUSH);
    w.flush(CLEAN_ALL);
    assert_eq!(w.r(LATEST_FLUSH), id, "a clean invalidates nothing");
    w.flush(FLUSH_ALL);
    assert_eq!(w.r(LATEST_FLUSH), id + 1);
    w.clean();

    w.w(GPU_CMD, FLUSH_ALL);
    w.w(GPU_CMD, FLUSH_ALL);
    w.expect(&[Violation::OverlappingFlush]);
    w.wait(
        GPU_IRQ_RAWSTAT,
        CLEAN_CACHES_COMPLETED,
        CLEAN_CACHES_COMPLETED,
    );
    w.w(GPU_CMD, FLUSH_ALL);
    w.expect(&[Violation::StaleFlushCompletion]);
    w.sim.advance(us(100));
    w.w(GPU_IRQ_CLEAR, !0);

    w.l2_off();
    w.w(GPU_CMD, FLUSH_ALL);
    w.expect(&[Violation::FlushWhileL2Off]);
}

#[test]
fn a_hung_flush() {
    let w = powered(ModelConfig::default());
    w.inject(Injection::HangFlush);
    w.w(GPU_CMD, FLUSH_ALL);
    w.sim.advance(us(200_000));
    assert_eq!(w.r(GPU_IRQ_RAWSTAT) & CLEAN_CACHES_COMPLETED, 0);
    w.model(mali_csf_model::Model::heal);
    w.reset();
    w.l2_on();
    w.flush(FLUSH_ALL);
    w.clean();
}

#[test]
fn rails() {
    let w = powered(ModelConfig::default());
    w.model(mali_csf_model::Model::rails_off);
    assert_eq!(w.r(0), !0);
    w.expect(&[Violation::AccessWhileOff(0)]);
    w.sim.with_device(|m, cx| m.rails_on(cx, true));
    assert_eq!(w.r(L2_READY), 1, "kept");
    w.model(mali_csf_model::Model::rails_off);
    w.sim.with_device(|m, cx| m.rails_on(cx, false));
    assert_eq!((w.r(L2_READY), w.r(GPU_IRQ_MASK)), (0, 0), "lost");
    w.clean();
}

#[test]
fn unimplemented_bits_and_unknown_registers() {
    let w = powered(ModelConfig {
        unimplemented: vec![(0xf0c, 0x0f00_0000)],
        ..ModelConfig::default()
    });
    w.w(0xf0c, 0x0a80_0001);
    assert_eq!(w.r(0xf0c), 0x0080_0001);
    w.clean();
    // FLUSH_PA_RANGE's argument registers belong to architecture 12.
    w.w(0x70, 1);
    w.expect(&[Violation::UnknownRegister(0x70)]);
}

#[test]
fn the_host_leaves_cores_alone() {
    let w = powered(ModelConfig::default());
    w.w(0x180, 1);
    w.sim.advance(us(1000));
    assert_eq!(w.r(0x140), 0);
    w.expect(&[Violation::HostCorePower]);
}

#[test]
fn interrupt_injections() {
    let w = powered(ModelConfig::default());
    w.w(GPU_IRQ_MASK, !0);
    w.w(GPU_IRQ_CLEAR, !0);
    w.inject(Injection::LoseInterrupts(Line::Gpu, 1));
    w.inject(Injection::GpuIrq(2));
    assert_eq!(w.r(GPU_IRQ_RAWSTAT), 0);
    w.inject(Injection::DelayInterrupts(Line::Gpu, us(100)));
    w.inject(Injection::GpuIrq(2));
    w.inject(Injection::BusFault(Some(3)));
    assert_eq!(w.r(GPU_IRQ_RAWSTAT), 0);
    w.sim.advance(us(100));
    assert_eq!(w.r(GPU_IRQ_RAWSTAT), 3, "both at once");
    assert_eq!(w.sim.asserted_vectors(), [2]);
    // Type 0x80, a read, address and slot valid, slot 3.
    assert_eq!(w.r(GPU_FAULT_STATUS) & 0xffff, 0x3e80);
    w.w(GPU_CMD, 7);
    assert_eq!(w.r(GPU_FAULT_STATUS), 0);
}

#[test]
fn gone() {
    let w = powered(ModelConfig::default());
    w.model(mali_csf_model::Model::vanish);
    assert_eq!(w.r(0), !0);
    assert!(!w.sim.irq_asserted());
}

#[test]
fn l2_that_does_not_move() {
    let w = powered(ModelConfig::default());
    w.inject(Injection::HangL2);
    w.w(L2_PWROFF, 1);
    assert!(!w.poll(L2_READY, 1, 0, us(100_000)));
    w.model(mali_csf_model::Model::heal);
    w.l2_off();
    w.clean();
}
