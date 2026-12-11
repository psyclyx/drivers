//! `probe` audits over the driver: the fence and sync auditors over
//! bring-up, the clock, LTR and a suspend/resume round; and a surprise
//! removal at every access of bring-up.
//!
//! The block has no DMA, so the audits assert the driver issues none and
//! that its map marks every register `unordered`. The sweep checks that a
//! function that left is reported `Gone` from a register that cannot read
//! all ones when present (`LPSS_PRIV_CAPS`, the LTR and clock registers).

mod common;

use common::*;
use hw::{Kind, Window};
use intel_lpss::regs::LPSS_PRIV;
use intel_lpss::{Controller, LPSS_PRIV_OFFSET};
use intel_lpss_model::{LpssModel, ModelConfig};
use probe::fault::{Faulty, Removal};
use sim::{DMA_BASE, Sim};

#[test]
fn bring_up_passes_the_fence_and_sync_audits() {
    for m in [ModelConfig::i2c(), ModelConfig::uart(), ModelConfig::spi()] {
        let f = m.function;
        let (sim, mut lpss) = world(m);
        bring_up(&sim, &mut lpss);
        if f.has_divider() {
            lpss.set_clock_rate(1_000_000).unwrap();
            lpss.enable_clock().unwrap();
        }
        lpss.set_latency_tolerance(Some(10)).unwrap();
        let ctx = lpss.suspend(&sim).unwrap();
        lpss.resume(&sim, &ctx);
        let t = sim.records();
        assert_eq!(probe::audit::fences(&t, LPSS_PRIV).collect::<Vec<_>>(), []);
        assert_eq!(probe::audit::sync(&t, LPSS_PRIV).collect::<Vec<_>>(), []);
        // Every access lands on a named private register.
        for s in &t {
            if let Some(io) = s.record.io() {
                let off = io.offset - LPSS_PRIV_OFFSET;
                assert!(
                    off.is_multiple_of(4) && off < 0x100,
                    "{off:#x} outside the private block"
                );
            }
        }
    }
}

/// Attach, `init` and (for a function with a divider) a clock rate set,
/// enabled and read back, with the function gone after `k` accesses.
fn removed_after(m: ModelConfig, k: u64) -> (Result<u64, intel_lpss::Error>, u64, u64) {
    let sim = Sim::new(LpssModel::plain(m), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(Window::new(sim.mmio(), LPSS_PRIV_OFFSET), &removal);
    let id = match m.function {
        intel_lpss::Function::I2c => ADL_I2C,
        intel_lpss::Function::Uart => ADL_UART,
        intel_lpss::Function::Spi => ADL_SPI,
    };
    let r = (|| {
        let mut lpss = Controller::new(&regs, cfg(id))?;
        lpss.init(&sim)?;
        if m.function.has_divider() {
            lpss.set_clock_rate(1_843_200)?;
            lpss.enable_clock()?;
        }
        lpss.clock_rate()
    })();
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    for m in [ModelConfig::i2c(), ModelConfig::uart(), ModelConfig::spi()] {
        let (r, clean, lost) = removed_after(m, u64::MAX);
        let want = r.expect("clean bring-up");
        assert_eq!(lost, 0);
        assert!(clean >= 7, "{clean}");
        for k in 0..=clean {
            let (r, _, lost) = removed_after(m, k);
            match r {
                Err(e) => assert_eq!(
                    e.kind(),
                    Kind::Gone,
                    "{:?} gone after {k}: {e:?}",
                    m.function
                ),
                Ok(v) => {
                    assert_eq!(
                        lost, 0,
                        "{:?} gone after {k} of {clean}: Ok with lost reads",
                        m.function
                    );
                    assert_eq!(v, want);
                }
            }
        }
    }
}
