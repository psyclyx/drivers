//! All supported rates, gate protocols and reset bindings.
use clock::Demand;
use qcom_cc::{Block, Config, Controller, Inputs, tree::Kind};
use qcom_cc_model::{Model, Supplies};
use sim::{DMA_BASE, Sim};
#[test]
fn bindings() {
    for (block, nodes, roots, gates, rates) in [
        (Block::Gcc, 188, 50, 118, 366),
        (Block::Dispcc, 23, 7, 14, 15),
        (Block::Gpucc, 15, 2, 11, 8),
    ] {
        let mut counts = (0, 0, 0, 0);
        for (i, d) in block.clocks().iter().enumerate() {
            assert_eq!(d.id as usize, i);
            if matches!(d.kind, Kind::Unused) {
                assert!(block.clock(d.id).is_err());
                continue;
            }
            counts.0 += 1;
            match d.kind {
                Kind::Root(r) => {
                    assert!(r.mux.iter().any(|m| m.0 == 0));
                    counts.1 += 1;
                    for f in r.rates {
                        counts.3 += 1;
                        r.parent(f.sel).unwrap();
                        f.config().unwrap();
                        f.counters(r.mnd, 1, 2).unwrap();
                        assert!(d.limits.select(f.hz).is_some());
                    }
                }
                Kind::Branch(g) => {
                    counts.2 += 1;
                    if let Some(parent) = g.parent {
                        block.clock(parent).unwrap();
                    }
                }
                _ => (),
            }
        }
        assert_eq!(counts, (nodes, roots, gates, rates));
    }
}
#[test]
fn all_rates() {
    for block in [Block::Gcc, Block::Dispcc, Block::Gpucc] {
        let s = Sim::new(Model::new(block), DMA_BASE);
        let mut rails = Supplies::default();
        let inputs = Inputs {
            gcc_disp: 300_000_000,
            gpu_gpll0_div: 300_000_000,
            ..Inputs::default()
        };
        let mut cc = Controller::new(s.mmio(), Config::new(block, inputs));
        s.run(cc.start(&mut rails, &s)).unwrap();
        s.run(cc.sync(&mut rails, &s)).unwrap();
        for d in block.clocks() {
            let Kind::Root(r) = d.kind else { continue };
            for f in r.rates {
                let set = s.run(cc.set(&mut rails, &s, d.id, Demand::Rate(u64::from(f.hz))));
                assert_eq!(set, Ok(()), "{} at {}", d.name, f.hz);
                let real = cc.rate(d.id).unwrap();
                assert!(
                    real.abs_diff(f.hz) <= 500,
                    "{} at {} -> {real}",
                    d.name,
                    f.hz
                );
                assert_eq!(cc.target(d.id), Ok(Some(f.hz)));
            }
            s.run(cc.set(&mut rails, &s, d.id, Demand::Off)).unwrap();
        }
        s.run(cc.stop(&mut rails, &s)).unwrap();
    }
}
#[test]
fn gates_and_resets() {
    for block in [Block::Gcc, Block::Dispcc, Block::Gpucc] {
        let s = Sim::new(Model::new(block), DMA_BASE);
        let mut rails = Supplies::default();
        let mut cc = Controller::new(s.mmio(), Config::new(block, Inputs::default()));
        s.run(cc.start(&mut rails, &s)).unwrap();
        for d in block.clocks() {
            let Kind::Branch(g) = d.kind else { continue };
            let on = || s.with_device(|m, _| m.word(g.offset) & (1 << g.bit) != 0);
            assert_eq!(on(), g.critical, "{}", d.name);
            let set = s.run(cc.set(&mut rails, &s, d.id, Demand::Gate));
            assert_eq!(set, Ok(()), "{}", d.name);
            assert!(on(), "{}", d.name);
            s.run(cc.set(&mut rails, &s, d.id, Demand::Off)).unwrap();
            assert_eq!(on(), g.critical, "{}", d.name);
        }
        for (id, &reg) in block.resets().iter().enumerate() {
            s.with_device(|m, _| m.poke(reg, 0xa0));
            cc.reset(id as u16, true).unwrap();
            s.with_device(|m, _| assert_eq!(m.word(reg), 0xa1));
            s.run(cc.pulse(&s, id as u16)).unwrap();
            s.with_device(|m, _| assert_eq!(m.word(reg), 0xa0));
        }
        assert!(cc.reset(block.resets().len() as u16, true).is_err());
    }
}

#[test]
fn clock_ceilings() {
    use qcom_cc::gcc::{
        GCC_QUPV3_WRAP0_S0_CLK as DFS, GCC_SDCC1_AHB_CLK as GATE, GCC_SDCC1_APPS_CLK as CARD,
        GCC_SDCC1_APPS_CLK_SRC as ROOT, GCC_SDCC2_APPS_CLK as SD,
    };
    let block = Block::Gcc;
    let Kind::Root(r) = block.clock(ROOT).unwrap().kind else {
        unreachable!()
    };
    // The existing minimum-rate path still rounds up.
    assert_eq!(
        r.select(52_000_000, Inputs::default()).unwrap().hz,
        100_000_000
    );
    assert_eq!(block.table_floor(ROOT, 52_000_000), Ok(50_000_000));
    assert_eq!(block.table_floor(CARD, 52_000_000), Ok(50_000_000));
    assert!(block.table_floor(CARD, 143_999).is_err());
    assert_eq!(block.table_floor(CARD, 144_000), Ok(144_000));
    assert_eq!(block.table_floor(CARD, 400_000_000), Ok(384_000_000));
    assert_eq!(block.table_floor(SD, 208_000_000), Ok(202_000_000));
    for id in [GATE, DFS, u16::MAX] {
        assert!(block.table_floor(id, u32::MAX).is_err());
    }
    assert!(
        Block::Dispcc
            .table_floor(qcom_cc::dispcc::DISP_CC_MDSS_BYTE0_CLK, 50_000_000)
            .is_err()
    );
    for block in [Block::Gcc, Block::Dispcc, Block::Gpucc] {
        for d in block.clocks() {
            if let Kind::Root(r) = d.kind
                && !r.dfs
                && r.mode == qcom_cc::tree::Mode::Table
            {
                let mut previous = None;
                for f in r.rates {
                    assert_eq!(block.table_floor(d.id, f.hz - 1).ok(), previous);
                    assert_eq!(block.table_floor(d.id, f.hz), Ok(f.hz));
                    previous = Some(f.hz);
                }
            }
        }
    }
}
