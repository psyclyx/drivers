//! Real register path, audit and removal after every access.
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_ope::{Config, Frame};
use qcom_ope::{Controller, Error, Result, regs::OPE};
use qcom_ope_model::OpeModel;
use sim::DMA_BASE;
use sim::Sim;
mod common;
use common::{buffers, copy, world};
use qcom_ope::{Pp, Tuning};

async fn path<M: Mmio>(s: &Sim<OpeModel>, m: M) -> Result<()> {
    let (input, output) = buffers(s);
    let mut c = Controller::new(m, input, output, Config::default())?;
    c.start(s).await?;
    c.write_input(0, &[7; 16])?;
    let tunes = [Tuning::Registers {
        first: Pp::new(0, 0x60)?,
        values: &[5, 1],
    }];
    let stripes = [copy()];
    let mut frame = Frame::new(&stripes);
    frame.double = &tunes;
    let j = c.submit(s, frame)?;
    c.wait(s, j).await?;
    let mut result = [0; 16];
    c.read_output(s, j, 0, &mut result)?;
    assert_eq!(result, [7; 16]);
    c.output(s, j)?;
    c.release(j)?;
    c.recover(s).await?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, OPE).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, OPE).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 140);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_ope removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let job = {
        let s = world();
        let (input, output) = buffers(&s);
        let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
        s.run(c.start(&s)).unwrap();
        let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
        s.run(c.stop(&s)).unwrap();
        j
    };
    let mut c = Controller::new(
        ZeroMmio,
        hw::dma::HostDma::new([0u8; 256], DMA_BASE),
        hw::dma::HostDma::new([0u8; 512], DMA_BASE.offset(256)),
        Config::default(),
    )
    .unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h, job)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_ope future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
