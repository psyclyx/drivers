//! Real register path, audit and removal after every access.
use cdm::{Builder, Command, Dmi};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_cdm::{Arbitration, Config, Fifo, Upload};
use qcom_cdm::{Controller, Error, Result, regs::CDM};
use qcom_cdm_model::{CdmModel, ModelConfig};
use sim::Sim;
use sim::{DMA_BASE, SimDma};
const WRITE: [u32; 4] = [0x0801_0000, 0x0400_0001, 0x40, 0xcafe_f00d];
fn cfg() -> Config {
    let mut config = Config::new(Arbitration::RoundRobin, 128);
    config.depths = [4; 4];
    config.priority_group = 3;
    config
}
fn world() -> Sim<CdmModel> {
    Sim::new(CdmModel::new(ModelConfig::default()), DMA_BASE)
}
fn buffer(s: &Sim<CdmModel>, len: usize) -> SimDma<CdmModel> {
    let d = s.alloc(len, 64);
    s.with_device(|m, _| m.map(&d));
    d
}
fn inputs(s: &Sim<CdmModel>) -> (Upload<SimDma<CdmModel>>, Upload<SimDma<CdmModel>>, [u32; 5]) {
    let program = Upload::program(buffer(s, 64), &WRITE).unwrap();
    let table = Upload::table(buffer(s, 64), &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    let mut words = [0; 5];
    Builder::new(&mut words)
        .extend(&[
            Command::Indirect(program.span()),
            Command::Dmi {
                mode: Dmi::Double,
                offset: 0x100,
                select: 5,
                source: table.span(),
            },
        ])
        .unwrap();
    (program, table, words)
}

async fn path<M: Mmio>(s: &Sim<CdmModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, buffer(s, cfg().bytes()?), cfg())?;
    c.start(s).await?;
    let (program, table, words) = inputs(s);
    let t = c.submit_with(s, Fifo::F3, &words, &[&program, &table], true)?;
    c.wait(s, t).await?;
    for f in Fifo::ALL {
        c.submit(s, f, &WRITE)?;
    }
    c.drain(s).await?;
    c.diagnosis()?;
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
        assert_eq!(audit::fences(&t, CDM).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CDM).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 150);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_cdm removal sweep over {count} accesses");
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
    let t = {
        let s = world();
        let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
        s.run(c.start(&s)).unwrap();
        let t = c.submit(&s, Fifo::F0, &WRITE).unwrap();
        s.run(c.wait(&s, t)).unwrap();
        s.run(c.stop(&s)).unwrap();
        t
    };
    let mut c = Controller::new(
        ZeroMmio,
        hw::dma::HostDma::new([0u8; 2048], DMA_BASE),
        cfg(),
    )
    .unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h, t)),
        measured(c.wait_space(&h, Fifo::F0)),
        measured(c.drain(&h)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_cdm future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
