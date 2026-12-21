//! Real register path, audit and removal after every access.
use exynos_smfc::{Completion, Config, Decode, Encode, Format, Image, Stream, Tables, Variant};
use exynos_smfc::{Controller, Error, Result, regs::SMFC};
use exynos_smfc_model::{ModelConfig, SmfcModel};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;
use sim::{DMA_BASE, SimDma};
fn cfg() -> Config {
    Config::new(Variant::Exynos8890)
}
fn world() -> Sim<SmfcModel> {
    Sim::new(SmfcModel::new(ModelConfig::default()), DMA_BASE)
}
fn buffers(s: &Sim<SmfcModel>) -> (SimDma<SmfcModel>, SimDma<SmfcModel>) {
    let input = s.alloc(4096, 64);
    let output = s.alloc(16384, 64);
    s.with_device(|m, _| m.map(&input, &output));
    (input, output)
}
fn gray() -> Image {
    Image::packed(Format::Gray, 8, 8, 0).unwrap()
}
fn compressed() -> Stream {
    Stream::new(17, 4096)
}

async fn path<M: Mmio>(s: &Sim<SmfcModel>, m: M) -> Result<()> {
    let (input, output) = buffers(s);
    let mut c = Controller::new(m, input, output, cfg())?;
    c.start(s)?;
    c.write_input(0, &[88; 64])?;
    let (job, completion) = c.encode(s, Encode::new(gray(), compressed())).await?;
    let Completion::Encoded { main, .. } = completion else {
        panic!()
    };
    let mut stream = [0; 512];
    let size = main.len as usize;
    c.read_output(job, 17, &mut stream[..size])?;
    c.release(job)?;
    c.write_input(11, &stream[..size])?;
    let mut tables = Tables::new();
    let req = Decode::new(Stream::new(11, main.len), gray());
    let (job, completion) = c.decode(s, req, &mut tables).await?;
    assert_eq!(completion, Completion::Decoded(gray()));
    let mut pixels = [0; 64];
    c.read_output(job, 0, &mut pixels)?;
    assert_eq!(pixels, [88; 64]);
    c.release(job)?;
    c.recover(s)?;
    c.stop(s)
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
        let parsed_tables = s.records();
        assert_eq!(audit::fences(&parsed_tables, SMFC).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&parsed_tables, SMFC).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 310);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_smfc removal sweep over {count} accesses");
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
        let mut c = Controller::new(s.mmio(), input, output, cfg()).unwrap();
        c.start(&s).unwrap();
        let job = c
            .submit_encode(&s, Encode::new(gray(), compressed()))
            .unwrap();
        c.stop(&s).unwrap();
        job
    };
    let mut c = Controller::new(
        ZeroMmio,
        hw::dma::HostDma::new([0u8; 512], DMA_BASE),
        hw::dma::HostDma::new([0u8; 8192], DMA_BASE.offset(512)),
        cfg(),
    )
    .unwrap();
    let mut tables = Tables::new();
    let sizes = [
        measured(c.wait(&h, job)),
        measured(c.encode(&h, Encode::new(gray(), compressed()))),
        measured(c.decode(&h, Decode::new(compressed(), gray()), &mut tables)),
    ];
    eprintln!("exynos_smfc future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
