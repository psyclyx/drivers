//! Encode and decode a grayscale image through the SMFC register path.
use exynos_smfc::Controller;
use exynos_smfc::{Completion, Config, Decode, Encode, Format, Image, Stream, Tables, Variant};
use exynos_smfc_model::{ModelConfig, SmfcModel};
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

fn main() {
    let s = world();
    s.run(async {
        let m = s.mmio();
        let s = &s;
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
        println!(
            "SMFC encoded {size} bytes and recovered {} pixels",
            pixels.len()
        );
        c.release(job)?;
        c.recover(s)?;
        c.stop(s)
    })
    .unwrap();
}
