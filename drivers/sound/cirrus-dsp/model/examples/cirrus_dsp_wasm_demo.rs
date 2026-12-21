//! Program a synthetic HALO control and verify its tuned value.
use cirrus_dsp::{Algorithm, Coefficients, Firmware, Layout, Space, discover, download};
use cirrus_dsp_model::{
    Memory,
    image::{Image, ROOT, Tuning},
};
fn main() {
    let mut image = Image::new(ROOT, &[]);
    image.controls(ROOT.id, &[(Space::X, b"GAIN", 1, 4)]);
    let bytes = image.bytes();
    let fw = Firmware::parse(&bytes).unwrap();
    let mut tuning = Tuning::new(ROOT.version);
    tuning.add(ROOT, Space::X, 4, &123u32.to_be_bytes());
    let bytes = tuning.bytes();
    let file = Coefficients::parse(&bytes).unwrap();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut ram = Memory::default();
    let mut algs = [Algorithm::EMPTY; 1];
    let layout = Layout::Cs35l41;
    s.run(download(&mut ram, &s, layout, fw)).unwrap();
    let dir = s.run(discover(&mut ram, &s, layout, &mut algs)).unwrap();
    s.run(dir.apply(&mut ram, &s, file)).unwrap();
    let sym = dir.symbol(fw, ROOT.id, Space::X, b"GAIN").unwrap();
    assert_eq!(ram.get(sym.register), 123);
    println!("HALO firmware {:#x}, GAIN = 123", dir.firmware().id);
}
