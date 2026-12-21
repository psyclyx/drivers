//! Convert one MIPI RAW10 stripe into high-aligned 16-bit samples.
use csi2::{Bayer, Raw};
use qcom_ope::{
    Alignment, Config, Controller, Frame, Pack, Plane, Port, Read, Stripe, Unpack, Write,
};
use qcom_ope_model::{ModelConfig, OpeModel};
use sim::{DMA_BASE, Sim};

fn main() {
    let s = Sim::new(OpeModel::new(ModelConfig::default()), DMA_BASE);
    let input = s.alloc(64, 64);
    let output = s.alloc(64, 64);
    s.with_device(|m, _| m.map(&input, &output));
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut line = [0; 10];
    let pixels = [0, 1, 15, 19, 256, 511, 1022, 1023];
    Raw::Bits10.pack(&pixels, &mut line).unwrap();
    c.write_input(0, &line).unwrap();
    let mut dst = Write::new(Plane::new(0, 8, 1, 16), Pack::Plain10);
    dst.alignment = Alignment::High;
    let stripe = Stripe::raw(
        Bayer::Grbg,
        Read::new(Plane::new(0, 8, 1, 16), Unpack::Mipi10),
    )
    .output(Port::VideoY, dst)
    .unwrap();
    let job = c.submit(&s, Frame::new(&[stripe])).unwrap();
    s.run(c.wait(&s, job)).unwrap();
    let mut result = [0; 16];
    c.read_output(&s, job, 0, &mut result).unwrap();
    for (bytes, pixel) in result.as_chunks::<2>().0.iter().zip(pixels) {
        assert_eq!(u16::from_le_bytes(*bytes), pixel << 6);
    }
    c.release(job).unwrap();
    s.run(c.stop(&s)).unwrap();
    println!("qcom-ope converted {} packed RAW10 samples", pixels.len());
}
