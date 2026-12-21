//! Render a one-pixel horizontal correction through the C-loader.
use blit::{Address, Engine, Storage};
use exynos_gdc::{
    Config, Controller, Format, Grid, Image, Job, POINTS, Pixel, Revision, Warp, regs,
};
use exynos_gdc_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::Sim;
fn main() {
    let revision = Revision::V11;
    let s = Sim::new(
        Model::new(ModelConfig::new(revision)),
        BusAddr(0x5_0000_0000),
    );
    let images = [s.alloc(6144, 64), s.alloc(6144, 64)];
    let loader = s.alloc(regs::LOADER_BYTES, 64);
    s.with_device(|m, _| {
        m.map(&images).unwrap();
        m.map_loader(&loader);
    });
    let mut c =
        Controller::new(s.mmio(), Config::new(revision), images, Some((loader, 0))).unwrap();
    s.run(c.start(&s)).unwrap();
    c.buffers()
        .write(Address::base(0), &[23, 41, 67, 99])
        .unwrap();
    let frame = |n| Image::new(Format::new(Pixel::Gray8), 96, 64, Storage::one(n));
    let grid = Grid {
        horizontal: &[256; POINTS],
        ..Grid::IDENTITY
    };
    c.submit(&s, Job::new(7, frame(0), frame(1), Warp::Input(grid)))
        .unwrap();
    let done = s.run(c.wait(&s)).unwrap();
    let mut out = [0; 3];
    c.buffers().read(Address::base(1), &mut out).unwrap();
    assert_eq!(out, [41, 67, 99]);
    s.run(c.stop(&s)).unwrap();
    println!(
        "GDC frame {} corrected {POINTS} grid points, output {out:?}",
        done.id
    );
}
