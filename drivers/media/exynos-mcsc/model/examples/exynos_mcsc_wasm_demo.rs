//! Five WDMA ports sharing one synchronized batch.
use blit::{Address, Engine, Rect, Storage};
use blit_model::Sample;
use exynos_mcsc::{Config, Controller, Format, Input, Job, Output, Pixel, events, regs};
use exynos_mcsc_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::Sim;
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), BusAddr(0xd_0200_0000));
    let buffers: [_; 10] = core::array::from_fn(|_| s.alloc(256, 64));
    let loader = s.alloc(regs::LOADER_BYTES, 64);
    s.with_device(|m, _| {
        m.map(&buffers).unwrap();
        m.map_loader(&loader);
    });
    let mut c = Controller::new(s.mmio(), Config::LINUX, buffers, Some((loader, 0))).unwrap();
    s.run(c.start(&s)).unwrap();
    let slots: [[Storage; 2]; 5] =
        core::array::from_fn(|i| [Storage::one((i * 2) as u8), Storage::one((i * 2 + 1) as u8)]);
    let outputs: [Output; 5] = core::array::from_fn(|i| {
        Output::new(
            i as u8,
            Rect::new((i as u32).cast_signed() * 2, 0, 16, 16),
            16,
            16,
            Format::new(Pixel::Gray8),
            &slots[i],
        )
    });
    let job = Job {
        id: 515,
        input: Input::new(32, 16),
        outputs: &outputs,
    };
    c.submit(&s, job).unwrap();
    for seed in [12, 61] {
        let pixels: [Sample; 512] =
            core::array::from_fn(|i| Sample::from_bytes([seed + (i % 32) as u8, 128, 128, 255]));
        s.with_device(|m, _| m.feed(32, 16, &pixels).unwrap());
    }
    let done = s.run(c.wait(&s)).unwrap();
    let completed = events::Layout::V11.decode(done.events).dma.count_ones();
    assert_eq!(completed, 5);
    let mut values = [0; 10];
    for (i, dst) in values.iter_mut().enumerate() {
        c.buffers()
            .read(Address::base(i as u8), core::slice::from_mut(dst))
            .unwrap();
    }
    assert_eq!(values, [12, 61, 14, 63, 16, 65, 18, 67, 20, 69]);
    s.run(c.stop(&s)).unwrap();
    println!(
        "MCSC frame {} produced {} batches across {completed} ports with luma {values:?}",
        done.id, done.count
    );
}
