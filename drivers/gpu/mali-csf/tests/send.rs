//! The control futures are `Send`, and how large they are (`--nocapture`).

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::dma::HostDma;
use hw::testing::{PresetMmio, assert_send};
use hw::{BusAddr, NopHal};
use mali_csf::mmu::Space;
use mali_csf::sched::Groups;
use mali_csf::wire::image::Image;
use mali_csf::{Controller, Rails};
use probe::Record;

type Mem = HostDma<Vec<u8>>;

fn mem(pages: usize) -> Mem {
    HostDma::new(vec![0; pages * PAGE], BusAddr(0x8000_0000))
}
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}

/// The identification registers, as the model has them.
fn identity() -> Vec<(usize, u32)> {
    let mut w = world();
    w.c.identify(&w.sim).unwrap();
    let read = |r: &probe::Stamped| match &r.record {
        Record::Mmio(io) => Some((io.offset, io.value as u32)),
        _ => None,
    };
    w.sim.records().iter().filter_map(read).collect()
}

#[test]
fn futures_are_send() {
    let regs = identity();
    let hal = NopHal::new();
    let bytes = mali_csf_model::image::Builder::default().build();
    let image = Image::parse(&bytes).unwrap();
    let pages = image.footprint() as usize / PAGE;
    let mut c = Controller::<_, Mem, N, Q>::new(PresetMmio(&regs), mem(pages), mem(16), &config());
    let mut g = Groups::<Mem, Q, G>::new();
    println!("Controller {}", size_of_val(&c));
    println!("Groups of {G} {}", size_of_val(&g));
    c.identify(&hal).unwrap();
    let mut s: Space<Mem, 4> = c.new_space(mem(16)).map_err(|(e, _)| e).unwrap();
    println!("Space {}", size_of_val(&s));

    measure("start", c.start(&hal, &image));
    measure("reset", c.reset(&hal));
    measure("power_l2", c.power_l2(&hal));
    measure("boot", c.boot(&hal, &image));
    measure("init_global", c.init_global(&hal));
    measure("suspend", c.suspend(&hal, &mut g));
    measure("resume", c.resume(&hal, Rails::Lost));
    measure("recover", c.recover(&hal, &mut g, &image));
    measure("tick", c.tick(&hal, &mut g, |_, _| None));
    let once = core::iter::empty();
    measure("map", c.map(&hal, &mut s, DATA, once, RW));
    measure("unmap", c.unmap(&hal, &mut s, DATA, PAGE as u64));
    measure("release_space", c.release_space(&hal, &g, &mut s));
    let group = {
        let mut w = world().up();
        let i = w.client(mali_csf::sched::Class::Low);
        w.at(i).group
    };
    measure("attach", c.attach(&hal, &mut g, group, &mut s));
    measure("detach", c.detach(&hal, &mut g, group));
}
