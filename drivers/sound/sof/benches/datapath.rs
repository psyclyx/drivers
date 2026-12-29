//! IPC fast-path cost: the channel's sync primitives against a plain
//! `ArrayMmio` (no `Hal`: neither waits nor fences), the pure codecs
//! (IPC4 header, BDL plan, `FW_CONFIG` tuples, image parse), and, for
//! scale, a whole IPC4 exchange against the model in halos-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::{ArrayMmio, Mmio, NopHal, Window};
use sof::ipc::{Channel, Mailbox};
use sof::quirks::{IPC_BUSY, IpcLayout, IpcType};
use sof::wire::bdl::cl_plan;
use sof::wire::image::{Image, ImageKind};
use sof::wire::ipc4::{FwConfig, Header};
use sof::{Controller, Request};
use sof_model::{DSP_BAR, ModelConfig, SofModel, firmware_file, payload};

/// What a reader inspects with `cargo asm`: ringing the host doorbell
/// for an IPC4 message without payload (a busy check, two stores).
#[inline(never)]
pub fn probe_submit(ch: &mut Channel, regs: &ArrayMmio<256>, h: Header) -> bool {
    let r = ch.submit(
        regs,
        Request::Ipc4 {
            header: h,
            payload: &[],
        },
        0,
    );
    ch.abandon();
    r.unwrap_or(false)
}

/// An idle poll: one read of the ack register, one of the firmware's.
#[inline(never)]
pub fn probe_poll_idle(ch: &mut Channel, regs: &ArrayMmio<256>, buf: &mut [u8]) -> bool {
    matches!(ch.poll(regs, buf), Ok(None))
}

fn channel() -> Channel {
    let mut ch = Channel::new(IpcLayout::Cavs18, IpcType::Ipc4, 0x300);
    ch.host_box = Mailbox {
        offset: 0x200,
        size: 0x100,
    };
    ch.dsp_box = Mailbox {
        offset: 0x300,
        size: 0x100,
    };
    ch
}

fn bench(c: &mut Criterion) {
    let regs = ArrayMmio::<256>::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let mut ch = channel();
    let h = Header::set_d0ix(4);
    g.bench_function("submit_ipc4", |b| {
        b.iter(|| {
            regs.write32(IpcLayout::Cavs18.req().offset, 0);
            black_box(probe_submit(&mut ch, &regs, black_box(h)))
        });
    });
    let mut buf = [0u8; 64];
    g.bench_function("poll_idle", |b| {
        b.iter(|| black_box(probe_poll_idle(&mut ch, &regs, &mut buf)));
    });
    g.bench_function("poll_notification", |b| {
        let n = Header::notification(5, 0);
        b.iter(|| {
            regs.write32(IpcLayout::Cavs18.target().offset, IPC_BUSY | n.primary);
            black_box(ch.poll(&regs, &mut buf).ok())
        });
    });
    g.bench_function("header_answers", |b| {
        b.iter(|| {
            let r = black_box(Header::fw_config(4096)).reply(0, 16);
            black_box(r.answers(Header::fw_config(4096)))
        });
    });
    g.bench_function("cl_plan", |b| {
        b.iter(|| black_box(cl_plan(black_box(0x1000_0000), black_box(0x3_0000))));
    });
    let mut tuples = Vec::new();
    for (ty, v) in [
        (0u32, 0x0001_0002_0003_0004u64),
        (6, 4096),
        (7, 4096),
        (17, 4),
    ] {
        tuples.extend_from_slice(&ty.to_le_bytes());
        tuples.extend_from_slice(&8u32.to_le_bytes());
        tuples.extend_from_slice(&v.to_le_bytes());
    }
    g.bench_function("fw_config_parse", |b| {
        b.iter(|| black_box(FwConfig::parse(black_box(&tuples))));
    });
    let cfg = ModelConfig::mtl();
    let file = firmware_file(&cfg, &payload(0x1_0000));
    g.bench_function("ipc4_image_parse", |b| {
        b.iter(|| black_box(Image::parse(black_box(&file), ImageKind::Ipc4, 0x2000).is_ok()));
    });
    // The boot's memory half: payload copy, BDL, the fence (HostDma, NopHal).
    let hal = NopHal::new();
    let mk = |n| hw::dma::HostDma::new(vec![0u8; n], hw::BusAddr(0x1000_0000));
    let mut cl = sof::CodeLoader::new(mk(4096), mk(0x1_0000)).unwrap();
    let pl = payload(0x1_0000);
    g.bench_function("code_loader_prepare_64k", |b| {
        b.iter(|| {
            cl.load(black_box(&pl)).unwrap();
            let p = cl.write_bdl().unwrap();
            hw::Barrier::fence(&hal, hw::Fence::DmaWrite);
            black_box(p)
        });
    });
    g.finish();

    // For scale: one IPC4 exchange (doorbell, reply) against the model.
    let pci = sof_model::pci_config(&cfg);
    let sim = sim::Sim::new(SofModel::new(cfg.clone()), sim::DMA_BASE);
    let config = sof::Config::for_pci(hw::PciKey::read_from(&pci)).unwrap();
    let mut ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), DSP_BAR),
        config,
    );
    let img = Image::parse(&file, ImageKind::Ipc4, ctrl.chip().man4_fw_hdr_offset).unwrap();
    let mut l = sof::CodeLoader::new(sim.alloc(4096, 128), sim.alloc(0x2_0000, 4096)).unwrap();
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    c.bench_function("sim/ipc4_exchange", |b| {
        b.iter(|| {
            sim.run(ctrl.ipc(
                &sim,
                Request::Ipc4 {
                    header: Header::set_d0ix(4),
                    payload: &[],
                },
                &mut [],
                &mut sof::ignore_inbound,
            ))
            .unwrap()
        });
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
