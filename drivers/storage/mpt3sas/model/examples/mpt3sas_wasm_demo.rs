//! The whole stack with no operating system underneath: `halos-mpt3sas`
//! driving the MPI 2.5 IOC model through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively).
//!
//!     cargo build -p halos-mpt3sas-model --example mpt3sas_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mpt3sas_wasm_demo.wasm

use core::time::Duration;

use hw::{DmaBuffer, PciId, PciKey, Segment};
use mpt3sas::ctrl::{Config, Controller};
use mpt3sas::io::{Completion, MessageUnit, Request};
use mpt3sas::queue::Choice;
use mpt3sas::quirks::{VENDOR_LSI, id};
use mpt3sas::wire::event::DeviceChange;
use mpt3sas_model::{ModelConfig, Mpt3sasModel};
use scsi::{Command, Inquiry, ReadCapacity10};
use sim::{DMA_BASE, Sim};

#[allow(clippy::many_single_char_names)] // sim, f, d, b, c, w, r: a demo's scratch names
fn main() {
    let sim = Sim::new(Mpt3sasModel::new(ModelConfig::default()), DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config::for_pci(PciKey::new(PciId::new(VENDOR_LSI, id::SAS3008))).expect("binds");
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    sim.run(ctrl.make_ready(&sim)).expect("ready");
    let f = sim.run(ctrl.ioc_facts(&sim)).expect("facts");
    println!(
        "IOC READY after {:?}: MPI {:#06x}, {} request credits, {}-byte frames",
        sim.now().since(sim::Instant::ZERO),
        f.msg_version,
        f.request_credit,
        f.request_bytes()
    );
    let geo = ctrl
        .geometry(Choice {
            slots: 32,
            msix_vectors: 0,
            chains: 4,
        })
        .expect("geometry");
    let mut mu = MessageUnit::new(
        ctrl.mmio_handle(),
        sim.alloc(geo.requests_bytes(), 64),
        sim.alloc(geo.replies_bytes(), 64),
        &geo,
    )
    .expect("message unit");
    sim.run(ctrl.init(&sim, &mut mu, 1_765_000_000_000))
        .expect("IOC init");
    let mut events = Vec::new();
    sim.run(ctrl.event_notification(&sim, &mut mu, |c| events.push(c)))
        .expect("events");
    sim.run(ctrl.port_enable(&sim, &mut mu, |c| events.push(c)))
        .expect("port enable");
    let mut page = sim.alloc(4096, 4096);
    let mut handles = Vec::new();
    for c in &events {
        if let Completion::Event(e) = c
            && let Some(t) = e.topology()
        {
            for ch in t.changes() {
                if let DeviceChange::Added { handle, phy } = ch {
                    let d = sim
                        .run(ctrl.sas_device_page0(&sim, &mut mu, handle, &mut page, |_| {}))
                        .expect("device page");
                    println!(
                        "phy {phy}: handle {handle:#06x}, SAS address {:#018x}",
                        d.sas_address
                    );
                    handles.push(handle);
                }
            }
        }
    }
    let handle = handles[0];

    let mut io = |cmd: Command, data: &sim::SimDma<Mpt3sasModel>, len: u32| {
        let seg = [Segment::new(data.bus_addr(), len)];
        let smid = mu
            .submit(
                &sim,
                &Request {
                    dev_handle: handle,
                    lun: 0,
                    command: cmd,
                    data: &seg,
                    queue: 0,
                },
            )
            .expect("submit");
        sim.advance(Duration::from_millis(1));
        let c = mu.completions(&sim, 0).next().expect("completion");
        let Completion::Scsi(c) = c else {
            panic!("{c:?}")
        };
        assert_eq!(c.smid, smid);
        assert!(c.outcome.is_good(), "{c:?}");
    };
    let d = sim.alloc(4096, 4096);
    io(Command::inquiry(36), &d, 36);
    d.sync_for_cpu(0, 36);
    let mut b = [0u8; 36];
    d.read_bytes(0, &mut b);
    let inq = Inquiry::parse(&b[..]).expect("inquiry");
    println!(
        "disk: {} {}",
        String::from_utf8_lossy(&inq.vendor),
        String::from_utf8_lossy(&inq.product)
    );
    io(Command::read_capacity10(), &d, 8);
    d.sync_for_cpu(0, 8);
    let mut c = [0u8; 8];
    d.read_bytes(0, &mut c);
    let cap = ReadCapacity10::parse(&c[..]).expect("capacity");
    println!(
        "disk: {} blocks of {}",
        u64::from(cap.last_lba) + 1,
        cap.block_len
    );

    let mut w = sim.alloc(4096, 4096);
    let pattern: Vec<u8> = (0..4096u32).map(|i| (i * 13) as u8).collect();
    w.write_bytes(0, &pattern);
    w.sync_for_device(0, 4096);
    io(Command::write10(100, 8, false, 512), &w, 4096);
    let r = sim.alloc(4096, 4096);
    io(Command::read10(100, 8, false, 512), &r, 4096);
    r.sync_for_cpu(0, 4096);
    let mut back = vec![0u8; 4096];
    r.read_bytes(0, &mut back);
    assert_eq!(back, pattern);
    println!("wrote and read back 8 blocks at LBA 100: ok");
}
