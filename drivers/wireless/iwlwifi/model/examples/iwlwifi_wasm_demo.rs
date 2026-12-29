//! The whole stack with no operating system underneath: `halos-iwlwifi`
//! bringing up the model of an AX210 in `halos-sim` from a synthetic
//! firmware file (context info v2, IML, alive), echoing a host command,
//! allocating a TX queue, sending a frame the firmware echoes back, then
//! making the firmware assert and decoding its error tables, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-iwlwifi-model --example iwlwifi_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/iwlwifi_wasm_demo.wasm

use hw::{DmaBuffer, Instant, PciKey, Segment};
use iwlwifi::UcodeType;
use iwlwifi::ctrl::{Config, Controller, Inbound};
use iwlwifi::queue::cmdq::CmdQueue;
use iwlwifi::queue::rxq::RxQueue;
use iwlwifi::queue::txq::{TX_SLOT, TxQueue};
use iwlwifi::wire::cmd::{CmdId, op};
use iwlwifi_model::{Fault, IwlModel, ModelConfig, pci_config, synthetic_firmware};
use sim::{DMA_BASE, Sim, SimDma};

type D = SimDma<IwlModel>;

#[allow(clippy::many_single_char_names)]
fn main() {
    let fw = synthetic_firmware(true);
    let m = ModelConfig::ax210().expecting(&fw);
    let pci = pci_config(&m);
    let cfg = Config {
        rx_queue_size: 64,
        ..Config::for_pci(PciKey::read_from(&pci)).expect("an iwlwifi id")
    };
    println!("{} ({} family)", cfg.mac.name, cfg.mac.family);
    let sim = Sim::new(IwlModel::new(m), DMA_BASE);
    let w = cfg.mac.cmd_queue_size();
    let fmt = cfg.mac.info().rx;
    let tfd = cfg.mac.info().tfd;
    let cmdq = CmdQueue::new(
        tfd,
        sim.alloc(
            CmdQueue::<D>::tfd_bytes(tfd, w, cfg.mac.base.max_tfd_queue_size),
            4096,
        ),
        sim.alloc(CmdQueue::<D>::cmd_bytes(w), 4096),
        w,
        cfg.mac.base.max_tfd_queue_size,
        0,
    )
    .expect("command queue");
    let rxq = RxQueue::new(
        sim.alloc(RxQueue::<D>::rings_bytes(fmt, 64), 4096),
        sim.alloc(RxQueue::<D>::pool_bytes(63, cfg.rb_size), 4096),
        fmt,
        0,
        64,
        63,
        cfg.rb_size,
    )
    .expect("rx queue");
    let mut ctrl = Controller::new(
        sim.mmio(),
        cmdq,
        rxq,
        sim.alloc(iwlwifi::ctrl::BOOT_BYTES, 4096),
        cfg,
    )
    .expect("attach");
    ctrl.init_pci(&pci);
    sim.run(ctrl.start_hw(&sim)).expect("start_hw");
    let file = ctrl.parse_firmware(&fw.file).expect("firmware");
    println!(
        "firmware {} build {}, image {:?} sections, {} bytes of DMA",
        file.version(),
        file.build,
        file.image(UcodeType::Regular).counts(),
        ctrl.fw_dram_bytes(&file, UcodeType::Regular).unwrap()
    );
    let mut dram = sim.alloc(64 * 1024, 4096);
    let alive = sim
        .run(ctrl.start_fw(&sim, &file, UcodeType::Regular, &mut dram, |_| {}))
        .expect("alive");
    println!(
        "alive: status {:#06x}, LMAC error log at {:#x}, UMAC at {:#x}",
        alive.status, alive.lmac.error_event_table, alive.umac.error_info
    );

    let mut resp = [0u8; 16];
    let r = sim
        .run(ctrl.send_cmd(
            &sim,
            CmdId::legacy(op::ECHO_CMD),
            b"hello, firmware!",
            &mut resp,
            |_| {},
        ))
        .expect("echo");
    println!("echo: {:?}", core::str::from_utf8(&resp[..r.len]).unwrap());

    let mut q: TxQueue<_, D> = TxQueue::new(
        ctrl.mmio_handle(),
        sim.alloc(64 * 256, 4096),
        sim.alloc(64 * TX_SLOT, 4096),
        sim.alloc(
            TxQueue::<sim::SimMmio<IwlModel>, D>::bc_bytes(cfg.mac),
            4096,
        ),
        64,
        cfg.mac,
    )
    .expect("tx queue");
    let qid = sim
        .run(ctrl.alloc_txq(&sim, &mut q, 1, 0, 3, |_| {}))
        .expect("queue allocated");
    let mut frame = sim.alloc(64, 64);
    frame.write_bytes(
        0,
        b"an opaque 802.11 payload, as far as the transport knows",
    );
    frame.sync_for_device(0, 64);
    q.transmit(&sim, &[0u8; 40], 64, &[Segment::new(frame.bus_addr(), 64)])
        .expect("transmit");
    ctrl.poll(&sim, |ib| {
        if let Inbound::Notification(p) = ib {
            let mut b = vec![0u8; p.payload_len()];
            p.copy_payload(&mut b);
            match p.hdr.opcode {
                op::TX_CMD => {
                    let ssn = u16::from_le_bytes([b[44], b[45]]) & 0xfff;
                    println!(
                        "queue {qid}: TX response, ssn {ssn}, reclaimed {:?}",
                        q.reclaim(&sim, ssn)
                    );
                }
                op::REPLY_RX_MPDU_CMD => println!("rx echo: {} bytes", b.len()),
                o => println!("notification {o:#x}"),
            }
        }
    })
    .expect("poll");

    let irq = ctrl.irq_handle();
    sim.with_device(|d, cx| {
        d.inject(
            cx,
            Fault::Assert {
                lmac: 0x35,
                umac: 0x2000_0071,
            },
        );
    });
    let a = ctrl.on_irq(&sim, irq.take_irq());
    println!("interrupt: {:?}", a.fw_error);
    let dump = sim.run(ctrl.read_error_dump(&sim)).expect("dump");
    println!("error log: {dump} ({:?})", dump.kind());
    println!("next step: {:?}", ctrl.escalation(Instant::ZERO, false));
}
