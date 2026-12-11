//! The driver, the model and the simulator compiled to WebAssembly: bring
//! an SMMUv3 up the way Linux does, attach a StreamID to a stage-1 domain,
//! let a "device" read and write through it, provoke a translation fault
//! and decode it from the event queue, then unmap, invalidate and detach.
//!
//! ```text
//! cargo build -p pure-smmu-v3-model --example smmu_v3_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/smmu_v3_wasm_demo.wasm
//! ```

use hw::DmaBuffer;
use sim::Sim;
use smmu_v3::wire::ste::S1Dss;
use smmu_v3::{
    CdTable, CmdQueue, Config, Controller, Domain, DomainConfig, EventQueue, Firmware, Perms, Ste,
    StreamTable,
};
use smmu_v3_model::{ModelConfig, SmmuModel};

const SID: u32 = 0x18;
const IOVA: u64 = 0x1_0000_0000;

fn main() {
    let sim = Sim::new(SmmuModel::new(ModelConfig::default()), sim::DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config::for_firmware(&Firmware {
        coherent: true,
        ..Firmware::default()
    });
    let mut smmu = Controller::new(sim.mmio(), cfg).expect("attach");
    let caps = *smmu.caps();
    println!(
        "SMMUv3: {} StreamID bits, oas {}, features {:?}",
        caps.sid_bits, caps.oas, caps.features
    );

    let mut cmdq =
        CmdQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps, cfg.timeouts.sync).unwrap();
    let mut evtq = EventQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps).unwrap();
    let mut st: StreamTable<_, 1> =
        StreamTable::two_level(sim.alloc(2048, 2048), &caps, caps.sid_bits).unwrap();
    st.add_l2(
        &sim,
        0,
        sim.alloc(16384, 16384),
        &Ste::bypass(&caps.stream_opts()),
    )
    .unwrap();
    sim.run(smmu.enable(&sim, &mut cmdq, &mut evtq, &st))
        .expect("enable");
    println!("enabled: state {:?}", smmu.state());

    let mut dom: Domain<_, 8> =
        Domain::new(sim.alloc(4096, 4096), DomainConfig::s1(&caps, 1).unwrap()).unwrap();
    for _ in 1..8 {
        assert!(dom.give(sim.alloc(4096, 4096)).is_ok());
    }
    let mut cdt = CdTable::new(sim.alloc(64, 64), 0).unwrap();
    sim.run(cdt.write_cd(&sim, &mut cmdq, &[SID], 0, &dom.cd()))
        .unwrap();
    let ste = Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts());
    sim.run(st.write_ste(&sim, &mut cmdq, SID, &ste)).unwrap();

    let mut buf = sim.alloc(4096, 4096);
    buf.write_bytes(0, b"hello from physical memory");
    buf.sync_for_device(0, 26);
    dom.map(
        &sim,
        IOVA,
        buf.bus_addr().0,
        4096,
        Perms::READ | Perms::WRITE,
    )
    .unwrap();
    let mut got = vec![0u8; 26];
    sim.with_device(|m, cx| m.dma(cx, SID, IOVA, &mut got, false))
        .expect("translated read");
    println!(
        "device read at IOVA {IOVA:#x} -> PA {:#x}: {:?}",
        buf.bus_addr().0,
        String::from_utf8_lossy(&got)
    );

    let mut probe = [0u8; 4];
    let r = sim.with_device(|m, cx| m.dma(cx, SID, IOVA + 0x10_0000, &mut probe, true));
    println!("device write at an unmapped IOVA: {r:?}");
    while let Some(e) = evtq.pop(&sim).unwrap() {
        println!("  {e}");
    }

    let f = dom.unmap(IOVA, 4096).unwrap();
    sim.run(cmdq.invalidate(&sim, &f.request)).unwrap();
    dom.flushed(f);
    let r = sim.with_device(|m, cx| m.dma(cx, SID, IOVA, &mut got, false));
    println!("after unmap + TLBI the same read: {r:?}");
    sim.run(st.write_ste(&sim, &mut cmdq, SID, &Ste::bypass(&caps.stream_opts())))
        .unwrap();
    sim.run(smmu.disable(&sim)).unwrap();
    println!("detached and disabled: state {:?}", smmu.state());
}
