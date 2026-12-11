//! The whole stack with no operating system underneath: `pure-tpm` driving
//! the TPM model through `pure-sim` over both register interfaces, built
//! for `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p pure-tpm-model --example tpm_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/tpm_wasm_demo.wasm

use pure_sim::{BusAddr, Instant, Sim};
use pure_tpm::crb::{Crb, CrbLayout, CrbRegion, StartMethod};
use pure_tpm::ctrl::Interface;
use pure_tpm::tis::Tis;
use pure_tpm::wire::cmd::pt;
use pure_tpm::{Alg, Config, Controller, Digest, StartupType, Timeouts};
use pure_tpm_model::{Fault, ModelConfig, TpmModel};

fn hex(b: &[u8]) -> String {
    use core::fmt::Write;
    b.iter().fold(String::new(), |mut s, x| {
        let _ = write!(s, "{x:02x}");
        s
    })
}

fn exercise<X: Interface>(sim: &Sim<TpmModel>, tpm: &mut Controller<X>) {
    let mut buf = vec![0u8; pure_tpm::BUFSIZE];
    sim.run(tpm.init(sim)).expect("init");
    sim.run(tpm.start(sim)).expect("start");
    sim.run(tpm.probe(sim, &mut buf)).expect("probe");
    let st = sim
        .run(tpm.auto_startup(sim, &mut buf))
        .expect("auto_startup");
    println!(
        "  {:?}: TPM 2.0 {}, started manually {}, {} commands, timeout C now {:?}",
        tpm.interface().kind(),
        tpm.is_tpm2(),
        st.started_manually,
        st.total_commands.unwrap_or(0),
        tpm.timeouts().timeout_c
    );
    let manufacturer = sim
        .run(tpm.get_tpm_pt(sim, &mut buf, pt::MANUFACTURER))
        .expect("manufacturer")
        .unwrap_or(0);
    println!(
        "  manufacturer {:?}",
        String::from_utf8_lossy(&manufacturer.to_be_bytes())
    );
    let banks = sim
        .run(tpm.get_pcr_allocation(sim, &mut buf))
        .expect("pcr allocation");
    for b in banks.as_slice() {
        println!("  bank {:#06x}: {} byte digests", b.alg.0, b.digest_size);
    }
    let mut rnd = [0u8; 32];
    let n = sim
        .run(tpm.get_random(sim, &mut buf, &mut rnd))
        .expect("random");
    println!("  {n} random bytes: {}", hex(&rnd));
    let digests = [
        Digest::new(Alg::SHA1, &[0xab; 20]),
        Digest::new(Alg::SHA256, &[0xcd; 32]),
    ];
    sim.run(tpm.pcr_extend(sim, &mut buf, 10, &digests))
        .expect("extend");
    let mut pcr = Digest::zero(Alg::SHA256);
    sim.run(tpm.pcr_read(sim, &mut buf, 10, &mut pcr))
        .expect("read");
    println!(
        "  PCR10 (SHA-256) after one extend: {}",
        hex(pcr.as_slice())
    );
    sim.run(tpm.shutdown(sim, &mut buf, StartupType::State))
        .expect("shutdown");
    sim.run(tpm.stop(sim)).expect("stop");
    println!("  done after {:?} virtual", sim.now().since(Instant::ZERO));
}

fn main() {
    println!("TIS / PTP FIFO:");
    let sim = Sim::new(TpmModel::new(ModelConfig::tis()), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let mut tpm = Controller::new(Tis::new(sim.mmio()), Config::linux()).expect("attach");
    exercise(&sim, &mut tpm);
    let info = tpm.interface().info();
    println!(
        "  TIS: {}, rev {}, {:?}, flags {:?}",
        info.did_vid,
        info.rid,
        info.intf_caps.interface_version(),
        tpm.interface().flags()
    );

    println!("CRB:");
    let cfg = ModelConfig {
        pre_started: false,
        ..ModelConfig::crb()
    };
    let sim = Sim::new(TpmModel::new(cfg), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let (pa, len) = sim.with_device(|m, _| (m.crb().config().region_pa, m.region_len()));
    let regs = sim.mmio();
    let layout = sim
        .run(CrbLayout::probe(
            &sim,
            &Timeouts::LINUX,
            &regs,
            CrbRegion::canonical(pa, len),
            StartMethod::CommandBuffer,
        ))
        .expect("layout");
    println!(
        "  layout: control {:#x}, cmd {:#x} ({} bytes), rsp {:#x}",
        layout.control, layout.cmd, layout.cmd_size, layout.rsp
    );
    let mut tpm = Controller::new(
        Crb::new(sim.mmio(), layout, StartMethod::CommandBuffer, false),
        Config::linux(),
    )
    .expect("attach");
    exercise(&sim, &mut tpm);

    // A fault: the TPM asks for a retry twice; Linux's back-off runs.
    let mut buf = vec![0u8; pure_tpm::BUFSIZE];
    sim.run(tpm.start(&sim)).expect("start");
    sim.run(tpm.startup(&sim, &mut buf, StartupType::Clear))
        .expect("startup after shutdown");
    sim.with_device(|m, _| m.inject(Fault::Retry(2)));
    let t0 = sim.now();
    let r = sim.run(tpm.get_tpm_pt(&sim, &mut buf, pt::TOTAL_COMMANDS));
    println!(
        "  after two TPM2_RC_RETRY answers: {:?} in {:?} (20 ms + 40 ms back-off)",
        r,
        sim.now().since(t0)
    );
    sim.with_device(|m, _| m.inject(Fault::NeverReady));
    let r = sim.run(tpm.get_tpm_pt(&sim, &mut buf, pt::TOTAL_COMMANDS));
    println!(
        "  cmdReady never acknowledged: {}",
        r.err().map_or("ok".into(), |e| e.to_string())
    );
}
