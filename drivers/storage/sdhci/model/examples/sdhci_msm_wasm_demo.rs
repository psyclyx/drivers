//! SDCC v5, a switchable SD slot and an eMMC slot with CQHCI and ICE.
//! Both use simulated DMA and external resources.

use hw::{DmaBuffer, Window};
use qcom_ice as ice;
use sdhci::card::{
    erase::{Method, Progress},
    io, mmc,
    pm::{Mode, Resume},
    sd,
};
use sdhci::cqhci::{self, Layout, Queue, Request};
use sdhci::msm::{Config, LowSpeed, Pads};
use sdhci::wire::Direction;
use sdhci::{Controller, HostCaps, Segment};
use sdhci_model::CardConfig;
use sdhci_model::msm::{CQ, ICE, ModelConfig, MsmModel};
use sim::{DMA_BASE, Sim};

fn main() -> sdhci::Result<()> {
    let mut model = ModelConfig::default();
    model.host.card = Some(CardConfig::uhs(1024));
    let sim = Sim::new(MsmModel::new(model), DMA_BASE);
    let cfg = Config::v5(
        208_000_000,
        Pads::Switchable,
        HostCaps::BIT_DATA_4 | HostCaps::UHS,
    );
    let mut sd_host = Controller::new_msm(
        sim.mmio(),
        Some(sim.alloc(4096, 4096)),
        MsmModel::provider(&sim),
        cfg,
    )?;
    sd_host.set_card_status(true, false);
    sim.run(sd_host.add_host(&sim))?;
    let mut scratch = sim.alloc(512, 512);
    let mut card = sim.run(sd::attach(&mut sd_host, &sim, &mut scratch))?;
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    sim.run(io::read(&mut sd_host, &sim, &card, 0, 1, &seg))?;
    scratch.sync_for_cpu(0, 512);
    println!(
        "SD {:?}, {} Hz, tap {:?}",
        card.timing,
        sd_host.actual_clock(),
        sd_host.platform().phase()
    );
    sim.run(sd_host.gate_bus(&sim))?;
    assert!(!sd_host.platform().clock_ready());
    sim.run(sd_host.resume_bus(&sim))?;
    assert!(sd_host.platform().clock_ready());
    sd_host.request_retune();
    assert!(sim.run(sd_host.retune_if_needed(&sim, &mut card, &mut scratch))?);
    sim.run(sd_host.set_rate(
        &sim,
        &mut card,
        &mut scratch,
        65_000_000,
        LowSpeed::HighSpeed,
    ))?;
    sim.run(sd_host.suspend_card(&sim, &mut card, &mut scratch, Mode::Cycle))?;
    assert_eq!(
        sim.run(sd_host.resume_card(&sim, &mut card, &mut scratch))?,
        Resume::Identified
    );
    sim.run(sd_host.suspend_card(&sim, &mut card, &mut scratch, Mode::Shutdown))?;
    sim.run(sd_host.remove_host(&sim))?;

    let mut model = ModelConfig {
        ice: Some(qcom_ice_model::ModelConfig::default()),
        ..ModelConfig::default()
    };
    model.host.card.as_mut().unwrap().mmc_rpmb_mult = 1;
    let sim = Sim::new(MsmModel::new(model), DMA_BASE);
    sim.with_device(|m, _| {
        m.host_mut()
            .card_mut()
            .unwrap()
            .rpmb_mut()
            .unwrap()
            .set_provider(rpmb_model::fixture_tag);
    });
    let caps = HostCaps::BIT_DATA_8
        | HostCaps::NONREMOVABLE
        | HostCaps::HW_RESET
        | HostCaps::DDR_1_8V
        | HostCaps::HS200_1_8V_SDR
        | HostCaps::HS400_1_8V
        | HostCaps::CQE;
    let mut host = Controller::new_msm(
        sim.mmio(),
        Some(sim.alloc(4096, 4096)),
        MsmModel::provider(&sim),
        Config::v5(200_000_000, Pads::Fixed180, caps),
    )?;
    sim.run(host.add_host(&sim))?;
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(mmc::attach(&mut host, &sim, &mut scratch))?;
    let cfg = cqhci::Config::LINUX;
    let table = sim.alloc(
        Layout::new(host.info().dma64, true, cfg.per_tag).bytes(),
        1024,
    );
    let engine = ice::Engine::new(Window::new(sim.mmio(), ICE), ice::Config::LINUX);
    let mut q = Queue::new(
        host,
        card,
        Window::new(sim.mmio(), CQ),
        table,
        Some(engine),
        cfg,
    );
    sim.run(q.start(&sim))?;
    println!(
        "eMMC {:?}, {} tags, {} external keyslots",
        card.timing,
        q.depth(),
        q.profile().unwrap().slots()
    );

    let km = Sim::new(
        qcom_hwkm_model::Model::new(qcom_hwkm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let (mut master, mut keys) =
        qcom_hwkm_model::attach(&km, q.profile().unwrap(), qcom_hwkm::Config::HOLI);
    let install = qcom_ice::keys::Update::Install {
        slot: 3,
        data_unit: 4096,
        key: qcom_hwkm::Wrapped::parse(&[0; 68]).unwrap(),
    };
    km.run(keys.start(&mut master, &km)).unwrap();
    km.run(q.update_ice(&km, &mut keys, install))?;
    let mut src = sim.alloc(4096, 4096);
    src.write_bytes(0, &[0x5a; 4096]);
    src.sync_for_device(0, 4096);
    let dst = sim.alloc(4096, 4096);
    let src_seg = [Segment::new(src.bus_addr(), 4096)];
    let dst_seg = [Segment::new(dst.bus_addr(), 4096)];
    let crypto = Some(ice::Context {
        slot: 3,
        data_unit: 4096,
        dun: 1,
    });
    let mut write = Request::new(5, 8, 8, Direction::Write, &src_seg);
    write.crypto = crypto;
    q.issue(&sim, &write)?;
    q.flush(&sim)?;
    while q.active() != 0 {
        sim.run(q.wait(&sim))?;
    }
    let mut read = Request::new(1, 8, 8, Direction::Read, &dst_seg);
    read.crypto = crypto;
    q.issue(&sim, &read)?;
    assert_eq!(sim.run(q.wait(&sim))?.tags, 1 << 1);
    dst.sync_for_cpu(0, 4096);
    let mut data = [0; 4096];
    dst.read_bytes(0, &mut data);
    assert_eq!(data, [0x5a; 4096]);
    println!("CQHCI wrote, flushed and read eight sectors through the simulated inline engine");
    let low = sim.run(q.set_rate(&sim, &mut scratch, 50_000_000, LowSpeed::Ddr52))?;
    let mut progress = Progress::default();
    sim.run(q.erase(&sim, Method::Trim, 8, 8, &mut progress))?;
    assert_eq!(progress.completed, 8);
    let high = sim.run(q.set_rate(&sim, &mut scratch, 200_000_000, LowSpeed::Ddr52))?;
    println!(
        "CQHCI trimmed {} sectors at {low} Hz and returned to {high} Hz",
        progress.completed
    );
    let challenge = [rpmb::Frame::counter_request([0x09; 16])];
    let mut response = [rpmb::Frame::EMPTY];
    let plan = sim.run(q.route_rpmb(&sim, &mut scratch, &challenge, &mut response))?;
    let verified = plan
        .verify(&response, |f, t| rpmb_model::fixture_tag(f) == *t)
        .unwrap();
    println!("eMMC model RPMB counter {}", verified.counter.unwrap());
    km.run(q.update_ice(&km, &mut keys, ice::keys::Update::Evict(3)))?;
    km.run(keys.stop(&km)).unwrap();
    sim.run(q.suspend_card(&sim, &mut scratch, Mode::Sleep))?;
    assert_eq!(
        sim.run(q.resume_card(&sim, &mut scratch))?,
        Resume::Retained
    );
    sim.run(q.start(&sim))?;
    q.status(&sim)?;
    sim.run(q.wait(&sim))?;
    sim.run(q.suspend_card(&sim, &mut scratch, Mode::Shutdown))?;
    println!("eMMC resumed from retained sleep and completed power-off notification");
    let mut parts = q.into_parts().ok().unwrap();
    sim.run(parts.host.remove_host(&sim))
}
