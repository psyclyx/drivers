//! `probe` audits over bring-up and I/O, and the transport's surprise
//! removal: the connection lost at every stream call of bring-up.
//!
//! * Fences and syncs: NVMe/TCP touches no register and no DMA memory, so
//!   `probe::audit::fences` and `probe::audit::sync` over the trace of a
//!   bring-up and a write/read must find nothing, and the trace must hold
//!   no register access at all (the driver has no `regs!` map; its
//!   "registers" are properties carried in commands).
//! * Removal: every stream of the run is wrapped in one
//!   `nvme_tcp_model::Cut` that closes the connection after `k` stream
//!   calls, for every `k` up to the call count of a clean run (connect,
//!   enable, identify, queue count, I/O queue Connect, one write and one
//!   read). Every run must end in `Error::Gone` (or `Ok` when the cut
//!   came after the last call), within bounded virtual time, without a
//!   panic.

#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use hw::time::us;
use nvme_spec::nvm::ReadWrite;
use nvme_tcp::Data;
use nvme_tcp::ctrl::Controller;
use nvme_tcp::queue::Queue;
use nvme_tcp_model::{Cut, ModelConfig, Target};
use probe::audit;
use sim::{DMA_BASE, Sim};

#[test]
fn bring_up_and_io_touch_no_registers_or_dma() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut q = io_queue(&sim, &ctrl, 1);
    let mut p = Bufs::default();
    let w = q
        .submit(
            ReadWrite::new(1, 0, 8).write().unwrap(),
            Data::ToController(4096),
        )
        .unwrap();
    p.out.insert(w, pattern(1, 4096));
    drive(&sim, &mut q, &mut p, 1).unwrap();
    sim.run(ctrl.shutdown(&sim)).unwrap();
    let t = sim.records();
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    assert_eq!(audit::sync(&t, &[]).count(), 0);
    assert!(
        sim.trace().is_empty(),
        "no register access: {:?}",
        sim.trace()
    );
}

/// Every bound a bring-up can wait on is far below this; a run that
/// outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

fn cut_after(k: u64) -> (Result<(), nvme_tcp::Error>, u64) {
    let m = ModelConfig {
        stutter: Some(4),
        io_chunk: 1000,
        ..ModelConfig::default()
    };
    let cfg = config_for(&m);
    let sim = Sim::new(Target::new(m), DMA_BASE);
    let cut = Cut::after(k);
    let r = sim.run_within(HANG, async {
        let mut ctrl: Controller<_, 32> = Controller::new(cut.stream(Target::connect(&sim)), cfg);
        ctrl.connect(&sim).await?;
        ctrl.enable(&sim).await?;
        let mut buf = vec![0u8; 4096];
        ctrl.identify_controller(&sim, &mut buf).await?;
        ctrl.set_io_queue_count(&sim, 1).await?;
        let mut q: Queue<_, 8> =
            Queue::new(cut.stream(Target::connect(&sim)), ctrl.io_queue_params(1)?);
        ctrl.connect_io_queue(&sim, &mut q).await?;
        let mut p = Bufs::default();
        let w = q.submit(
            ReadWrite::new(1, 0, 16).write().unwrap(),
            Data::ToController(8192),
        )?;
        p.out.insert(w, pattern(2, 8192));
        let r = q.submit(
            ReadWrite::new(1, 0, 16).read().unwrap(),
            Data::FromController(8192),
        )?;
        p.inn.insert(r, vec![0; 8192]);
        let mut done = 0;
        while done < 2 {
            match q.poll(&mut p)? {
                Some(_) => done += 1,
                None => sim.sleep(us(10)).await,
            }
        }
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("nvme-tcp: bring-up with the connection cut after {k} calls hung")
    });
    (r, cut.calls())
}

#[test]
fn connection_loss_during_bring_up_is_gone() {
    let (r, clean) = cut_after(u64::MAX);
    r.expect("clean bring-up");
    assert!(clean > 50, "bring-up made {clean} stream calls");
    for k in 0..clean {
        let (r, _) = cut_after(k);
        if let Err(e) = r {
            assert_eq!(
                e.kind(),
                Kind::Gone,
                "nvme-tcp: cut after {k} of {clean} calls: {e:?}"
            );
        }
    }
}
