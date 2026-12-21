//! Integration fixture for RPM clients on a GLINK message RAM edge.
//! Each run opens a real channel through IPCC and checks removal.
use crate::Firmware;
use hw::{Bound, Kind, Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_glink::{Channel, Config, Controller, Name, Port, Rpm, Slot, Timeouts};
use qcom_glink_model::{Model, RPM_BASE, shared::ROUTE};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use sim::{DMA_BASE, Sim, SimMmio};
type Mmio<'a, 'b> = &'a Faulty<SimMmio<Model>, &'b Removal>;
/// Packet interface with removal on the doorbell and RAM apertures.
pub type Link<'s, 'a, 'm, 'p> =
    Port<'s, 'a, Mmio<'m, 'p>, Rpm<Window<Mmio<'m, 'p>>>, Sim<Model>, 8>;
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
/// Run one client scenario on the RPM message RAM edge. The caller
/// can examine the simulator trace or choose one removal boundary.
/// Both apertures share `plan`. The closure receives a connected port
/// and must finish all operations before returning. The complete
/// exchange has a one-second virtual deadline.
///
/// # Panics
///
/// Panics if the scenario fails to complete inside the virtual deadline.
pub fn run<F>(plan: &Removal, exercise: &F) -> (Sim<Model>, Result<(), Kind>)
where
    F: AsyncFn(&mut Link<'_, '_, '_, '_>, &Sim<Model>) -> Result<(), Kind>,
{
    boots(plan, 1, exercise)
}

/// As [`run`], with fresh RPM firmware and message RAM on each boot.
/// The AP retains its IPCC and GLINK controllers and the callback can
/// keep a service client across leases.
///
/// # Panics
///
/// Panics on zero boots or if the scenario exceeds one virtual second.
pub fn boots(
    plan: &Removal,
    count: usize,
    mut exercise: impl AsyncFnMut(&mut Link<'_, '_, '_, '_>, &Sim<Model>) -> Result<(), Kind>,
) -> (Sim<Model>, Result<(), Kind>) {
    assert!(count > 0);
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut ipcc = Ipcc::new(&m, Protocol::MPROC).map_err(kind)?;
            ipcc.start(&s).map_err(kind)?;
            ipcc.enable(ROUTE, true).map_err(kind)?;
            let mut payload = [0; 128];
            let mut slots = [Slot::new(&mut payload)];
            let mut staging = [0; 256];
            let mut channels =
                [
                    Channel::new(Name::new(qcom_rpm::CHANNEL).map_err(kind)?, &mut slots)
                        .map_err(kind)?
                        .with_staging(&mut staging),
                ];
            let bound = Bound::new(ms(25), ms(1));
            let cfg = Config {
                fifo: 512,
                fragment: 64,
                reuse: false,
                timeouts: Timeouts {
                    open: bound,
                    send: bound,
                },
            };
            let mut glink =
                Controller::new(ipcc.doorbell(ROUTE).map_err(kind)?, cfg, &mut channels)
                    .map_err(kind)?;
            for i in 0..count {
                if i != 0 {
                    glink.after_reset(&s);
                }
                let len = s.with_device(|d, _| {
                    if i != 0 {
                        d.peer = qcom_glink_model::Peer::new(d.config());
                    }
                    let mut fw = Firmware::default();
                    d.peer.respond_with(move |_, bytes| fw.respond(bytes));
                    d.bind_rpm(512)
                });
                let mut ram = Rpm::new(Window::new(&m, RPM_BASE), len).map_err(kind)?;
                glink.start_rpm(&s, &mut ram).map_err(kind)?;
                glink.connect(&s, &mut ram, 0).await.map_err(kind)?;
                exercise(&mut glink.port(&s, &mut ram, 0).map_err(kind)?, &s).await?;
                if i + 1 == count {
                    glink.close(&s, &mut ram, 0).await.map_err(kind)?;
                }
            }
            glink.stop(&s).map_err(kind)?;
            ipcc.stop(&s).map_err(kind)
        })
        .expect("RPM client stalled");
    (s, r)
}
/// Run normal traffic, audit it and replay with removal at every boundary.
pub fn sweep(exercise: &impl AsyncFn(&mut Link<'_, '_, '_, '_>, &Sim<Model>) -> Result<(), Kind>) {
    let full = Removal::after(u64::MAX);
    let (s, ok) = run(&full, exercise);
    ok.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
    let n = full.accesses();
    assert!(n > 2);
    println!("{n} accesses");
    for i in 0..=n {
        let plan = Removal::after(i);
        match run(&plan, exercise).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}
