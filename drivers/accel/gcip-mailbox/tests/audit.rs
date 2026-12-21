//! Whole-path memory ordering and hot removal on all hardware variants.
mod common;
use common::{alloc, bring_up, cfg, world, world_with};
use gcip::{
    extra::Additional,
    kci::{self, Request},
    uci, vii,
};
use gcip_mailbox::{
    Controller, Endpoint, Error, External, Peer, Port, Result,
    regs::{callisto::CALLISTO, rio::RIO},
};
use gcip_mailbox_model::{Model, ModelConfig};
use hw::{BusAddr, DmaBuffer, Mmio, Segment, time::us};
use probe::{Faulty, Removal, audit};
use sim::Sim;

async fn path<M: Mmio>(s: &Sim<Model>, m: M, config: ModelConfig) -> Result<()> {
    if config.external {
        let a = alloc(s, 4096);
        let b = alloc(s, 4096);
        let mut remote = External::new(
            m,
            Peer {
                command: Endpoint::new(Segment::new(a.bus_addr(), 4096), 48)?,
                response: Endpoint::new(Segment::new(b.bus_addr(), 4096), 24)?,
                priority: 4,
                automatic: true,
            },
        )?;
        remote.start(s)?;
        remote.errors()?;
        return remote.stop(s);
    }
    let port = config.port;
    let mut c = bring_up::<_, 2>(s, m, port)?;
    match port {
        Port::DspKci | Port::TpuKci => {
            c.issue(s, Request::Exchange(0))?;
            s.with_device(|dev, cx| {
                dev.reverse(
                    cx,
                    kci::Response {
                        sequence: kci::REVERSE + 4,
                        code: 3,
                        argument: 0,
                        value: 0,
                    },
                );
            });
            c.finish_control(s, |_| {}).await?;
            c.firmware_info(s)?;
            for req in [
                Request::Properties(&[8; 256]),
                Request::Usage(kci::Metrics::V2),
                Request::Shutdown,
            ] {
                c.control(s, req, |_| {}).await?;
            }
        }
        Port::Uci => {
            for i in 0..4 {
                let extra = Additional {
                    inputs: &[15, 33],
                    outputs: &[42],
                    runtime: &[7; 17],
                    ..Additional::default()
                };
                c.submit_uci(
                    s,
                    i,
                    uci::Command::wakelock(uci::Power::default()),
                    Some(extra),
                )?;
                c.wait(s).await?;
            }
        }
        Port::Vii => {
            for i in 0..4 {
                c.submit_vii(
                    s,
                    i,
                    vii::Command {
                        priority: 2,
                        ..vii::Command::default()
                    },
                )?;
                c.wait(s).await?;
            }
        }
        Port::Iif => {
            for id in 1..=4 {
                c.unblock(s, id)?;
                s.advance(us(25));
            }
        }
    }
    c.stop(s)
}
fn run(config: ModelConfig, k: u64) -> u64 {
    let s = if config.external {
        world_with(config)
    } else {
        world(config.port)
    };
    let plan = Removal::after(k);
    let result = s
        .run_within(us(2000), path(&s, Faulty::new(s.mmio(), &plan), config))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let map = if matches!(config.port, Port::DspKci | Port::Uci | Port::Iif) {
            CALLISTO
        } else {
            RIO
        };
        let t = s.records();
        assert_eq!(audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(s.with_device(|m, _| m.violation()), None);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k} in {config:?}"),
        }
    }
    plan.accesses()
}
fn profiles() -> impl Iterator<Item = ModelConfig> {
    [Port::DspKci, Port::Uci, Port::Iif, Port::TpuKci, Port::Vii]
        .into_iter()
        .map(ModelConfig::new)
        .chain([ModelConfig::external()])
}
#[test]
fn clean_paths() {
    for config in profiles() {
        assert!(run(config, u64::MAX) > 18);
    }
}
#[test]
fn surprise_removal() {
    for config in profiles() {
        let n = run(config, u64::MAX);
        eprintln!(
            "GCIP {:?} external={} sweep over {n} accesses",
            config.port, config.external
        );
        for k in 0..=n {
            run(config, k);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    let h = NopHal::new();
    let memory = HostDma::new([0; 8192], BusAddr(0x1000));
    let mut c = Controller::<_, _, 1>::new(ZeroMmio, memory, cfg(Port::DspKci)).unwrap();
    let sizes = [
        measured(c.control(&h, Request::Shutdown, |_| {})),
        measured(c.finish_control(&h, |_| {})),
        measured(c.wait(&h)),
    ];
    eprintln!("GCIP control, finish, wait sizes {sizes:?}");
    assert!(sizes.iter().all(|v| *v < 4096));
}
