//! Test-only firmware service fixtures.
#![allow(dead_code, unreachable_pub)]
use hw::{Bound, time::us};
use qcom_icnss::{
    Boot, Config, Controller, Msa, Permissions, Plan, Rail, Resource, Result, Timeouts, Vote,
};
use qcom_icnss_model::{Model, ModelConfig, Platform, WLAN};
use qmi::wlfw::{self, Configuration, Direction, Mode, Pipe, ServicePipe, Shadow};
use sim::{DMA_BASE, FlatRegs, Sim};

pub type S = Sim<FlatRegs>;
pub const MSA: Msa = Msa {
    base: 0x1_4000_0000,
    size: 0x1_0000,
    permissions: Permissions::Assign(4096),
};
pub const CONFIG: Configuration<'static> = Configuration {
    version: Some(b"test"),
    engines: &[Pipe {
        number: 0,
        direction: Direction::Out,
        entries: 16,
        max_bytes: 2048,
        flags: 0,
    }],
    routes: &[ServicePipe {
        service: 1,
        direction: Direction::Out,
        pipe: 0,
    }],
    shadow: Some(&[Shadow {
        engine: 0,
        offset: 0x3c,
    }]),
    shadow_v2: None,
    read_indices: None,
    msi: None,
};
pub fn fast() -> Timeouts {
    let bound = Bound::new(us(40), us(2));
    Timeouts {
        send: bound,
        reply: bound,
        mode: bound,
        firmware: bound,
        dms: bound,
        assignment: us(6),
    }
}
pub fn plan() -> Plan {
    let mut plan = Plan {
        reference: Some(0),
        sequencer: true,
        ..Plan::EXTERNAL
    };
    plan.rails[Rail::CxMx as usize] = Some(Vote {
        voltage: Some((700_000, 820_000)),
        load: 4000,
        settle: us(4),
        unvote: true,
    });
    plan.rails[Rail::Rfa as usize] = Some(Vote::SWITCH);
    plan
}
pub fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::icnss(MSA, plan())
    }
}
pub fn world_with(cfg: ModelConfig) -> (S, Model, Platform) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Model::new(cfg),
        Platform::default(),
    )
}
pub fn world() -> (S, Model, Platform) {
    world_with(ModelConfig::default())
}
pub struct Work {
    tx: [u8; wlfw::MAX_MESSAGE],
    rx: [u8; wlfw::MAX_MESSAGE],
}
impl Work {
    pub fn new() -> Self {
        Self {
            tx: [0; wlfw::MAX_MESSAGE],
            rx: [0; wlfw::MAX_MESSAGE],
        }
    }
    pub fn controller(&mut self, cfg: &Config) -> Controller<'_, 4> {
        Controller::new(&mut self.tx, &mut self.rx, *cfg).unwrap()
    }
}
pub async fn ready(
    c: &mut Controller<'_, 4>,
    s: &S,
    m: &mut Model,
    p: &mut Platform,
) -> Result<()> {
    let mut action = async |r, on| p.change(r, on);
    c.start(m, s, WLAN, &mut action).await?;
    assert_eq!(c.wait_ready(m, s, &mut action).await?, Boot::Ready);
    Ok(())
}
pub async fn bring_up(
    c: &mut Controller<'_, 4>,
    s: &S,
    m: &mut Model,
    p: &mut Platform,
) -> Result<()> {
    ready(c, s, m, p).await?;
    c.enable(
        m,
        s,
        &mut async |r, on| p.change(r, on),
        &CONFIG,
        Mode::Mission,
    )
    .await
}
pub fn cancel(fut: impl Future) {
    let mut fut = core::pin::pin!(fut);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    assert!(fut.as_mut().poll(&mut cx).is_pending());
}
pub fn accept(_: Resource, _: bool) -> core::future::Ready<bool> {
    core::future::ready(true)
}
