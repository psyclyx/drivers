//! An application, a sink and a clock.
#![allow(dead_code, unreachable_pub)]
use dp_aux_model::{Model, ModelConfig};
use qcom_hdcp::{Config, Controller, Result, Scratch, Session};
use qcom_hdcp_model::{Sink, Trusted};
use sim::{DMA_BASE, FlatRegs, Sim};
pub type S = Sim<FlatRegs>;
pub type Wire = Model<Sink>;

pub fn world() -> S {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub fn wire(repeater: bool) -> Wire {
    Model::new(Sink::new(repeater), ModelConfig::default())
}
pub fn trusted(repeater: bool) -> Trusted {
    Trusted {
        repeater,
        ..Trusted::default()
    }
}
/// Start and authenticate once, then stop.
pub fn once(s: &S, app: &mut Trusted, a: &mut Wire) -> Result<Session> {
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(app, &mut scratch, Config::LINUX).unwrap();
    s.run(async {
        c.start(s).await?;
        let r = c.authenticate(s, a).await;
        assert_eq!(c.session(), r.ok());
        c.stop(s).await?;
        assert!(c.released());
        r
    })
}
