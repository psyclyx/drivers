//! Authenticate a repeater and handle its request to start again.
use dp_aux_model::{Model, ModelConfig};
use qcom_hdcp::{Action, Config, Controller, Scratch, capable};
use qcom_hdcp_model::{Sink, Trusted};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let sim = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut app = Trusted {
        repeater: true,
        ..Trusted::default()
    };
    let mut aux = Model::new(Sink::new(true), ModelConfig::default());
    let mut scratch = Scratch::EMPTY;
    let mut hdcp = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
    sim.run(async {
        assert!(capable(&mut aux, &sim).await?);
        assert!(hdcp.provisioned(&sim).await?);
        hdcp.start(&sim).await?;
        let session = hdcp.authenticate(&sim, &mut aux).await?;
        println!("{} devices", session.topology.unwrap().count());
        aux.receiver.extra = 8;
        assert_eq!(hdcp.check(&sim, &mut aux).await?, Action::Revoked(8));
        hdcp.start(&sim).await?;
        hdcp.authenticate(&sim, &mut aux).await?;
        hdcp.stop(&sim).await
    })
    .unwrap();
    assert!(app.released() && app.errors.is_empty());
}
