//! RPM resource client over the GLINK/IPCC removal fixture.
use clock::Demand;
use qcom_rpm::Controller as Transport;
use qcom_rpm_model::{CONFIG as SERVICE, link};
use qcom_rpmcc::{Config, Controller};
#[test]
fn audit_and_removal() {
    link::sweep(&async |port, s| {
        let mut bytes = [0; 320];
        let mut endpoint =
            Transport::<1>::new(SERVICE, &mut bytes, &mut []).map_err(|e| e.kind())?;
        endpoint.start(s).map_err(|e| e.kind())?;
        let mut bus = endpoint.bus(port);
        let mut cc = Controller::new(Config::LINUX);
        cc.start(&mut bus, s).await.map_err(|e| e.kind())?;
        cc.set(&mut bus, s, 6, Demand::Rate(384_000_000))
            .await
            .map_err(|e| e.kind())?;
        cc.sync(&mut bus, s).await.map_err(|e| e.kind())?;
        cc.stop(&mut bus, s).await.map_err(|e| e.kind())?;
        endpoint.stop(s).map_err(|e| e.kind())
    });
}
