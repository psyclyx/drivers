//! RPM resource client over the GLINK/IPCC removal fixture.
use qcom_rpm::Controller as Transport;
use qcom_rpm_model::{CONFIG as SERVICE, link};
use qcom_rpm_regulator::{Controller, Parameters, Request};
use qcom_rpm_regulator_model::SWITCHER;
#[test]
fn audit_and_removal() {
    link::sweep(&async |port, s| {
        let mut bytes = [0; 320];
        let mut endpoint =
            Transport::<1>::new(SERVICE, &mut bytes, &mut []).map_err(|e| e.kind())?;
        endpoint.start(s).map_err(|e| e.kind())?;
        let mut bus = endpoint.bus(port);
        let mut rail = Controller::<1>::new(SWITCHER);
        rail.start(&mut bus, s).await.map_err(|e| e.kind())?;
        rail.set(
            &mut bus,
            s,
            0,
            Request::both(Parameters::EMPTY.enabled(true)),
        )
        .await
        .map_err(|e| e.kind())?;
        rail.stop(&mut bus, s).await.map_err(|e| e.kind())?;
        endpoint.stop(s).map_err(|e| e.kind())
    });
}
