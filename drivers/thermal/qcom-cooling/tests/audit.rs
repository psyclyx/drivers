//! RPM resource client over the GLINK/IPCC removal fixture.
use qcom_cooling::{Controller, Rail, Temperature};
use qcom_rpm::Controller as Transport;
use qcom_rpm_model::{CONFIG as SERVICE, link};
use qcom_rpm_regulator::{Controller as Supply, Scope};
use qcom_rpm_regulator_model::SWITCHER;
use thermal::{Connection, Cooling};
#[test]
fn audit_and_removal() {
    link::sweep(&async |port, s| {
        let mut bytes = [0; 320];
        let mut endpoint =
            Transport::<1>::new(SERVICE, &mut bytes, &mut []).map_err(|e| e.kind())?;
        endpoint.start(s).map_err(|e| e.kind())?;
        let mut bus = endpoint.bus(port);
        let mut temp = Controller::new(Temperature);
        temp.start(&mut bus, s).await.map_err(|e| e.kind())?;
        temp.cool(&mut bus, s, 6).await.map_err(|e| e.kind())?;
        temp.stop(&mut bus, s).await.map_err(|e| e.kind())?;
        let mut supply = Supply::<1>::new(SWITCHER);
        supply.start(&mut bus, s).await.map_err(|e| e.kind())?;
        let mut dev = Controller::new(Rail::new(&[16, 128]).unwrap());
        let mut c = Connection {
            provider: &mut supply.port(0, Scope::Both, true),
            bus: &mut bus,
        };
        dev.start(&mut c, s).await.map_err(|e| e.kind())?;
        dev.cool(&mut c, s, 1).await.map_err(|e| e.kind())?;
        dev.cool(&mut c, s, 0).await.map_err(|e| e.kind())?;
        dev.stop(&mut c, s).await.map_err(|e| e.kind())?;
        supply.stop(&mut bus, s).await.map_err(|e| e.kind())?;
        endpoint.stop(s).map_err(|e| e.kind())
    });
}
