//! Issue a warm band, then withdraw the temperature request.
use hw::{NopHal, hal::block_on};
use qcom_cooling::{Controller, Temperature};
use qcom_cooling_model::{Model, ModelConfig};
use thermal::Cooling;
fn main() {
    let mut device = Controller::new(Temperature);
    let mut fw = Model::new(ModelConfig::default());
    block_on(
        async {
            device.start(&mut fw, &NopHal).await.unwrap();
            device.cool(&mut fw, &NopHal, 5).await.unwrap();
            println!("RPM band {}", fw.band().unwrap());
            device.stop(&mut fw, &NopHal).await.unwrap();
            assert_eq!(fw.band(), Some(4));
        },
        || panic!("unexpected yield"),
    );
}
