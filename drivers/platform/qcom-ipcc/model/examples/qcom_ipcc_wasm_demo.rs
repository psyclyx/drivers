//! Loop one signal through the explicit-clear receive path.
use qcom_ipcc::{Config, Controller, Route};
use qcom_ipcc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(
        Model::new(ModelConfig {
            config: 1,
            echo: true,
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), Config::MPROC).unwrap();
    let route = Route::new(8, 3);
    c.start(&s).unwrap();
    c.enable(route, true).unwrap();
    c.doorbell(route).unwrap().notify(&s);
    assert_eq!(c.irq_handle().unwrap().take_irq(), Ok(Some(route)));
    assert!(!s.irq_asserted());
    c.stop(&s).unwrap();
    println!("IPCC ping and explicit acknowledgement passed");
}
