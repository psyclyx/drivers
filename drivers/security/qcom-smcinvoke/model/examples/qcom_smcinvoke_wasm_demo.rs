//! Open the standard version service, read its reply and release handles.
use hw::time::ms;
use qcom_smcinvoke::{Config, Controller, Event, Slot};
use qcom_smcinvoke_model::Model;
use qtee::{FEATURE_QTEE_ID, FEATURE_VERSION, Status};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut model = Model::new(&s);
    let mut slots = [Slot::EMPTY; 2];
    let mut c = Controller::new(s.alloc(8192, 4096), &mut slots, Config::kernel(4)).unwrap();
    let ok = Event::Complete(Status::OK);
    s.run_within(ms(200), async {
        assert_eq!(c.start(&mut model, &s).await.unwrap(), ok);
        assert_eq!(c.open(&mut model, &s, FEATURE_VERSION).await.unwrap(), ok);
        let client = c.object(0).unwrap().unwrap();
        assert_eq!(
            c.feature(&mut model, &s, client, FEATURE_QTEE_ID)
                .await
                .unwrap(),
            ok
        );
        let v = c.version().unwrap();
        println!("QTEE version {}.{}.{}", v.major(), v.minor(), v.patch());
        assert_eq!(c.release(&mut model, &s, client).await.unwrap(), ok);
        assert_eq!(c.stop(&mut model, &s).await.unwrap(), ok);
    })
    .unwrap();
    assert!(model.firmware.idle());
}
