//! One request to an application and one from it.
use hw::time::ms;
use qcom_spcom::{Channel, Timeouts};
use qcom_spcom_model::{Model, frame};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut reply = [0; 16];
    let mut app = Model::default();
    let mut c = Channel::new(Timeouts::LINUX);
    c.open(&s).unwrap();
    let n = s
        .run(c.request(&mut app, &s, b"hello", &[], &mut reply, ms(100)))
        .unwrap();
    println!("response {:?}", core::str::from_utf8(&reply[..n]).unwrap());
    c.close(&s);
    let mut app = Model::default();
    app.post(frame(7, b"nvm"));
    c.open(&s).unwrap();
    let n = c.next(&mut app, &s, &mut reply).unwrap().unwrap();
    println!("request {:?}", core::str::from_utf8(&reply[..n]).unwrap());
    s.run(c.respond(&mut app, &s, b"ok", &[])).unwrap();
    c.close(&s);
}
