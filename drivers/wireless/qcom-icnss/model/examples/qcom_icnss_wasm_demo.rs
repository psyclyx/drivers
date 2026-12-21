//! Boot synthetic firmware and enable a copy engine transport.
use qcom_icnss::{Boot, Config, Controller, Mac, Msa, Permissions, Plan};
use qcom_icnss_model::{MODEM, Model, Platform, WLAN};
use qmi::wlfw::{self, Configuration, Direction, Mode, Pipe, ServicePipe, Shadow};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    let mut p = Platform::default();
    let mut action = async |r, on| p.change(r, on);
    let mut tx = [0; wlfw::MAX_MESSAGE];
    let mut rx = [0; wlfw::MAX_MESSAGE];
    let msa = Msa {
        base: 0x1_1000_0000,
        size: 0x4000,
        permissions: Permissions::Assign(4096),
    };
    let mut c = Controller::<2>::new(&mut tx, &mut rx, Config::icnss(msa, Plan::EXTERNAL)).unwrap();
    s.run(c.start(&mut m, &s, WLAN, &mut action)).unwrap();
    assert_eq!(
        s.run(c.wait_ready(&mut m, &s, &mut action)).unwrap(),
        Boot::Ready
    );
    let Mac::Provisioned(mac) = s.run(c.provision(&mut m, &s, MODEM)).unwrap() else {
        panic!("missing simulated MAC")
    };
    let config = Configuration {
        version: None,
        engines: &[Pipe {
            number: 0,
            direction: Direction::Out,
            entries: 32,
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
    s.run(c.enable(&mut m, &s, &mut action, &config, Mode::Mission))
        .unwrap();
    println!("WLAN {:02x?} with {} MSA assignments", mac, c.assignments());
    s.run(c.stop(&mut m, &s, &mut action)).unwrap();
    s.run(c.after_reset(&s, &mut action)).unwrap();
    assert_eq!(p.held, []);
}
