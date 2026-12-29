//! Send and debug-build stack footprints over a movable UART peer.
mod common;
use bt_hci::Transport;
use common::*;
use hci_uart::{NoWake, bcm, command_only, qca};
use hci_uart_model::{Model, ModelConfig, Pins, Profile};
use hw::{NopHal, testing::assert_send};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}

#[test]
fn futures_are_send() {
    let mut gpio = Pins::default();
    let mut action = async |_, _| true;
    let mut u = Model::new(ModelConfig::new(Profile::Qualcomm));
    let mut power = qca::Power::new(
        qca::Plan {
            present: qca::Supply::CORE,
            retention: qca::Supply::CORE,
            enable: None,
            status: None,
        },
        qca::PowerTiming::LINUX,
    )
    .unwrap();
    measure(
        "power",
        power.start(&mut u, &NopHal, &mut gpio, &mut action),
    );
    measure("retention", power.retention(&NopHal, true, &mut action));
    measure("off", power.stop(&mut u, &NopHal, &mut gpio, &mut action));
    let mut buf = Buffers::new();
    let mut c = buf.controller();
    measure("start", c.start(&mut u, &NopHal));
    measure("probe_bcm", c.probe_bcm(&mut u, &NopHal, None));
    measure(
        "load_bcm",
        c.load_bcm(&mut u, &NopHal, Some(hcd()), bcm::Options::linux(HIGH)),
    );
    measure("probe_qca", c.probe_qca(&mut u, &NopHal));
    measure(
        "load_qca",
        c.load_qca(
            &mut u,
            &NopHal,
            files(&patch(64, 0), &mut nvm(), true),
            None,
        ),
    );
    measure(
        "probe_peripheral",
        c.probe_peripheral(&mut u, &NopHal, PEACH),
    );
    let (tme, core, mut core_nvm) = (elf(200), patch(64, 0), nvm());
    let cores = qca::Shared {
        baud: speed(PEACH),
        files: Some(single(PEACH, &core, &mut core_nvm, true)),
        security: hci_uart::wire::qca::Patch::parse(&tme).ok(),
    };
    measure("load_peripheral", c.load_peripheral(&mut u, &NopHal, cores));
    measure("probe_wcn", c.probe_wcn(&mut u, &NopHal, PEACH));
    let image = patch(64, 0);
    let mut nvram = nvm();
    let files = qca::Image::Files(single(PEACH, &image, &mut nvram, true));
    measure("load_wcn", c.load_wcn(&mut u, &NopHal, files, None));
    let mut p = c.port(&mut u, &NopHal, command_only, NoWake);
    measure("suspend", p.suspend(&NopHal, |_| {}));
    measure("shutdown", p.shutdown(&NopHal));
    measure("resume", p.resume(&NopHal));
    measure("close", p.close(&NopHal));
}
