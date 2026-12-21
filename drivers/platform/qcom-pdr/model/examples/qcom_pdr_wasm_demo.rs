//! Resolve a synthetic service and restart it through indication ACKs.
use qcom_pdr::{Domain, Locator, Notifier, Receipt, Request, Timeouts};
use qcom_pdr_model::{Model, ModelConfig, Service};
use qmi::servreg::locator;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut cache = [Domain::EMPTY; 2];
    let mut directory = Locator::new(
        [0; locator::MAX_QUERY],
        [0; locator::MAX_RESPONSE],
        &mut cache,
        Timeouts::LINUX.lookup,
    )
    .unwrap();
    let mut registry = Model::default();
    registry.add(
        b"audio/service",
        locator::Entry {
            name: b"host/dsp/stream",
            instance: 19,
            data: None,
        },
    );
    directory.start(&s).unwrap();
    let domain = s
        .run(directory.lookup(&mut registry, &s, b"audio/service"))
        .unwrap()[0];
    println!("discovered instance {}", domain.instance);
    let mut remote = Model::new(ModelConfig {
        service: Service::Notify(domain),
        barrier: true,
        ..ModelConfig::default()
    });
    let mut queue = [Receipt::EMPTY; 3];
    let mut c = Notifier::new(domain, &mut queue, Timeouts::LINUX.notify).unwrap();
    c.start(&s).unwrap();
    for request in [
        Request::Register(true),
        Request::Restart,
        Request::Register(false),
    ] {
        s.run(c.execute(&mut remote, &s, request, &mut |v| {
            println!("{:?} -> {:?}", v.previous, v.current);
        }))
        .unwrap();
    }
    assert_eq!(remote.acknowledgements, [1, 2, 3]);
    c.stop(&s).unwrap();
    directory.stop(&s).unwrap();
}
