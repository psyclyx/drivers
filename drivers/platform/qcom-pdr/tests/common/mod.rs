//! Synthetic registry and notification fixtures.
#![allow(dead_code)]
use hw::{Bound, time::us};
use qcom_pdr::{Domain, Locator, Notifier, Receipt, Timeouts};
use qcom_pdr_model::{Model, ModelConfig};
use qmi::servreg::locator::{self, Entry};
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) const SERVICE: &[u8] = b"test/audio";
pub(crate) const PATH: &[u8] = b"host/remote/unit";
pub(crate) const fn fast() -> Timeouts {
    let bound = Bound::new(us(3000), us(20));
    Timeouts {
        lookup: bound,
        notify: bound,
    }
}
pub(crate) fn domain() -> Domain {
    Domain::new(Entry {
        name: PATH,
        instance: 7,
        data: Some(0),
    })
    .unwrap()
}
pub(crate) fn registry(n: usize, page: usize) -> Model {
    let mut remote = Model::new(ModelConfig {
        page,
        ..ModelConfig::default()
    });
    for i in 0..n {
        remote.add(
            SERVICE,
            Entry {
                name: format!("host/peer/{i}").as_bytes(),
                instance: i as u32 + 1,
                data: Some(i as u32),
            },
        );
    }
    remote
}
pub(crate) type Database<'a> = Locator<'a, [u8; locator::MAX_REQUEST], [u8; locator::MAX_RESPONSE]>;
pub(crate) fn locator(records: &mut [Domain]) -> Database<'_> {
    Locator::new(
        [0; locator::MAX_REQUEST],
        [0; locator::MAX_RESPONSE],
        records,
        fast().lookup,
    )
    .unwrap()
}
pub(crate) fn listener(receipts: &mut [Receipt]) -> Notifier<'_> {
    Notifier::new(domain(), receipts, fast().notify).unwrap()
}
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
