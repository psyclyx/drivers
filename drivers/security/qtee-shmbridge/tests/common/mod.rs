//! Reusable host pool and simulated MP client.
use hw::{BusAddr, NopHal, dma::HostDma, hal::block_on};
use qtee_shmbridge::{Config, Controller, Entry, Slot};
use qtee_shmbridge_model::Model;
pub(crate) type Bridge<'a> = Controller<'a, HostDma<Vec<u8>>>;
pub(crate) const PAGE: usize = 4096;
pub(crate) fn attached<'a>(
    slots: &'a mut [Slot],
    entries: &'a mut [Entry],
    pages: usize,
    cfg: Config,
) -> Bridge<'a> {
    let mem = HostDma::new(vec![0xef; pages * PAGE], BusAddr(0x2000));
    Controller::new(mem, slots, entries, cfg).unwrap()
}
pub(crate) fn running<'a>(
    slots: &'a mut [Slot],
    entries: &'a mut [Entry],
    pages: usize,
) -> (Bridge<'a>, Model) {
    let mut f = Model::default();
    let mut c = attached(slots, entries, pages, Config::LINUX);
    complete(c.start(&mut f, &NopHal)).unwrap();
    (c, f)
}
pub(crate) fn complete<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
