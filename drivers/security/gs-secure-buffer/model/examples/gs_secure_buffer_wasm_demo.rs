//! Two discontiguous chunks as one protected device window.
use gs_secure_buffer::{Config, Controller, Kind, Placement};
use gs_secure_buffer_model::Model;
use hw::{BusAddr, NopHal, Segment, dma::HostDma};
fn main() {
    let mut pool = Controller::<_, 2>::new();
    let mut service = Model::default();
    let cfg = Config {
        protection_id: 3,
        alignment: 4096,
        kind: Kind::Chunks,
        video_padding: false,
        dynamic: false,
    };
    let mut pages = [0x2000, 0xe000].map(|p| HostDma::new(vec![0; 4096], BusAddr(p)));
    let mut list = [Segment::new(BusAddr(0), 0); 2];
    let lease = pool
        .reserve(&NopHal, cfg, 5000, Placement::First, &mut pages, &mut list)
        .unwrap();
    let device = pool.lend(&NopHal, &mut service, &lease).unwrap();
    let pa = service.translate(3, device.addr.offset(4097)).unwrap();
    assert_eq!(pa, BusAddr(0xe001));
    pool.reclaim(&NopHal, &mut service, &lease).unwrap();
    pool.release(&NopHal, &lease).unwrap();
    assert_eq!(service.grants().len(), 0);
    println!(
        "{} physical chunks, {} bytes at {:#x}, reclaimed",
        list.len(),
        device.len,
        device.addr.0
    );
}
