//! Future Send and debug sizes for the ROM and shared boot paths.
mod common;
use common::*;
use exynos_cpif::{Buffers, Controller, boot::spi_image};
use exynos_usi::Controller as Usi;
use exynos_usi_model::SPI_CONFIG;
use hw::{
    NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
};

fn check(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut ipc = vec![0; BYTES as usize];
    let mut msi = [0; 256];
    let mem = Buffers {
        ipc: HostDma::new(&mut ipc[..], BASE),
        msi: Some(HostDma::new(&mut msi[..], MSI)),
        gnss: None,
    };
    let mut c = Controller::new(mem, config()).unwrap();
    check("write_boot", c.write_boot(&NopHal, 241, b"test"));
    check("finish_image", c.finish_image(&NopHal));
    check("wait_ready", c.wait_ready(&NopHal, |_| Ok(())));
    check("wait_online", c.wait_online(&NopHal));
    let mut host = Usi::new(ZeroMmio, SPI_CONFIG).unwrap();
    check("spi_image", spi_image(&mut host, &NopHal, SPI, b"image"));
}
