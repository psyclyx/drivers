//! Future placement and caller-owned state.
mod common;
use brcmfmac::{Controller, Device, Flow, Ring, Slot};
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    testing::{ZeroConfig, ZeroMmio, assert_send},
};
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut combo = brcmfmac::combo::Coordinator::new(brcmfmac::combo::Coordinator::BCM4390_GAP);
    measured(
        "combo start",
        combo.start(&NopHal, brcmfmac::combo::Radio::Wlan, async || {
            Ok::<_, hw::Kind>(())
        }),
    );
    measured(
        "combo stop",
        combo.stop(brcmfmac::combo::Radio::Wlan, async || Ok::<_, hw::Kind>(())),
    );
    let mut c = Controller::new(
        ZeroMmio,
        ZeroMmio,
        common::config(brcmfmac_model::ModelConfig::default()),
    )
    .unwrap();
    measured("prepare", c.prepare(&NopHal, &ZeroConfig));
    measured("boot", c.boot(&NopHal, &ZeroConfig, &common::image()));
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let mut d = Device::new(
        c,
        HostDma::new([0; 128], BusAddr(0x8000)),
        &mut flows,
        &mut slots,
    );
    measured("reload", d.reload(&NopHal, &ZeroConfig, &common::image()));
    measured("poll_synced", d.poll_synced(&NopHal, Ring::Control));
    measured("allow_sleep", d.allow_sleep(&NopHal));
    measured("answer_sleep", d.answer_sleep(&NopHal, true));
    measured("wake", d.wake(&NopHal, |_| {}));
    measured("suspend", d.suspend(&NopHal, |_| {}));
    measured("resume", d.resume(&NopHal));
    let mut c = brcmfmac::Control::new(
        HostDma::new([0; 128], BusAddr(0x9000)),
        HostDma::new([0; 128], BusAddr(0xa000)),
    );
    let mut session = c.session(&mut d, &NopHal, 0, |_| {});
    measured("version", session.version());
    measured("security", session.security(&[]));
    measured(
        "load",
        session.load(brcmfmac::wire::wl::Blob::Clm, &[0; 8], &mut [0; 64]),
    );
    measured("beacon timing", session.beacon_timing());
    measured(
        "listen",
        session.listen(brcmfmac::wire::wl::signal::Listen::awake(
            brcmfmac::wire::wl::signal::Wake::EveryBeacon,
        )),
    );
    measured("signal", session.rssi_monitor(None));
    measured("WLC version", session.wlc_version());
    measured("P2P format", session.p2p_format());
    measured("NAN", async {
        use brcmfmac::wire::wl::nan::{Batch, Command};
        let batch = Batch::new(&[Command::Version])?;
        let mut work = [0; 16];
        let mut operation = session.begin_nan(batch, &mut work)?;
        session
            .finish_nan(&mut operation, &mut work)
            .await?
            .next()
            .ok_or(brcmfmac::Error::Invalid(brcmfmac::Invalid::Command))
    });
    measured("FTM version", session.ftm_api());
    let mut ftm_buf = [0; 512];
    measured("FTM", async {
        use brcmfmac::wire::wl::ftm::{Api, Config};
        let config = Config {
            api: Api::V4,
            slot: 0,
            peer: common::KEY.destination,
            frames: 6,
        };
        let mut job = session.begin_ftm(config, ftm_buf.len())?;
        session.start_ftm(&mut job, &mut ftm_buf).await?;
        session.close_ftm(&mut job, &mut ftm_buf).await
    });
    measured("TWT", async {
        let mut job = session.begin_twt(brcmfmac::wire::wl::twt::Command::Range)?;
        let mut reply = [0; 20];
        session.finish_twt(&mut job, &mut reply).await.map(|_| ())
    });
    let country = brcmfmac::wire::wl::Country {
        abbreviation: *b"ZZ",
        code: *b"ZZ",
        revision: 0,
    };
    let mut art =
        brcmfmac::device::station::art::Art::new(brcmfmac::device::station::art::Config {
            version: 3,
            country,
            restore: country,
            timeouts: brcmfmac::device::station::art::Timeouts::LINUX,
        })
        .unwrap();
    let mut port = art.port(&mut d, &mut c, |_| None);
    measured("ART", wondertap::Provider::finish(&mut port, &NopHal));
    let mut direct = brcmfmac::device::station::p2p::Controller::new(
        common::KEY.source,
        &mut [],
        brcmfmac::device::station::art::Timeouts::LINUX.interface,
    )
    .unwrap();
    let mut port = direct.port(&mut d, &mut c, |_| None);
    measured("P2P start", port.start(&NopHal));
    measured("P2P command", port.finish(&NopHal));
    measured("P2P stop", port.stop(&NopHal));
    measured("stop", d.stop(&NopHal, &ZeroConfig));
}
