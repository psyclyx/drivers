//! The client over simulated GLINK, SMEM and IPCC, with fence and DMA
//! audits and removal at every register access, and `Send` futures.
mod common;
use common::fast;
use hw::{NopHal, testing::assert_send};
use qcom_glink_model::fixture::{exercise, kind, sweep};
use qcom_pmic_glink::{Controller, MAX_MESSAGE, Property, Protocol, Role, Session, Timeouts};
use qcom_pmic_glink_model::{Firmware, Model, ModelConfig};
use ucsi::Opm;

#[test]
fn router_channel_over_glink() {
    let n = sweep(&async |s, plan| {
        exercise(s, plan, b"PMIC_RTR_SOCCP_APPS", async |link| {
            let mut f = Firmware::new(ModelConfig::default());
            s.with_device(|m, _| m.peer.respond_many(move |_, b| f.handle(b)));
            let mut rx = [0; MAX_MESSAGE];
            let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).map_err(kind)?;
            c.start(s).map_err(kind)?;
            let mut client = c.client(link);
            client.enable_notifications(s).await.map_err(kind)?;
            client.get(s, Property::VOLTAGE).await.map_err(kind)?;
            let mut opm = Opm::new(ucsi::Timeouts::LINUX);
            opm.start(&mut client, s).await.map_err(kind)?;
            let mut x = Session::new(Protocol::Ufcs, fast()).map_err(kind)?;
            x.begin(&mut client, s).await.map_err(kind)?;
            x.request(&mut client, s, 9000, 4000).await.map_err(kind)?;
            x.connect(&mut client, s).await.map_err(kind)?;
            x.end(&mut client, s).await.map_err(kind)?;
            c.stop(s).map_err(kind)
        })
        .await
    });
    println!("PMIC GLINK removal sweep over {n} accesses");
    assert!(n > 100);
}
#[test]
fn futures_are_send() {
    let h = NopHal::new();
    let mut rx = [0; MAX_MESSAGE];
    let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    let mut model = Model::default();
    let mut client = c.client(&mut model);
    let mut x = Session::new(Protocol::Ufcs, fast()).unwrap();
    let mut sizes = Vec::new();
    let f = client.get(&h, Property::VOLTAGE);
    assert_send(&f);
    sizes.push(("read", size_of_val(&f)));
    drop(f);
    let f = x.begin(&mut client, &h);
    assert_send(&f);
    sizes.push(("begin", size_of_val(&f)));
    drop(f);
    let f = x.check(&mut client, &h);
    assert_send(&f);
    sizes.push(("check", size_of_val(&f)));
    drop(f);
    let mut opm = Opm::new(ucsi::Timeouts::LINUX);
    let f = opm.start(&mut client, &h);
    assert_send(&f);
    sizes.push(("ucsi start", size_of_val(&f)));
    println!("future sizes {sizes:?}");
    assert!(sizes.iter().all(|(_, n)| *n < 4096));
}
