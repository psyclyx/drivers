//! Discover a remote service and drive its trace source over QRTR,
//! GLINK, SMEM and IPCC. Sweep surprise removal at each access.
use coresight_remote_etm::{Action, Controller, LINUX, State};
use coresight_remote_etm_model::Model;
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qrtr::Server;
#[test]
fn qrtr_removal() {
    let n = sweep(&async |s, plan| {
        let mut m = Model::default();
        let mut c = Controller::new(5, LINUX).unwrap();
        let service = c.service();
        fixture::exercise(
            s,
            plan,
            service,
            move |raw| m.exchange(raw).unwrap(),
            async |p| {
                c.bind(
                    s,
                    Server {
                        service,
                        address: fixture::PEER,
                    },
                )
                .map_err(kind)?;
                c.execute(p, s, Action::Start).await.map_err(kind)?;
                assert_eq!(c.state(), State::Running);
                c.execute(p, s, Action::Stop).await.map_err(kind)?;
                assert_eq!(c.state(), State::Stopped);
                Ok(())
            },
        )
        .await
    });
    println!("{n} accesses");
    assert!(n > 40);
}
