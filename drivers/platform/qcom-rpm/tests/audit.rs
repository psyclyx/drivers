//! RPM over GLINK, RPM message RAM and IPCC.
use qcom_rpm::{Controller, SleepSlot};
use qcom_rpm_model::{CONFIG, link};
use rpm::{Resource, Rpm, Set, Vote};
#[test]
fn audit_and_removal() {
    link::sweep(&async |port, s| {
        let mut bytes = [0; 256];
        let mut deferred = [SleepSlot::<4>::EMPTY; 1];
        let mut cfg = CONFIG;
        cfg.defer_sleep = true;
        let mut c = Controller::new(cfg, &mut bytes, &mut deferred).map_err(|e| e.kind())?;
        c.start(s).map_err(|e| e.kind())?;
        for set in [Set::Active, Set::Sleep] {
            c.bus(port)
                .vote(
                    s,
                    set,
                    Resource::new(*b"smpa", 1),
                    &[
                        Vote::word(1, 5),
                        Vote::wide(2, 1025),
                        Vote::word(3, 6),
                        Vote::word(4, 8),
                    ],
                )
                .await
                .map_err(|e| e.kind())?;
        }
        c.flush(port, s).await.map_err(|e| e.kind())?;
        c.stop(s).map_err(|e| e.kind())
    });
}
