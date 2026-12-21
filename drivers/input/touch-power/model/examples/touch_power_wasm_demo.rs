//! Start and withdraw two rails around a reset, with an asserted IRQ.
use touch::power::{Mode, Platform};
use touch_power::Controller;
use touch_power_model::{Bank, Supply, Votes, clock, config};

fn main() {
    let h = clock();
    let mut c = Controller::new(config()).unwrap();
    let mut pins = Bank::new(touch_power_model::ModelConfig::default());
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    h.run(async {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        p.quiesce(&h).await.unwrap();
        p.supplies(&h, true).await.unwrap();
        p.select(Mode::Active).unwrap();
        p.reset(&h).await.unwrap();
        assert!(p.enable().unwrap());
        p.quiesce(&h).await.unwrap();
        p.select(Mode::Released).unwrap();
        p.supplies(&h, false).await.unwrap();
    });
    println!(
        "{} pin operations, requests {:?}",
        pins.log.len(),
        votes.writes
    );
    assert_eq!(c.held(), 0);
}
