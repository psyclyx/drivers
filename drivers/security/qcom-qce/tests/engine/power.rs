//! The complete BAM pair and QCE register image borrow a powered engine.
use crate::common::{bring_up, hash, world};
use dma::bam::Descriptor;
use hw::{regmap::Width, time::us};
use probe::{Faulty, fault::Plan};
use qcom_ce_power::{Client, Clock, Clocks, Config, Controller, Line, plan::HOST};
use qcom_ce_power_model::Model;
use qcom_qce::{Job, State};
use qcom_qce_model::{Injection, Response, fixture};
struct Live<'a> {
    power: &'a Controller<u16>,
    owner: Client,
    resources: &'a Model,
}
impl Live<'_> {
    fn check(&self) {
        assert!(self.power.ready(self.owner));
        assert_eq!(self.resources.path(), HOST);
        for line in [
            Line::Source,
            Line::Core,
            Line::Interface,
            Line::Bus,
            Line::Path,
        ] {
            assert_eq!(self.power.granted(line), Some(true));
        }
    }
}
impl Plan for Live<'_> {
    fn read(&self, _: u64, _: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        self.check();
        device()
    }
    fn write(&self, _: u64, _: usize, _: Width, value: u64) -> Option<u64> {
        self.check();
        Some(value)
    }
}
#[test]
fn hold_power_through_an_interrupted_bam_completion_and_stop() {
    let s = world();
    let mut resources = Model::default();
    let mut clocks = Clocks::branches(Clock::gate(5), 5, 5);
    clocks.source = Some(Clock::rate(5, 160_000_000));
    let mut power = Controller::new(Config::host(clocks)).unwrap();
    let owner = Client::new(0).unwrap();
    power.acquire(&s, owner).unwrap();
    s.run(resources.apply(&s, &mut power)).unwrap();
    {
        let io = Faulty::new(
            s.mmio(),
            Live {
                power: &power,
                owner,
                resources: &resources,
            },
        );
        let mut slots = fixture::EMPTY;
        let mut engine = bring_up(&s, &io, &mut slots);
        let job = Job {
            input: &[],
            output: &[],
            operation: hash(),
        };
        s.with_device(|d, _| {
            d.respond(Response::default());
            d.inject(Injection::Hold);
        });
        let mut scratch = [Descriptor::EMPTY; 8];
        assert!(
            s.run_within(us(4), engine.execute(&s, job, &mut scratch))
                .is_none()
        );
        assert!(engine.busy());
        assert!(!resources.idle());
        s.with_device(|m, _| m.release());
        s.run(engine.complete(&s)).unwrap();
        s.run(engine.stop(&s)).unwrap();
        assert_eq!(engine.state(), State::Stopped);
    }
    power.release(&s, owner).unwrap();
    s.run(resources.apply(&s, &mut power)).unwrap();
    assert!(resources.idle());
    assert_eq!(resources.trace.len(), 4);
}
