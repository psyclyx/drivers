//! All monitor continuations run under the engine's secure claim.
use crate::common::{L, PROFILE, ready};
use hw::Hal;
use qcom_ce_power::{Client, Clock, Clocks, Config, Controller, Timeouts, plan::HOST};
use qcom_ce_power_model::Model;
use qcom_qseecom::{Application, Event, Server};
use qcom_qseecom_model::Step;
use qtee::app::Listener;
use scm::{Reply, Request, Scm};
struct Live<'a, S> {
    service: S,
    owner: Client,
    power: &'a Controller<u16>,
    resources: &'a Model,
}
impl<S: Scm> Scm for Live<'_, S> {
    type Error = S::Error;
    fn rejected_busy(&self, e: &Self::Error) -> bool {
        self.service.rejected_busy(e)
    }
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Self::Error> {
        assert!(self.power.ready(self.owner));
        assert_eq!(self.power.deadline(), None);
        assert_eq!(self.resources.path(), HOST);
        self.service.call(h, r).await
    }
}
#[test]
fn retain_votes_until_last_listener_and_release_on_expiry() {
    let s = super::world();
    let mut resources = Model::default();
    let mut power = Controller::new(Config::scaled(
        Clocks::branches(Clock::rate(4, 120_000_000), 4, 4),
        HOST,
        Timeouts::LINUX,
    ))
    .unwrap();
    let owner = Client::new(2).unwrap();
    power.acquire(&s, owner).unwrap();
    s.run(resources.apply(&s, &mut power)).unwrap();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64)];
    let (mut c, mut service, handle) = ready(&s, &mut apps, &mut servers);
    let blocked = Listener { blocked: true, ..L };
    service.firmware.script.extend([
        Step::Listener(blocked, vec![]),
        Step::Listener(L, b"data".to_vec()),
        Step::Output(b"reply".to_vec()),
    ]);
    {
        let mut peer = Live {
            service,
            owner,
            power: &power,
            resources: &resources,
        };
        assert_eq!(
            s.run(c.send(&mut peer, &s, handle, 7, b"hi")),
            Ok(Event::Blocked(blocked))
        );
        s.advance(Timeouts::LINUX.idle);
        assert_eq!(s.run(c.resume(&mut peer, &s)), Ok(Event::Listener(L)));
        s.advance(Timeouts::LINUX.idle);
        assert_eq!(
            s.run(c.answer(&mut peer, &s, Some(b"ok"))),
            Ok(Event::Response(5))
        );
        let mut result = [0; 5];
        c.response(&mut result).unwrap();
        assert_eq!(&result, b"reply");
        assert_eq!(s.run(c.close(&mut peer, &s, handle)), Ok(Event::Closed));
        s.run(c.deregister(&mut peer, &s, L.id)).unwrap();
        c.stop(&s).unwrap();
    }
    power.release(&s, owner).unwrap();
    assert_eq!(resources.trace.len(), 2);
    assert!(power.deadline().is_some());
    s.advance(Timeouts::LINUX.idle);
    power.tick(&s).unwrap();
    s.run(resources.apply(&s, &mut power)).unwrap();
    assert!(resources.idle());
    assert_eq!(resources.trace.len(), 4);
}
