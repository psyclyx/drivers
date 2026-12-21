//! Socket reuse and command visibility at the queue producer boundary.
mod common;
use common::*;
use hw::Kind;
use ipc::Datagram;
use ipc_model::Boot;
use qcom_icnss::{Error, Fault, State};
use qcom_icnss_model::{Model, WLAN};
use qmi::{
    Header,
    wlfw::{Mode, id},
};
use qrtr::Address;

#[test]
fn new_socket_boot_cannot_consume_a_cached_grant_or_release_power() {
    for next in [None, Some(0)] {
        for phase in 0..5 {
            let (s, mut m, mut p) = world();
            let mut work = Work::new();
            let mut c = work.controller(&config());
            let mut initial = Boot::new(&mut m, u64::MAX);
            let mut action = async |r, on| p.change(r, on);
            s.run(c.start(&mut initial, &s, WLAN, &mut action)).unwrap();
            if phase != 0 {
                s.run(c.wait_ready(&mut initial, &s, &mut action)).unwrap();
            }
            if phase >= 2 {
                s.run(c.enable(&mut initial, &s, &mut action, &CONFIG, Mode::Mission))
                    .unwrap();
                s.run(c.wake(&mut initial, &s, true)).unwrap();
            }
            let mut replacement = Boot {
                port: Model::default(),
                generation: next,
            };
            let held = p.held.clone();
            let actions = p.actions.len();
            let mut action = async |r, on| p.change(r, on);
            let result = match phase {
                0 => s
                    .run(c.wait_ready(&mut replacement, &s, &mut action))
                    .map(drop),
                1 => s.run(c.enable(&mut replacement, &s, &mut action, &CONFIG, Mode::Mission)),
                2 => s.run(c.wake(&mut replacement, &s, true)),
                3 => s.run(c.stop(&mut replacement, &s, &mut action)),
                _ => c.pump(&mut replacement, &s).map(drop),
            };
            assert_eq!(result, Err(Error::Gone));
            assert_eq!(c.state(), State::Removed);
            assert_eq!(c.generation(), Some(u64::MAX));
            assert_eq!(p.actions.len(), actions);
            assert_eq!(p.held, held);
            assert_eq!(replacement.port.operations(), 0);
            assert_eq!(c.assignments(), 2);
            let mut action = async |r, on| p.change(r, on);
            s.run(c.after_reset(&s, &mut action)).unwrap();
            assert_eq!(c.generation(), None);
            s.run(c.start(&mut replacement, &s, WLAN, &mut action))
                .unwrap();
            assert_eq!(c.generation(), next);
            s.run(c.after_reset(&s, &mut action)).unwrap();
            assert_eq!(p.held, []);
        }
    }
}

struct Doorbell<'a> {
    m: &'a mut Model,
    fail: u16,
}
impl Datagram for Doorbell<'_> {
    type Address = Address;
    type Error = Kind;
    fn try_send_to(&mut self, dest: Address, b: &[u8]) -> Result<bool, Kind> {
        let sent = self.m.try_send_to(dest, b)?;
        if sent && Header::parse(b).unwrap().0.id == self.fail {
            return Err(Kind::Device);
        }
        Ok(sent)
    }
    fn try_recv_from(&mut self, b: &mut [u8]) -> Result<Option<(Address, usize)>, Kind> {
        self.m.try_recv_from(b)
    }
}

#[test]
fn doorbell_failure_after_firmware_accepted_a_command_requires_teardown() {
    for op in [id::WLAN_CFG, id::WLAN_MODE, id::SOC_WAKE, id::POWER_SAVE] {
        let (s, mut m, mut p) = world();
        let mut work = Work::new();
        let mut c = work.controller(&config());
        s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
        let mut link = Doorbell {
            m: &mut m,
            fail: op,
        };
        let mut action = async |r, on| p.change(r, on);
        let first = s.run(c.enable(&mut link, &s, &mut action, &CONFIG, Mode::Mission));
        let result = match op {
            id::SOC_WAKE => {
                first.unwrap();
                s.run(c.wake(&mut link, &s, true))
            }
            id::POWER_SAVE => {
                first.unwrap();
                s.run(c.suspend(&mut link, &s))
            }
            _ => first,
        };
        assert_eq!(result, Err(Fault::Transport(Kind::Device).into()));
        assert_eq!(c.pending().unwrap().1.id, op);
        assert!(c.powered());
        assert_eq!(m.awake, op == id::SOC_WAKE);
        assert_eq!(m.asleep, op == id::POWER_SAVE);
        if op != id::WLAN_CFG {
            assert_eq!(m.mode, Mode::Mission);
        }
        // A stale answer to the failed doorbell precedes the fresh reply.
        s.run(c.stop(&mut m, &s, &mut action)).unwrap();
        assert_eq!(c.state(), State::Ready);
        assert_eq!(m.mode, Mode::Off);
        assert!(!m.awake && !m.asleep && !c.powered());
        s.run(c.after_reset(&s, &mut action)).unwrap();
        assert_eq!(p.held, []);
    }
}
