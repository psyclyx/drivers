//! Boot generation, backpressure and recovery for both packet paths.
mod common;
use common::{Banks, EP, KEY, MUX, config, format, udp, world};
use hw::Kind;
use ipc::Packet;
use ipc_model::Boot;
use qmap::Mode;
use rmnet::{Command, Config, Control, Error, Fault, Inbound, Invalid, Path, Route, State};
use rmnet_model::{Model, ModelConfig};

#[test]
fn cannot_publish_a_reserved_aggregate_to_a_replacement_endpoint() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let mut peer = Boot::new(Model::default(), u64::MAX);
    peer.port.busy = 1;
    let mut bytes = [0; 128];
    let mut tx = c.batch(&mut bytes).unwrap();
    tx.push(s.now(), Route::new(MUX), udp(b"staged").as_slice())
        .unwrap();
    assert!(!tx.try_send(&s, &mut peer).unwrap());
    assert_eq!(peer.port.accesses, 1);
    peer.generation = Some(0);
    assert_eq!(tx.try_send(&s, &mut peer), Err(Error::Gone));
    assert_eq!(tx.commit(s.now()), Err(Invalid::State.into()));
    assert_eq!(peer.port.accesses, 1);
    assert_eq!(peer.port.history.len(), 0);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.credit(KEY), None);
    c.stop(&s).unwrap();
    c.start(&s, format(Mode::V5)).unwrap();
    c.bind_path(&s, Path::Data, peer.generation()).unwrap();
}

#[test]
fn pending_setup_never_crosses_a_change_in_generation_support() {
    let s = world();
    for old in [None, Some(0)] {
        let mut banks = Banks::default();
        let mut c = banks.bearer(&s, config(Control::Map(EP)));
        let mut p = Boot {
            port: Model::control(),
            generation: old,
        };
        p.port.busy = 1;
        assert!(!c.feedback().unwrap().unwrap().try_send(&s, &mut p).unwrap());
        assert!(c.has_feedback());
        p.generation = if old.is_some() { None } else { Some(0) };
        assert_eq!(
            c.feedback().unwrap().unwrap().try_send(&s, &mut p),
            Err(Error::Gone)
        );
        assert_eq!(p.port.accesses, 1);
        assert_eq!(p.port.history.len(), 0);
        assert_eq!(c.state(), State::Failed);
        assert!(!c.outstanding());
    }
}

#[test]
fn independent_bindings_retry_short_reads_and_reject_stale_cursors() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut data = Boot::new(
        Model::new(ModelConfig {
            loopback: true,
            ..ModelConfig::default()
        }),
        7,
    );
    let mut ctl = Boot::new(Model::control(), 11);
    let mut buf = [0; 128];
    c.bind_path(&s, Path::Data, data.generation()).unwrap();
    assert!(matches!(
        c.try_control(&s, &mut ctl, &mut buf),
        Err(Error::Invalid(Invalid::Pending))
    ));
    assert_eq!(ctl.port.accesses, 0);
    assert!(
        c.feedback()
            .unwrap()
            .unwrap()
            .try_send(&s, &mut ctl)
            .unwrap()
    );
    assert!(matches!(
        c.try_control(&s, &mut ctl, &mut []),
        Err(Error::Invalid(Invalid::Receive))
    ));
    assert_eq!(ctl.port.queue.len(), 1);
    assert!(matches!(
        c.try_control(&s, &mut ctl, &mut buf).unwrap(),
        Some(Command::Dfc(_))
    ));
    assert!(c.configured());
    assert!(c.try_control(&s, &mut ctl, &mut buf).unwrap().is_none());
    let mut tx = c.batch(&mut buf).unwrap();
    for _ in 0..2 {
        tx.push(s.now(), Route::new(MUX), udp(b"two").as_slice())
            .unwrap();
    }
    assert!(tx.try_send(&s, &mut data).unwrap());
    drop(tx);
    assert!(matches!(
        c.try_receive(&s, &mut data, &mut []),
        Err(Error::Invalid(Invalid::Receive))
    ));
    assert_eq!(data.port.queue.len(), 1);
    let mut rx = c.try_receive(&s, &mut data, &mut buf).unwrap().unwrap();
    assert!(matches!(
        rx.next(&mut c, s.now()).unwrap(),
        Some(Inbound::Packet(_))
    ));
    assert_eq!(rx.remaining(), 1);
    ctl.generation = Some(12);
    let accesses = ctl.port.accesses;
    assert!(matches!(
        c.try_control(&s, &mut ctl, &mut [0; 128]),
        Err(Error::Gone)
    ));
    assert_eq!(ctl.port.accesses, accesses);
    assert_eq!(c.state(), State::Failed);
    c.stop(&s).unwrap();
    c.start(&s, format(Mode::V5)).unwrap();
    c.bind(MUX, 1500, Some(2)).unwrap();
    assert!(matches!(
        rx.next(&mut c, s.now()),
        Err(Error::Invalid(Invalid::State))
    ));
    assert_eq!(rx.remaining(), 1);
    c.bind_path(&s, Path::Data, Some(8)).unwrap();
    c.bind_path(&s, Path::Control, ctl.generation()).unwrap();
}

struct Overrun;
impl Packet for Overrun {
    type Error = Kind;
    fn try_send(&mut self, _: &[u8]) -> Result<bool, Kind> {
        panic!()
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, Kind> {
        Ok(Some(b.len() + 1))
    }
}

#[test]
fn overreported_lengths_and_transport_loss_invalidate_both_paths() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::Plain));
    let mut buf = [0; 32];
    assert!(matches!(
        c.try_receive(&s, &mut Overrun, &mut buf),
        Err(Error::Device(Fault::Length))
    ));
    assert_eq!(c.state(), State::Failed);
    c.stop(&s).unwrap();
    c.start(&s, format(Mode::Plain)).unwrap();
    let mut p = Model::default();
    assert!(c.try_receive(&s, &mut p, &mut buf).unwrap().is_none());
    p.vanish();
    assert!(matches!(
        c.try_receive(&s, &mut p, &mut buf),
        Err(Error::Gone)
    ));
    assert_eq!(c.state(), State::Failed);
}
