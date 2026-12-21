//! Typed APDU framing across the card and transport status boundaries.
mod common;
use common::{client, host, pair};
use ipc::Packet;
use iso7816::{Command, Form, Header};
use qcom_modem::{
    Cards, Error, Fault, Invalid, State,
    cards::{Apdu, Delivery},
};
use qcom_modem_model::{Cards as Card, Mode, Model, Order};
use qmi::{Message, Status, radio::Method, uim};

const LINK: Apdu = Apdu {
    slot: 1,
    channel: Some(0),
    procedure: Some(1),
};
const HEADER: Header = Header {
    cla: 0,
    ins: 1,
    p1: 2,
    p2: 3,
};
struct Inspect<'a>(&'a mut Model<Card>, Command<'a>);
impl Packet for Inspect<'_> {
    type Error = hw::Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Self::Error> {
        let request = uim::SendApdu
            .request(Message::parse(bytes).unwrap())
            .unwrap();
        assert_eq!(request.slot, LINK.slot);
        assert_eq!(request.channel, LINK.channel);
        assert_eq!(request.procedure, LINK.procedure);
        assert_eq!(Command::parse(request.command.0).unwrap(), self.1);
        self.0.try_send(bytes)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        self.0.try_recv(bytes)
    }
}
#[test]
fn data_and_card_status() {
    for n in [0, 4, 255, 256, 300] {
        let (s, mut c, mut p) = pair::<Card>();
        let data = vec![3; n];
        let command = Command::new(HEADER, &data, Some(256)).unwrap();
        let mut scratch = [0x55; 320];
        let used = command.size().unwrap();
        c.begin_apdu(&s, LINK, command, &mut scratch).unwrap();
        assert_eq!(scratch[..used], vec![0; used]);
        assert!(scratch[used..].iter().all(|&n| n == 0x55));
        p.state_mut().response = vec![1, 2, 0x61, 0];
        let mut transport = Inspect(&mut p, command);
        let delivery = s
            .run(c.finish_apdu(&mut transport, &s, &mut |_| {}))
            .unwrap();
        let Delivery::Direct { status, response } = delivery else {
            panic!()
        };
        assert_eq!(status, Status::OK);
        assert_eq!(response.data, [1, 2]);
        assert_eq!(response.status.more(), Some(256));
        assert!(!response.status.success());
        assert_eq!(p.peer.history.len(), 1);
        c.clear().unwrap();
    }
}

#[test]
fn short_output_and_invalid_input() {
    let (s, mut c, _) = pair::<Card>();
    let cmd = Command::new(HEADER, &[], Some(65_536)).unwrap();
    let mut scratch = [0x55; 7];
    assert_eq!(
        c.begin_apdu(&s, LINK, cmd, &mut scratch[..6]),
        Err(Error::Invalid(Invalid::Storage))
    );
    let malformed = Command {
        form: Form::Short,
        ..cmd
    };
    assert_eq!(
        c.begin_apdu(&s, LINK, malformed, &mut scratch),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(
        c.begin_apdu(
            &s,
            Apdu {
                procedure: Some(2),
                ..LINK
            },
            cmd,
            &mut scratch
        ),
        Err(Error::Invalid(Invalid::Config))
    );
    let too_long = vec![0; LINK.capacity()];
    let huge = Command::new(HEADER, &too_long, None).unwrap();
    assert_eq!(
        c.begin_apdu(&s, LINK, huge, &mut scratch),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(scratch, [0x55; 7]);
    assert_eq!(
        c.begin_apdu(
            &s,
            Apdu {
                channel: Some(5),
                ..LINK
            },
            cmd,
            &mut scratch
        ),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(scratch, [0; 7]);
    assert!(c.pending().is_none());
}

#[test]
fn negative_qmi_status_without_card_status() {
    let (s, mut c, mut p) = pair::<Card>();
    let cmd = Command::new(HEADER, &[], None).unwrap();
    p.peer.next = Mode::Reject(3);
    c.begin_apdu(&s, LINK, cmd, &mut [0; 8]).unwrap();
    let result = s.run(c.finish_apdu(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(result, Delivery::Rejected(Status::failure(3)));
    assert_eq!(c.device().status(), None);
}

#[test]
fn incomplete_direct_response_is_a_fault() {
    let (s, mut c, mut p) = pair::<Card>();
    p.state_mut().response = vec![0x90];
    c.begin_apdu(
        &s,
        LINK,
        Command::new(HEADER, &[], None).unwrap(),
        &mut [0; 8],
    )
    .unwrap();
    assert_eq!(
        s.run(c.finish_apdu(&mut p, &s, &mut |_| {})),
        Err(Error::Device(Fault::Mismatch))
    );
    assert_eq!(c.state(), State::Uncertain);
}

#[test]
fn fragments_with_status_word_split_between_indications() {
    for order in [Order::Normal, Order::Early] {
        let s = host();
        let mut bytes = [0; 32];
        let mut seen = [0; 4];
        let mut c = client(Cards::with_apdu(&mut bytes, &mut seen).unwrap());
        let mut p = Model::new(Card {
            response: vec![3, 4, 0x6c, 9],
            fragment: 3,
            reverse: true,
            refused: true,
            ..Default::default()
        });
        p.order = order;
        c.begin_apdu(
            &s,
            LINK,
            Command::new(HEADER, &[], None).unwrap(),
            &mut [0; 8],
        )
        .unwrap();
        let response = s.run(c.finish_apdu(&mut p, &s, &mut |_| {})).unwrap();
        let Delivery::Long { status, pending } = response else {
            panic!()
        };
        assert_eq!(status, Status::failure(68));
        assert_eq!(pending.size, 4);
        s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
        let response = c.long_apdu().unwrap();
        assert_eq!(response.data, [3, 4]);
        assert_eq!(response.status.corrected(), Some(9));
        assert_eq!(p.peer.history.len(), 1);
        c.clear_apdu().unwrap();
        assert!(c.long_apdu().is_err());
    }
}
#[test]
fn delivered_timeout_resumes_without_resending() {
    let (s, mut c, mut p) = pair::<Card>();
    let command = Command::new(HEADER, &[], None).unwrap();
    let key = c.begin_apdu(&s, LINK, command, &mut [0; 4]).unwrap();
    c.step(&mut p, &s, &mut |_| {}).unwrap();
    let reply = p.peer.incoming.pop_front().unwrap();
    assert!(matches!(
        s.run(c.finish_apdu(&mut p, &s, &mut |_| {})),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.pending(), Some(key));
    p.peer.incoming.push_back(reply);
    assert!(matches!(
        s.run(c.finish_apdu(&mut p, &s, &mut |_| {})),
        Ok(Delivery::Direct { .. })
    ));
    assert_eq!(p.peer.history, [key]);
}

#[test]
fn lease_change_scrubs_a_completed_long_response_even_when_drain_is_empty() {
    let s = host();
    let mut bytes = [0; 32];
    let mut seen = [0; 4];
    {
        let mut c = client(Cards::with_apdu(&mut bytes, &mut seen).unwrap());
        let mut p = Model::new(Card {
            response: vec![3, 4, 0x90, 0],
            fragment: 2,
            ..Default::default()
        });
        c.begin_apdu(
            &s,
            LINK,
            Command::new(HEADER, &[], None).unwrap(),
            &mut [0; 4],
        )
        .unwrap();
        s.run(c.finish_apdu(&mut p, &s, &mut |_| {})).unwrap();
        s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
        assert_eq!(c.long_apdu().unwrap().data, [3, 4]);
        let mut next = ipc_model::Boot::new(Model::<Card>::default(), 1);
        assert_eq!(
            s.run(c.drain(&mut next, &s, &mut |_| panic!())),
            Err(Error::Gone)
        );
        assert_eq!(next.port.peer.accesses, 0);
        assert!(c.long_apdu().is_err());
    }
    assert_eq!(bytes, [0; 32]);
    assert_eq!(seen, [0; 4]);
}
