//! A two-stage keyword detector with an explicit DMA capture loan.
use q6::{
    Id,
    lsm::{Media, Open, Stage},
};
use q6listen::{
    Block, Command, Config, Controller, Event, Input, Lab, Model, Role, Session, Slot, Window,
};
use q6listen_model::{Audio, Port};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(q6listen_model::Model::default(), DMA_BASE);
    let mut windows =
        [Role::Sound, Role::LookAhead].map(|r| Window::new(s.alloc(4096, 4096), r).unwrap());
    let mut packets = [0; 512];
    let mut slots = [Slot::new(); 2];
    let mut c = Controller::new(
        Config {
            api: 3,
            ..Config::LINUX
        },
        &mut windows,
        &mut slots,
        &mut packets,
    )
    .unwrap();
    let sid = Session::new(1).unwrap();
    let stages = [
        Stage {
            topology: 1,
            island: true,
        },
        Stage {
            topology: 2,
            island: false,
        },
    ];
    let model = Model::Graph {
        stage: 0,
        register: Id::new(30, 31),
        deregister: Id::new(30, 32),
        id: 5,
    };
    let input = Input {
        media: Some(Media::standard(16_000, 16, 1).unwrap()),
        variable: true,
        ..Input::port(9)
    };
    c.start(&s).unwrap();
    s.run(async {
        let mut link = Port(&s);
        let mut client = c.bind(&mut link, |event| {
            if let Event::Detection(_, d) = event {
                println!(
                    "Detection {:?} at {:?}, metadata {:?}",
                    d.status, d.timestamp, d.data
                );
            }
        });
        client
            .execute(&s, sid, Command::Open(Open::Stages(&stages)))
            .await
            .unwrap();
        client.connect(&s, sid, input).await.unwrap();
        client.load(&s, sid, 0, model, &[17; 512]).await.unwrap();
        client.lookahead(&s, sid, Lab::LINUX).await.unwrap();
        client.execute(&s, sid, Command::Map(1)).await.unwrap();
        client.execute(&s, sid, Command::Start).await.unwrap();
        s.with_device(|m, _| {
            m.audio(
                sid,
                Audio {
                    bytes: vec![0x22; 320],
                    offset: 32,
                    ..Audio::default()
                },
            );
            m.detect(sid, 147, &[90]);
        });
        client.step(&s).unwrap();
        let ticket = client
            .try_read(&s, sid, Block::prefix(1, 640))
            .unwrap()
            .unwrap();
        client.wait_read(&s, ticket).await.unwrap();
        let mut samples = [0; 640];
        let n = client.controller().copy(ticket, &mut samples).unwrap();
        assert_eq!(&samples[..n], &[0x22; 320]);
        println!("Captured {} synthetic mono frames", n / 2);
        client.release(ticket).unwrap();
        client.shutdown(&s, sid).await.unwrap();
    });
    c.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.session(sid).clean()));
}
