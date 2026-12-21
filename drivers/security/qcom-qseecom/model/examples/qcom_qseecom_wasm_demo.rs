//! Exchange a synthetic application command with an intervening listener.
use qcom_qseecom::{Application, Config, Controller, Event, Method, Ownership, Profile, Server};
use qcom_qseecom_model::{Model, Step};
use qtee::app::{Format, Listener, Width};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut fw = Model::new(&h);
    fw.firmware.apps.insert(b"source".to_vec(), 73);
    let mut servers = [Server::new(11, 64)];
    let mut apps = [Application::new(Profile {
        name: b"source",
        width: Width::Bits64,
        ownership: Ownership::Resident,
        methods: &[Method {
            opcode: 1,
            request: 4,
            response: 4,
            format: Format::Padded,
        }],
    })];
    let mut c =
        Controller::new(h.alloc(512, 64), &mut apps, &mut servers, Config::kernel(3)).unwrap();
    let l = Listener {
        blocked: false,
        context: 40,
        id: 11,
    };
    h.run(async {
        c.start(&mut fw, &h).await.unwrap();
        c.register(&mut fw, &h, 11).await.unwrap();
        let Event::Opened(app) = c.open(&mut fw, &h, b"source").await.unwrap() else {
            panic!()
        };
        fw.firmware.script.extend([
            Step::Listener(l, b"time".to_vec()),
            Step::Output(7u32.to_le_bytes().into()),
        ]);
        assert_eq!(
            c.send(&mut fw, &h, app, 1, &[]).await.unwrap(),
            Event::Listener(l)
        );
        let mut msg = [0; 64];
        c.listener(&mut msg).unwrap();
        assert_eq!(&msg[..4], b"time");
        assert_eq!(
            c.answer(&mut fw, &h, Some(&[7])).await.unwrap(),
            Event::Response(4)
        );
        let mut bytes = [0; 4];
        c.response(&mut bytes).unwrap();
        println!("Kernel reply {}", u32::from_le_bytes(bytes));
        c.close(&mut fw, &h, app).await.unwrap();
        c.deregister(&mut fw, &h, 11).await.unwrap();
        c.stop(&h).unwrap();
    });
}
