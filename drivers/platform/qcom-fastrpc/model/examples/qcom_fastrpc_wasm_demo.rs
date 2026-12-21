//! Run a synthetic user-domain call over a simulated context bank.
use qcom_fastrpc::{
    Access, Attributes, Buffers, Config, Controller, Identity, Input, Method, Operation, Output,
    Record, Session, Slot, Space,
};
use qcom_fastrpc_model::{Model, ModelConfig, Port, ReplyMode};
use sim::{DMA_BASE, Sim};
fn main() {
    let space = Space::Bank(2);
    let s = Sim::new(
        Model::new(ModelConfig {
            space,
            replies: ReplyMode::Early,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut records = [Record::EMPTY; 4];
    let mut slots = [Slot::new(0, s.alloc(4096, 4096), &mut records)];
    let identity = Identity {
        client: 42,
        secondary: false,
        space,
        access: Access {
            static_process: true,
            ..Access::dynamic(Attributes(0))
        },
    };
    let mut sessions = [Session::new(identity)];
    let mut client = Controller::new(
        Buffers {
            slots: &mut slots,
            sessions: &mut sessions,
            regions: &mut [],
        },
        Config::LINUX,
    )
    .unwrap();
    client.start(&s).unwrap();
    let mut port = Port(&s);
    let inputs = [Input::Copy(b"echo")];
    let outputs = [Output::Copy(4)];
    for op in [
        Operation::Static {
            name: b"job",
            heap: None,
        },
        Operation::Invoke(Method::new(35, 4, &inputs, &outputs)),
        Operation::Release,
    ] {
        let t = client.begin(0, 13, op).unwrap();
        let result = s
            .run(client.wait(&mut port, &s, t))
            .unwrap()
            .result()
            .unwrap();
        println!("context {:#x} {result:?}", t.context().raw());
        if matches!(op, Operation::Invoke(_)) {
            let mut bytes = [0; 4];
            client.output(t, 0, &mut bytes).unwrap();
            assert_eq!(&bytes, b"echo");
            println!("result {}", core::str::from_utf8(&bytes).unwrap());
        }
        client.retire(t).unwrap();
    }
    client.stop(&s).unwrap();
}
