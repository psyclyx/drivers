//! Synthetic DSP and TPU exchanges on independent mailbox apertures.
use gcip::kci::{self, Request};
use gcip_mailbox::{Config, Controller, Port};
use gcip_mailbox_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn main() {
    for config in [Config::dsp_kci(), Config::tpu_kci()] {
        let s = Sim::new(Model::new(ModelConfig::new(config.port)), DMA_BASE);
        let d = s.alloc(config.layout(1).unwrap().bytes(), 64);
        s.with_device(|m, _| m.map(&d));
        let mut mailbox = Controller::<_, _, 1>::new(s.mmio(), d, config).unwrap();
        mailbox.start(&s).unwrap();
        let version = if config.port == Port::DspKci {
            kci::DSP_VERSION
        } else {
            0
        };
        mailbox.issue(&s, Request::Exchange(version)).unwrap();
        let request = kci::Response {
            sequence: kci::REVERSE + 2,
            code: 3,
            argument: 1,
            value: 0x0003_0002,
        };
        s.with_device(|m, cx| m.reverse(cx, request));
        let mut vote = None;
        let status = s
            .run(mailbox.finish_control(&s, |r| vote = r.qos()))
            .unwrap();
        gcip_mailbox::success(status).unwrap();
        let info = mailbox.firmware_info(&s).unwrap();
        let status = s
            .run(mailbox.control(&s, Request::Shutdown, |_| {}))
            .unwrap();
        gcip_mailbox::success(status).unwrap();
        mailbox.stop(&s).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.violation(), None);
            assert_eq!(m.commands().len(), 3);
            println!(
                "{:?} firmware change {}, bus request {:?}, {} packets",
                config.port,
                info.change,
                vote.unwrap(),
                m.commands().len()
            );
        });
    }
}
