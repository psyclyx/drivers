//! Real PAS loader and MDT parser on the same synthetic DMA bus.
use super::*;
use qcom_pas::{Config as Profile, Controller as Loader, Ports, Signals, Stop};
use qcom_pas_model::{Firmware as Image, Model as Secure, Power as Proxy};
use scm::service::{PAS_AUTH_AND_RESET, Pas};

pub(super) struct Provider<'a> {
    pub(super) monitor: scm_model::Model,
    s: &'a World,
    loader: Loader<'a, SimDma<Model>>,
    secure: Secure<'a, Model>,
    plan: mdt::Plan<'a, 'a>,
    pub(super) power: Power,
    proxy: Proxy,
    signals: Signals,
}
impl<'a> Provider<'a> {
    pub(super) fn new(s: &'a World, image: &'a Image, slots: &'a mut [mdt::Segment<'a>]) -> Self {
        let cfg = Profile::firmware(Pas(77));
        let memory = qcom_pas::Buffers {
            image: s.alloc(4096, 4096),
            metadata: s.alloc(4096, 4096),
            assignment: None,
            extra: &mut [],
        };
        let plan = image.plan(memory.image.bus_addr().0, slots);
        Self {
            s,
            loader: Loader::new(memory, cfg).unwrap(),
            secure: Secure::new(s, cfg.pas, plan),
            plan,
            monitor: scm_model::Model::default(),
            power: Power::default(),
            proxy: Proxy::default(),
            signals: Signals::default(),
        }
    }
}
impl Resources for Provider<'_> {
    async fn change(&mut self, step: Step) -> core::result::Result<(), Kind> {
        self.power.change(step).await?;
        let mut ports = Ports {
            secure: &mut self.secure,
            power: &mut self.proxy,
            sideband: &mut self.signals,
        };
        match step {
            Step::Processor(Firmware::Boot) => self
                .loader
                .boot(&mut ports, self.s, self.plan)
                .await
                .map_err(|e| e.kind()),
            Step::Processor(Firmware::Shutdown) => self
                .loader
                .shutdown(&mut ports, self.s, Stop::Immediate)
                .await
                .map(|_| ())
                .map_err(|e| e.kind()),
            Step::Processor(_) => Err(Kind::Unsupported),
            Step::Protect(video) => video
                .protect(&mut self.monitor, self.s)
                .await
                .map_err(|e| e.kind()),
            _ => Ok(()),
        }?;
        self.s.with_device(|m, _| m.observe(step))
    }
}
#[test]
fn authenticate_before_controller_initialization_and_fail_closed() {
    for accept in [true, false] {
        let s = world();
        let image = Image::new(0, true, b"test", 60);
        let mut slots = [mdt::Segment::EMPTY];
        let mut p = Provider::new(&s, &image, &mut slots);
        if !accept {
            p.secure
                .inject(PAS_AUTH_AND_RESET, qcom_pas_model::Injection::Reject(2));
        }
        let mut scratch = [0; SCRATCH_WORDS];
        let mut c = open(&s, s.mmio(), &mut scratch).unwrap();
        let result = s.run(c.start(&s, &mut p));
        if accept {
            result.unwrap();
            assert_eq!(p.secure.state, qcom_pas_model::State::Started);
            assert_eq!(p.loader.state(), qcom_pas::State::Running);
            let id = start(&s, &mut c, encoder());
            finish(&s, &mut c, id);
        } else {
            assert!(matches!(result, Err(Error::Device(Fault::Power(_)))));
            assert!(s.with_device(|m, _| m.commands().is_empty()));
        }
        s.run(c.stop(&s, &mut p)).unwrap();
        assert_eq!(p.secure.state, qcom_pas_model::State::Idle);
        assert_eq!(p.power.calls.last(), Some(&Step::Bandwidth(0)));
        let memory = p.loader.into_buffers().ok().unwrap();
        assert_eq!(memory.image.read_u32_le(0), u32::from_le_bytes(*b"test"));
    }
}
