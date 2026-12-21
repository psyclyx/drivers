//! Simulated LPASS services using the clock provider, codec DMA,
//! common object postprocessors and independent playback/capture rings.
use bolero::Dma;
use q6::{
    Direction, adm,
    afe::{CodecDma, Data, Media},
    asm::{self, Boundary, Performance, Start},
    pcm,
};
use q6audio::{Controller, FrontEnd, Processor, Stream};
use q6audio_model::{Model, Port};
use sim::{Sim, SimDma};
type Client<'a, 'b, 'c> = q6audio::Client<'a, 'b, Port<'c>>;

pub(super) struct Route {
    fe: FrontEnd,
    copp: Processor,
    ring: Stream<SimDma<Model>, 2>,
    session: u16,
    path: adm::Path,
}
impl Route {
    pub(super) fn open(
        s: &Sim<Model>,
        c: &mut Client<'_, '_, '_>,
        group: CodecDma,
        dma: Dma,
        session: u8,
        path: adm::Path,
    ) -> Self {
        let port = group.port().unwrap();
        let media = Media {
            rate: dma.rate(),
            bits: u16::from(dma.width()),
            channels: u16::from(dma.channels()),
            data: Data::Pcm,
        };
        let mut fe = FrontEnd::new(port);
        s.run(fe.codec_dma(s, c, media, dma.mask(), 1)).unwrap();
        s.run(fe.start(s, c)).unwrap();
        let mut copp = Processor::new(port);
        let fmt = pcm::Format {
            rate: media.rate,
            channels: pcm::Channels::standard(dma.channels(), false).unwrap(),
            bits: media.bits,
            word: if media.bits == 24 { 32 } else { media.bits },
            big_endian: false,
            mode: pcm::Mode::Default,
        };
        let wire = adm::Endpoint {
            port,
            rate: fmt.rate,
            bits: fmt.bits,
            channels: fmt.channels,
        };
        let params = adm::Open::single(
            adm::Version::for_api(c.channel().firmware().adm, false),
            path,
            Performance::LowLatency,
            0,
            wire,
        );
        let dev = s.run(copp.open(s, c, params)).unwrap();
        let id = asm::Stream::new(session, 1).unwrap();
        let direction = path.direction();
        let mut ring = Stream::<_, 2>::new(s.alloc(4096, 4096), id, direction, 192).unwrap();
        let open = asm::Open::pcm(
            id,
            direction,
            Performance::LowLatency,
            asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
            pcm::Version::V5,
            fmt.bits,
        );
        s.run(ring.pcm(s, c, open, fmt)).unwrap();
        let session = u16::from(session);
        s.run(c.route(s, path.matrix(), session, &[&copp])).unwrap();
        s.with_device(|m, _| {
            let encoded = &m.configured[&port.id()];
            assert_eq!(&encoded[4..8], &dma.rate().to_le_bytes());
            assert_eq!(
                &encoded[8..16],
                &[dma.width(), 0, 0, 0, dma.channels(), 0, dma.mask(), 0]
            );
            assert!(m.running.contains(&port.id()));
            assert_eq!(&m.routes[&(path.matrix() as u32, session)], &[dev.id()]);
        });
        s.run(ring.control().run(s, c, Start::Immediate)).unwrap();
        Self {
            fe,
            copp,
            ring,
            session,
            path,
        }
    }
    pub(super) fn transfer(&mut self, s: &Sim<Model>, c: &mut Client<'_, '_, '_>) {
        let samples = core::array::from_fn::<u8, 192, _>(|i| u8::try_from(i).unwrap());
        let offset = s.with_device(|m, _| m.output.len());
        let tag = match self.path.direction() {
            Direction::Capture => {
                s.with_device(|m, _| m.input.extend(samples));
                self.ring.try_read(s, c)
            }
            Direction::Playback => self.ring.try_write(s, c, &samples, Boundary::PCM),
        }
        .unwrap()
        .unwrap();
        let notice = c.receive(s).unwrap().unwrap();
        let period = self
            .ring
            .complete(s, c.checked(s).unwrap(), notice)
            .unwrap()
            .unwrap();
        assert_eq!((period.status, period.tag, period.bytes), (0, tag, 192));
        match self.path.direction() {
            Direction::Capture => {
                let mut captured = [0; 192];
                self.ring.copy(tag, 0, &mut captured).unwrap();
                assert_eq!(captured, samples);
                self.ring.release(tag).unwrap();
            }
            Direction::Playback => s.with_device(|m, _| assert_eq!(m.output[offset..], samples)),
        }
    }
    pub(super) fn close(mut self, s: &Sim<Model>, c: &mut Client<'_, '_, '_>) {
        if self.path.direction() == Direction::Playback {
            s.run(self.ring.control().drain(s, c, false)).unwrap();
        }
        s.run(c.route(s, self.path.matrix(), self.session, &[]))
            .unwrap();
        s.run(self.ring.close(s, c)).unwrap();
        s.run(self.copp.close(s, c)).unwrap();
        s.run(self.fe.stop(s, c)).unwrap();
        assert!(self.ring.into_buffer().is_ok());
    }
    pub(super) fn interrupt(&mut self, s: &Sim<Model>, c: &mut Client<'_, '_, '_>) {
        s.with_device(|m, _| m.config().hold_data = true);
        self.ring.try_read(s, c).unwrap().unwrap();
        assert_eq!(s.with_device(|m, _| m.held()), 1);
    }
    pub(super) fn pinned(&mut self, s: &Sim<Model>, c: &Controller<'_>) {
        assert!(self.ring.recover(s, c).is_err());
        assert!(self.copp.after_reset(s, c).is_err());
        assert!(self.fe.after_reset(s, c).is_err());
    }
    pub(super) fn reclaim(mut self, s: &Sim<Model>, c: &Controller<'_>) {
        self.ring.recover(s, c).unwrap();
        self.copp.after_reset(s, c).unwrap();
        self.fe.after_reset(s, c).unwrap();
        assert!(self.ring.into_buffer().is_ok());
    }
}
