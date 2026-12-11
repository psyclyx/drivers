//! Properties over the whole driver: probing is total on corrupted
//! descriptor sets, and a playback stream delivers exactly the frames
//! the application committed, in order, whatever the ring size, queue
//! depth and commit pattern.

mod common;

use core::time::Duration;

use common::*;
use proptest::prelude::*;
use pure_hw::DmaBuffer;
use pure_usb::config::{Configuration, ParseContext};
use pure_usb::host::HostController;
use pure_usb::wire::ch9::Speed;
use pure_usb_audio::wire::stream::MAX_NR_RATES;
use pure_usb_audio::{
    AudioFunction, AudioQuirks, DeviceInfo, Direction, FrameRing, PcmFormats, Playback, Request,
    UsbId,
};
use pure_usb_model::audio::{Uac1Speaker, Uac2Interface};

fn blobs() -> [(Vec<u8>, Speed); 2] {
    [
        (Uac1Speaker::device().config_descriptor(), Speed::Full),
        (Uac2Interface::device().config_descriptor(), Speed::High),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 512, ..ProptestConfig::default() })]

    /// Corrupting any bytes of a real descriptor set never panics the
    /// configuration parser or the function probe, and what the probe
    /// accepts is self-consistent.
    #[test]
    fn probe_total_on_corruption(which: bool, edits in proptest::collection::vec((any::<usize>(), any::<u8>()), 1..12)) {
        let (mut blob, speed) = blobs()[usize::from(which)].clone();
        for (i, b) in edits {
            let n = blob.len();
            // Keep the configuration header plausible half of the time so
            // the interesting parts get corrupted too.
            let at = if i % 2 == 0 { 9 + i % (n - 9) } else { i % n };
            blob[at] = b;
        }
        let ctx = ParseContext::new(speed, 0x0200);
        let Ok(config) = Configuration::<8, 16>::parse(&blob[..], blob.len(), ctx) else { return Ok(()); };
        let info = DeviceInfo { speed, id: UsbId::new(0x1234, 0x5678), quirks: AudioQuirks::NONE };
        if let Ok(f) = AudioFunction::probe(&config, &blob[..], info, 0) {
            prop_assert!(!f.formats().is_empty());
            for fmt in f.formats() {
                prop_assert!(fmt.channels >= 1);
                prop_assert_eq!(fmt.ep_attr & 3, 1);
                prop_assert_eq!(fmt.direction == Direction::Capture, fmt.endpoint & 0x80 != 0);
                prop_assert!(f.streaming_interfaces().contains(&fmt.interface));
                prop_assert!(fmt.rates.count() <= MAX_NR_RATES);
                if !fmt.rates_pending { prop_assert!(!fmt.rates.is_empty()); }
            }
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    /// UAC1 playback: the bytes the device receives are exactly the bytes
    /// the application wrote, in order, one 48-frame packet per frame,
    /// for any ring length (a multiple of the frame), queue depth and
    /// commit chunking.
    #[test]
    fn playback_delivers_committed_frames(ring_frames in 48u32..700, depth in 1u16..10, chunk in 1u32..200, ms in 10usize..60) {
        let mut w = uac1_world();
        let mut audio = w.probe(audio_config()).unwrap();
        let sim = w.sim.clone();
        sim.run(audio.bind(&mut w.bus())).unwrap();
        let o = sim.run(audio.open(&mut w.bus(), Request {
            direction: Direction::Playback, format: PcmFormats::S16_LE, rate: 48000, channels: 2,
        })).unwrap();
        let dev = w.dev();
        let ring_bytes = ring_frames as usize * 4;
        let guard = 192usize;
        let mut ring = w.alloc(ring_bytes + guard);
        let mut play = Playback::new(&o, dev.handle, FrameRing {
            base: ring.bus_addr(), bytes: ring_bytes as u32, guard: guard as u32,
        }, depth, 0).unwrap();
        let source: Vec<u8> = (0..ms * 192 + 4096).map(|i| (i ^ (i >> 8)) as u8).collect();
        let mut written = 0usize;
        let mut done_frames = 0usize;
        for _ in 0..ms {
            // Write at most `chunk` frames into free ring space.
            let busy = written - done_frames * 4;
            let free_frames = (ring_bytes - busy) / 4;
            let n = (free_frames as u32).min(chunk) as usize * 4;
            for i in 0..n {
                let off = (written + i) % ring_bytes;
                ring.write_bytes(off, &source[written + i..=written + i]);
                if off < guard { ring.write_bytes(ring_bytes + off, &source[written + i..=written + i]); }
            }
            written += n;
            play.commit((n / 4) as u32);
            play.fill(&mut w.host, &sim).unwrap();
            w.host.poll(&sim);
            while let Some(c) = w.host.take_completion(dev.handle, 0x01) {
                done_frames += play.complete(&c).unwrap().frames as usize;
            }
            w.advance(Duration::from_millis(1));
        }
        let got: Vec<u8> = w.speaker(|s| s.received.iter().flat_map(|p| p.data.clone()).collect());
        prop_assert_eq!(&got[..], &source[..got.len()]);
        prop_assert!(got.len().is_multiple_of(192));
        prop_assert_eq!(got.len(), done_frames * 4);
        prop_assert!(done_frames * 4 <= written);
    }
}
