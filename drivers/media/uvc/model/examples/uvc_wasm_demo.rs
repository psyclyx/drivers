//! The USB core, the UVC driver and the camera model compiled to
//! WebAssembly.
//!
//! ```text
//! cargo build -p halos-uvc-model --example uvc_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/uvc_wasm_demo.wasm
//! ```
//!
//! Plugs a high-speed camera into root port 1, enumerates and configures
//! it (`halos-usb`), attaches the video function (`uvc_probe`), reads the
//! controls' capabilities, negotiates 320x240 YUYV, starts the stream on
//! the isochronous altsetting it needs and captures three frames.

use hw::DmaBuffer;
use usb::config::Configuration;
use usb::enumerate::{self, Connect};
use usb::host::HostController;
use usb::hub::Hub;
use usb_model::ModelHost;
use uvc::wire::request::{Query, pu};
use uvc::{
    Bus, Capture, Config, Controller, Event, FormatRequest, FourCc, FrameBuffer, ReassemblyParams,
    Streaming,
};
use uvc_model::{ModelConfig, PROCESSING_ID, camera, frame_bytes};

fn main() {
    let (sim, mut host) = ModelHost::world(usb_model::ModelConfig::default());
    let model = ModelConfig::new();
    host.with(|m, _| m.attach(1, camera(model.clone())));
    let ucfg = usb::Config::LINUX;
    let mut scratch = sim.alloc(4096, 64);
    let mut root = Hub::root(&host);
    sim.run(root.activate(&mut host, &sim, &ucfg, &mut scratch))
        .expect("activate");
    let ev = sim
        .run(root.port_event(&mut host, &sim, &ucfg, &mut scratch, 1, true))
        .expect("port event");
    let Connect::Device(mut dev) = sim
        .run(enumerate::port_connect(
            &mut root,
            &mut host,
            &sim,
            &ucfg,
            &mut scratch,
            1,
            ev.status,
            ev.change,
        ))
        .expect("connect")
    else {
        panic!("no device")
    };
    let config: Configuration<16, 32, 2048> = sim
        .run(enumerate::configure(
            &mut host,
            &sim,
            &ucfg,
            &mut dev,
            &mut scratch,
        ))
        .expect("configure");
    println!(
        "device {:04x}:{:04x} at {:?} speed, configuration {}",
        dev.descriptor.vendor_id, dev.descriptor.product_id, dev.speed, dev.configuration
    );
    let cfg = Config::for_function(&dev, &config, 0).expect("uvc_ids binds");
    let mut cam = Controller::attach(&config, &dev, cfg, 0).expect("attach");
    let mut s: Streaming = cam.streaming(&config, 0).expect("streaming interface");
    println!(
        "UVC {:x}.{:02x}: {} entities, {} controls, {} formats",
        cam.function().uvc_version >> 8,
        cam.function().uvc_version & 0xff,
        cam.function().entities().len(),
        cam.controls().all().len(),
        s.formats().len()
    );
    for (i, f) in s.formats().iter().enumerate() {
        let sizes: Vec<String> = s
            .frames_of(i)
            .iter()
            .map(|fr| format!("{}x{}", fr.width, fr.height))
            .collect();
        println!("  format {} {:?}: {}", f.index, f.fourcc, sizes.join(" "));
    }
    let mut alts = [0u8; 32];
    let mut ctl = sim.alloc(64, 64);
    let mut bus = Bus {
        host: &mut host,
        hal: &sim,
        usb: &ucfg,
        dev: &dev,
        config: &config,
        alts: &mut alts,
        scratch: &mut ctl,
    };
    sim.run(cam.init_controls(&mut bus)).expect("controls");
    let b = sim
        .run(cam.get(&mut bus, PROCESSING_ID, pu::BRIGHTNESS, Query::GetCur))
        .expect("brightness");
    println!("brightness {}", b.as_i32());
    sim.run(cam.video_init(&mut bus, &mut s))
        .expect("video init");
    let n = sim
        .run(cam.set_format(
            &mut bus,
            &mut s,
            FormatRequest {
                fourcc: FourCc::YUYV,
                width: 320,
                height: 240,
            },
        ))
        .expect("format");
    println!(
        "negotiated {:?} {}x{}, {} bytes per frame, {} bytes per microframe",
        n.fourcc, n.width, n.height, n.size_image, n.ctrl.max_payload_transfer_size
    );
    let started = sim.run(cam.start(&mut bus, &mut s)).expect("start");
    println!("streaming: {:?}", started.transport);
    let slot = started.transport.slot_bytes() as usize;
    let xfer = sim.alloc(slot * 32, 64);
    let params = ReassemblyParams::for_stream(&started, cfg.quirks(), cfg.nodrop);
    let mut cap: Capture<_, 2> = Capture::new(&started, dev.handle, xfer, params).expect("capture");
    let mut frames = vec![vec![0u8; started.max_frame_size as usize]; 2];
    for id in 0..2 {
        cap.queue(FrameBuffer {
            id,
            len: started.max_frame_size,
        })
        .expect("queue");
    }
    let mut got = 0;
    while got < 3 {
        cap.fill(&mut host, &sim).expect("fill");
        sim.advance(core::time::Duration::from_micros(125));
        host.poll(&sim);
        while let Some(c) = host.take_completion(dev.handle, cap.endpoint()) {
            let Some(done) = cap.complete(&sim, &c) else {
                continue;
            };
            for e in done.events.as_slice() {
                match *e {
                    Event::Copy {
                        buffer,
                        offset,
                        src,
                        len,
                    } => cap.buffer().read_bytes(
                        src as usize,
                        &mut frames[buffer as usize][offset as usize..(offset + len) as usize],
                    ),
                    Event::Frame(f) => {
                        let ok = frames[f.buffer as usize][..f.bytes as usize]
                            == frame_bytes(&model, 1, 2, f.sequence)[..];
                        println!(
                            "frame {}: {} bytes, error {}, matches the camera: {ok}",
                            f.sequence, f.bytes, f.error
                        );
                        got += 1;
                        let _ = cap.queue(FrameBuffer {
                            id: f.buffer,
                            len: started.max_frame_size,
                        });
                    }
                    Event::Requeued { .. } => {}
                }
            }
            cap.release(done.slot);
        }
    }
    let mut bus = Bus {
        host: &mut host,
        hal: &sim,
        usb: &ucfg,
        dev: &dev,
        config: &config,
        alts: &mut alts,
        scratch: &mut ctl,
    };
    sim.run(cam.stop(&mut bus, &mut s, &started)).expect("stop");
    println!("stopped");
}
