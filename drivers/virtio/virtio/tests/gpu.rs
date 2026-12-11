//! virtio-gpu against the model: probe, the 2D command set end to end
//! (display info, EDID, resource, backing, scanout, transfer, flush with the
//! framebuffer checked), fences, the cursor queue, error responses, display
//! events.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use virtio::Error;
use virtio::gpu::wire::{
    self as gw, Command, CursorPos, FORMAT_B8G8R8X8_UNORM, MEM_ENTRY_LEN, Rect, Response,
};
use virtio::gpu::{self, CmdBuf, Fences, GpuDevice, GpuFeatures, Transfer, cursor};
use virtio::pci::Isr;
use virtio::ring::Virtqueue;
use virtio_model::{Backend, Fault, GpuState, ModelConfig};

/// A gpu brought up with its control and cursor queues live.
struct GpuWorld {
    sim: S,
    ctrl: Ctrl,
    dev: GpuDevice,
    cq: SplitQ,
    cursor: SplitQ,
    cmds: Dma,
    fences: Fences,
    next: u32,
}

impl GpuWorld {
    fn new(cfg: ModelConfig) -> Self {
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, Backend::Gpu);
        let cq = split_queue(&sim, &ctrl, gpu::CTRL_QUEUE, 64);
        let cursor = split_queue(&sim, &ctrl, gpu::CURSOR_QUEUE, 16);
        setup(&sim, &mut ctrl, &cq).expect("setup ctrl");
        setup(&sim, &mut ctrl, &cursor).expect("setup cursor");
        let dev = GpuDevice::identify(&ctrl).expect("gpu probe");
        go_live(&sim, &mut ctrl, &[gpu::CTRL_QUEUE, gpu::CURSOR_QUEUE]);
        let cmds = sim.alloc(CmdBuf::LEN, 64);
        Self {
            sim,
            ctrl,
            dev,
            cq,
            cursor,
            cmds,
            fences: Fences::new(),
            next: 1,
        }
    }

    fn exec(&mut self, xfer: &Transfer<'_>) -> Result<gw::CtrlHdr, Error> {
        let token = self.next;
        self.next += 1;
        let t = *self.ctrl.timeouts();
        self.sim.run(gpu::exec(
            &self.sim,
            &mut self.cq,
            &CmdBuf { offset: 0 },
            &mut self.cmds,
            xfer,
            token,
            &t,
        ))
    }

    fn cmd(&mut self, cmd: Command) -> Result<gw::CtrlHdr, Error> {
        self.exec(&Transfer::new(cmd))
    }

    /// Create resource `id` of `w`x`h`, back it with `pixels` (split over
    /// two allocations to exercise several memory entries), return the
    /// backing buffers.
    fn resource_with_backing(&mut self, id: u32, w: u32, h: u32, pixels: &[u8]) -> Vec<Dma> {
        self.cmd(Command::ResourceCreate2d {
            resource_id: id,
            format: FORMAT_B8G8R8X8_UNORM,
            width: w,
            height: h,
        })
        .expect("create");
        let half = pixels.len() / 2;
        let mut a = self.sim.alloc(half, 4096);
        let mut b = self.sim.alloc(pixels.len() - half, 4096);
        a.write_bytes(0, &pixels[..half]);
        b.write_bytes(0, &pixels[half..]);
        // As DRM would map the backing pages.
        a.sync_for_device(0, half);
        b.sync_for_device(0, pixels.len() - half);
        let segs = [
            Segment::new(a.bus_addr(), half as u32),
            Segment::new(b.bus_addr(), (pixels.len() - half) as u32),
        ];
        let mut ents = [0u8; 2 * MEM_ENTRY_LEN];
        assert_eq!(
            gpu::encode_mem_entries(&segs, &mut ents),
            Ok(2 * MEM_ENTRY_LEN)
        );
        let mut eb = self.sim.alloc(ents.len(), 16);
        eb.write_bytes(0, &ents);
        eb.sync_for_device(0, ents.len());
        let data = [Segment::new(eb.bus_addr(), ents.len() as u32)];
        self.exec(&Transfer::with_data(
            Command::ResourceAttachBacking {
                resource_id: id,
                nr_entries: 2,
            },
            &data,
        ))
        .expect("attach backing");
        vec![a, b, eb]
    }
}

fn pixels(w: u32, h: u32, seed: u32) -> Vec<u8> {
    pattern(seed, (w * h * gw::BYTES_PER_PIXEL) as usize)
}

#[test]
fn probe_reads_scanouts_and_edid_feature() {
    let w = GpuWorld::new(ModelConfig::gpu());
    assert_eq!(w.dev.num_scanouts(), 1);
    assert_eq!(w.dev.num_capsets(), 0);
    assert!(w.dev.has_edid());
    assert_eq!(w.dev.blob_alignment(), 0);
    assert!(w.dev.features().contains(GpuFeatures::EDID));
    assert_eq!(w.dev.check_scanout(0), Ok(()));
    assert!(w.dev.check_scanout(1).is_err());
    // Without EDID offered, has_edid is false.
    let mut cfg = ModelConfig::gpu();
    cfg.device_features = cfg.device_features.without(GpuFeatures::EDID.into());
    cfg.gpu.num_scanouts = 3;
    let w = GpuWorld::new(cfg);
    assert!(!w.dev.has_edid());
    assert_eq!(w.dev.num_scanouts(), 3);
}

#[test]
fn display_info_and_edid() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    let r = w.cmd(Command::GetDisplayInfo).unwrap();
    assert_eq!(r.response(), Response::OkDisplayInfo);
    let info = CmdBuf { offset: 0 }.display_info(&w.cmds);
    let on: Vec<_> = info.enabled().collect();
    assert_eq!(on.len(), 1);
    assert_eq!(on[0].0, 0);
    assert_eq!(on[0].1.r, Rect::new(0, 0, 1024, 768));
    let r = w.cmd(Command::GetEdid { scanout: 0 }).unwrap();
    assert_eq!(r.response(), Response::OkEdid);
    let mut edid = [0u8; gw::EDID_MAX];
    let n = CmdBuf { offset: 0 }.edid(&w.cmds, &mut edid);
    assert_eq!(n, 128);
    assert_eq!(edid[..128], GpuState::edid());
    assert_eq!(
        edid[..128].iter().fold(0u8, |a, b| a.wrapping_add(*b)),
        0,
        "checksum"
    );
}

#[test]
fn framebuffer_roundtrip_through_transfer_and_flush() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    let (wd, ht) = (64, 32);
    let px = pixels(wd, ht, 7);
    let _keep = w.resource_with_backing(1, wd, ht, &px);
    w.sim.with_device(|m, _| {
        let r = &m.gpu().resources[&1];
        assert_eq!(r.backing.len(), 2);
        assert_eq!(
            (r.width, r.height, r.format),
            (wd, ht, FORMAT_B8G8R8X8_UNORM)
        );
    });
    let full = Rect::new(0, 0, wd, ht);
    w.cmd(Command::SetScanout {
        r: full,
        scanout_id: 0,
        resource_id: 1,
    })
    .unwrap();
    w.cmd(Command::TransferToHost2d {
        r: full,
        offset: 0,
        resource_id: 1,
    })
    .unwrap();
    // Not on screen until flushed.
    w.sim
        .with_device(|m, _| assert!(m.gpu().scanouts[0].fb.iter().all(|b| *b == 0)));
    w.cmd(Command::ResourceFlush {
        r: full,
        resource_id: 1,
    })
    .unwrap();
    w.sim.with_device(|m, _| {
        let s = &m.gpu().scanouts[0];
        assert_eq!(s.resource_id, 1);
        assert_eq!(s.flushes, 1);
        assert_eq!(s.fb, px);
    });
    // Disable the scanout, detach and unref.
    w.cmd(Command::SetScanout {
        r: Rect::default(),
        scanout_id: 0,
        resource_id: 0,
    })
    .unwrap();
    w.cmd(Command::ResourceDetachBacking { resource_id: 1 })
        .unwrap();
    // Transfer without backing is an error.
    assert_eq!(
        w.cmd(Command::TransferToHost2d {
            r: full,
            offset: 0,
            resource_id: 1,
        }),
        Err(Error::Device(virtio::error::Fault::Gpu {
            command: gw::CMD_TRANSFER_TO_HOST_2D,
            response: Response::ErrUnspec
        }))
    );
    w.cmd(Command::ResourceUnref { resource_id: 1 }).unwrap();
    w.sim
        .with_device(|m, _| assert!(m.gpu().resources.is_empty()));
}

#[test]
fn fenced_commands_signal_in_order() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    let px = pixels(16, 16, 3);
    let _keep = w.resource_with_backing(5, 16, 16, &px);
    let r = Rect::new(0, 0, 16, 16);
    let xfer = Transfer::new(Command::TransferToHost2d {
        r,
        offset: 0,
        resource_id: 5,
    })
    .fenced(&mut w.fences);
    assert_eq!(xfer.hdr.fence_id, 1);
    let resp = w.exec(&xfer).unwrap();
    assert!(resp.fenced());
    assert_eq!(resp.fence_id, 1);
    assert!(!w.fences.signalled(1));
    w.fences.process(&resp);
    assert!(w.fences.signalled(1));
    let xfer = Transfer::new(Command::ResourceFlush { r, resource_id: 5 }).fenced(&mut w.fences);
    let resp = w.exec(&xfer).unwrap();
    w.fences.process(&resp);
    assert_eq!((w.fences.current(), w.fences.last_signalled()), (2, 2));
    // Unfenced command: response not fenced, nothing changes.
    let resp = w.cmd(Command::GetDisplayInfo).unwrap();
    assert!(!resp.fenced());
    w.fences.process(&resp);
    assert_eq!(w.fences.last_signalled(), 2);
    w.sim
        .with_device(|m, _| assert_eq!(m.gpu().fences, vec![1, 2]));
}

#[test]
fn cursor_queue_update_and_move() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    let mut buf = w.sim.alloc(2 * gw::UPDATE_CURSOR_LEN, 64);
    let pos = CursorPos {
        scanout_id: 0,
        x: 10,
        y: 20,
    };
    let up = cursor::update(pos, 9, 2, 3);
    cursor::submit(&mut w.cursor, &w.sim, &mut buf, 0, &up, 100).unwrap();
    w.cursor.kick(&w.sim);
    w.sim.tick();
    assert_eq!(w.cursor.poll_used(&w.sim).map(|u| u.token), Some(100));
    w.sim
        .with_device(|m, _| assert_eq!(m.gpu().cursor, Some(up)));
    let mv = cursor::move_to(CursorPos {
        scanout_id: 0,
        x: 11,
        y: 21,
    });
    cursor::submit(
        &mut w.cursor,
        &w.sim,
        &mut buf,
        gw::UPDATE_CURSOR_LEN,
        &mv,
        101,
    )
    .unwrap();
    w.cursor.kick(&w.sim);
    w.sim.tick();
    let u = w.cursor.poll_used(&w.sim).unwrap();
    assert_eq!(
        (u.token, u.len),
        (101, 0),
        "cursor commands get no response"
    );
    w.sim.with_device(|m, _| {
        let c = m.gpu().cursor.unwrap();
        assert_eq!(c.hdr.type_, gw::CMD_MOVE_CURSOR);
        assert_eq!((c.pos.x, c.pos.y), (11, 21));
    });
    // Too small a buffer is refused before touching the ring.
    let mut small = w.sim.alloc(8, 8);
    assert!(cursor::submit(&mut w.cursor, &w.sim, &mut small, 0, &mv, 102).is_err());
}

#[test]
fn error_responses_map_to_gpu_errors() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    assert_eq!(
        w.cmd(Command::GetEdid { scanout: 4 }),
        Err(Error::Device(virtio::error::Fault::Gpu {
            command: gw::CMD_GET_EDID,
            response: Response::ErrInvalidScanoutId
        }))
    );
    assert_eq!(
        w.cmd(Command::ResourceFlush {
            r: Rect::new(0, 0, 1, 1),
            resource_id: 77
        }),
        Err(Error::Device(virtio::error::Fault::Gpu {
            command: gw::CMD_RESOURCE_FLUSH,
            response: Response::ErrInvalidResourceId
        }))
    );
    assert_eq!(
        w.cmd(Command::ResourceCreate2d {
            resource_id: 2,
            format: 999,
            width: 4,
            height: 4
        }),
        Err(Error::Device(virtio::error::Fault::Gpu {
            command: gw::CMD_RESOURCE_CREATE_2D,
            response: Response::ErrInvalidParameter
        }))
    );
    // Resource id 0 is invalid; a duplicate id too.
    assert!(
        w.cmd(Command::ResourceCreate2d {
            resource_id: 0,
            format: FORMAT_B8G8R8X8_UNORM,
            width: 4,
            height: 4
        })
        .is_err()
    );
    w.sim.with_device(|m, _| m.inject(Fault::GpuError));
    let r = w.cmd(Command::GetDisplayInfo);
    assert_eq!(
        r,
        Err(Error::Device(virtio::error::Fault::Gpu {
            command: gw::CMD_GET_DISPLAY_INFO,
            response: Response::ErrUnspec
        }))
    );
    // check_response classifies the header the dequeue loop sees.
    let resp = CmdBuf { offset: 0 }.response(&w.cmds);
    assert!(gpu::check_response(&Command::GetDisplayInfo, &resp).is_err());
    // The next command works again.
    assert!(w.cmd(Command::GetDisplayInfo).is_ok());
    let errors = w.sim.with_device(|m, _| m.gpu().errors);
    assert_eq!(errors, 5);
}

#[test]
fn display_event_raises_config_change_and_is_cleared() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    assert_eq!(w.dev.config_changed(&w.ctrl), Ok(false));
    w.sim.with_device(|m, _| m.gpu_display_event());
    assert!(w.ctrl.irq_handle().take_irq().0.is_set(Isr::CONFIG));
    assert_eq!(w.dev.config_changed(&w.ctrl), Ok(true));
    w.sim
        .with_device(|m, _| assert_eq!(m.gpu().events_read, 0, "EVENTS_CLEAR written"));
    assert_eq!(w.dev.config_changed(&w.ctrl), Ok(false));
    // The driver re-reads the modes after the event.
    assert!(w.cmd(Command::GetDisplayInfo).is_ok());
    let _ = &mut w;
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    /// A transfer of any rectangle of a 24x16 resource copies exactly that
    /// rectangle of the backing (QEMU's `offset + stride * row` rule) and
    /// nothing else.
    #[test]
    fn transfer_copies_exactly_the_rectangle(x in 0u32..24, y in 0u32..16, wd in 1u32..=24, ht in 1u32..=16, seed: u32) {
        let (rw, rh) = (24u32, 16u32);
        let wd = wd.min(rw - x);
        let ht = ht.min(rh - y);
        let mut w = GpuWorld::new(ModelConfig::gpu());
        let px = pixels(rw, rh, seed);
        let _keep = w.resource_with_backing(3, rw, rh, &px);
        let stride = (rw * 4) as usize;
        let offset = (y as usize * stride + x as usize * 4) as u64;
        w.cmd(Command::TransferToHost2d { r: Rect::new(x, y, wd, ht), offset, resource_id: 3 }).unwrap();
        let host = w.sim.with_device(|m, _| m.gpu().resources[&3].pixels.clone());
        for row in 0..rh as usize {
            for col in 0..rw as usize {
                let i = row * stride + col * 4;
                let inside = col >= x as usize && col < (x + wd) as usize
                    && row >= y as usize && row < (y + ht) as usize;
                let want = if inside { &px[i..i + 4] } else { &[0u8; 4][..] };
                prop_assert_eq!(&host[i..i + 4], want, "pixel ({}, {})", col, row);
            }
        }
    }
}

/// `probe`'s auditors over the gpu's bring-up, display info and EDID (read
/// back through `CmdBuf`), a resource with backing through transfer and
/// flush, fenced commands, and the cursor queue.
#[test]
fn gpu_bring_up_and_2d_pipeline_pass_the_fence_and_sync_audits() {
    let mut w = GpuWorld::new(ModelConfig::gpu());
    w.cmd(Command::GetDisplayInfo).unwrap();
    let info = CmdBuf { offset: 0 }.display_info(&w.cmds);
    assert_eq!(info.enabled().count(), 1);
    w.cmd(Command::GetEdid { scanout: 0 }).unwrap();
    let mut edid = [0u8; gw::EDID_MAX];
    assert_eq!(CmdBuf { offset: 0 }.edid(&w.cmds, &mut edid), 128);
    let (wd, ht) = (32, 16);
    let _keep = w.resource_with_backing(1, wd, ht, &pixels(wd, ht, 7));
    let full = Rect::new(0, 0, wd, ht);
    w.cmd(Command::SetScanout {
        r: full,
        scanout_id: 0,
        resource_id: 1,
    })
    .unwrap();
    let xfer = Transfer::new(Command::TransferToHost2d {
        r: full,
        offset: 0,
        resource_id: 1,
    })
    .fenced(&mut w.fences);
    let resp = w.exec(&xfer).unwrap();
    w.fences.process(&resp);
    w.cmd(Command::ResourceFlush {
        r: full,
        resource_id: 1,
    })
    .unwrap();
    let mut buf = w.sim.alloc(gw::UPDATE_CURSOR_LEN, 64);
    let up = cursor::update(
        CursorPos {
            scanout_id: 0,
            x: 10,
            y: 20,
        },
        1,
        2,
        3,
    );
    cursor::submit(&mut w.cursor, &w.sim, &mut buf, 0, &up, 100).unwrap();
    w.cursor.kick(&w.sim);
    w.sim.tick();
    assert!(w.cursor.poll_used(&w.sim).is_some());
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
