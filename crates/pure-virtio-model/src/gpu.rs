//! The virtio-gpu backend: resources with guest backing, scanouts with a
//! framebuffer, the cursor, display events. Decodes with
//! `pure_virtio::gpu::wire`; behaves like QEMU's `virtio-gpu-device`
//! (`hw/display/virtio-gpu.c`) for the 2D command set.

use std::collections::BTreeMap;

use pure_hw::BusAddr;
use pure_sim::Bus;
use pure_virtio::gpu::wire::{
    self as gw, BYTES_PER_PIXEL, Command, CtrlHdr, DisplayInfo, DisplayOne, EVENT_DISPLAY,
    MEM_ENTRY_LEN, MemEntry, Rect, UpdateCursor,
};

use crate::Chain;

/// Static virtio-gpu properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GpuConfig {
    /// `num_scanouts` (QEMU default 1).
    pub num_scanouts: u32,
    /// Width of every enabled scanout.
    pub width: u32,
    /// Height of every enabled scanout.
    pub height: u32,
    /// Answer `GET_EDID` (the device offers `VIRTIO_GPU_F_EDID`).
    pub edid: bool,
    /// Largest resource accepted, in pixels (QEMU: 1 GiB of pixel data).
    pub max_pixels: u64,
}

impl Default for GpuConfig {
    fn default() -> Self {
        Self {
            num_scanouts: 1,
            width: 1024,
            height: 768,
            edid: true,
            max_pixels: 64 << 20,
        }
    }
}

/// A 2D resource.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Resource {
    /// `VIRTIO_GPU_FORMAT_*`.
    pub format: u32,
    /// Pixels.
    pub width: u32,
    /// Pixels.
    pub height: u32,
    /// Guest backing (`addr`, `len`) in order, from `ATTACH_BACKING`.
    pub backing: Vec<(u64, u32)>,
    /// The host copy, `width * height * 4` bytes, row-major.
    pub pixels: Vec<u8>,
}

impl Resource {
    fn stride(&self) -> usize {
        self.width as usize * BYTES_PER_PIXEL as usize
    }
    /// Read `dst.len()` bytes at logical `offset` into the backing.
    fn read_backing(&self, bus: &Bus, mut offset: u64, dst: &mut [u8]) -> bool {
        let mut done = 0usize;
        for (addr, len) in &self.backing {
            if done == dst.len() {
                break;
            }
            let len = u64::from(*len);
            if offset >= len {
                offset -= len;
                continue;
            }
            let n = ((len - offset) as usize).min(dst.len() - done);
            bus.read(BusAddr(addr + offset), &mut dst[done..done + n]);
            done += n;
            offset = 0;
        }
        done == dst.len()
    }
}

/// One scanout.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Scanout {
    /// The resource shown (0: disabled).
    pub resource_id: u32,
    /// The rectangle of it shown.
    pub r: Rect,
    /// What the last `RESOURCE_FLUSH` put on screen: `r.width * r.height *
    /// 4` bytes.
    pub fb: Vec<u8>,
    /// Flushes that reached this scanout.
    pub flushes: u64,
}

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct GpuState {
    /// Resources by id.
    pub resources: BTreeMap<u32, Resource>,
    /// One per `num_scanouts`.
    pub scanouts: Vec<Scanout>,
    /// The last cursor command.
    pub cursor: Option<UpdateCursor>,
    /// `events_read`.
    pub events_read: u32,
    /// Control commands handled.
    pub commands: u64,
    /// Error responses given.
    pub errors: u64,
    /// Fence ids echoed, in order.
    pub fences: Vec<u64>,
}

impl GpuState {
    pub(crate) fn new(cfg: &GpuConfig) -> Self {
        Self {
            scanouts: vec![Scanout::default(); cfg.num_scanouts as usize],
            ..Self::default()
        }
    }

    pub(crate) fn reset(&mut self, cfg: &GpuConfig) {
        *self = Self::new(cfg);
    }

    pub(crate) fn config_image(&self, cfg: &GpuConfig) -> Vec<u8> {
        let mut b = vec![0u8; gw::config::LEN];
        b[0..4].copy_from_slice(&self.events_read.to_le_bytes());
        b[8..12].copy_from_slice(&cfg.num_scanouts.to_le_bytes());
        b
    }

    pub(crate) fn config_write(&mut self, off: usize, value: u64) {
        if off == gw::config::EVENTS_CLEAR {
            self.events_read &= !(value as u32);
        }
    }

    /// A display changed: `events_read |= DISPLAY` (the caller raises the
    /// configuration interrupt).
    pub(crate) fn display_event(&mut self) {
        self.events_read |= EVENT_DISPLAY;
    }

    /// The EDID a scanout reports: a 128-byte block with the header, a
    /// vendor id and a valid checksum.
    #[must_use]
    pub fn edid() -> [u8; 128] {
        let mut e = [0u8; 128];
        e[..8].copy_from_slice(&[0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]);
        e[8..10].copy_from_slice(&[0x52, 0x21]); // "RHT"
        e[18] = 1; // EDID 1.4
        e[19] = 4;
        let sum: u8 = e[..127].iter().fold(0u8, |a, b| a.wrapping_add(*b));
        e[127] = 0u8.wrapping_sub(sum);
        e
    }

    /// Handle one control-queue chain; returns the bytes written into its
    /// in-buffers.
    pub(crate) fn handle_ctrl(
        &mut self,
        bus: &mut Bus,
        chain: &Chain,
        cfg: &GpuConfig,
        force_error: bool,
    ) -> u32 {
        self.commands += 1;
        let out = chain.out_bytes(bus);
        let Some((hdr, cmd)) = Command::decode(&out[..]) else {
            let t = if out.len() >= 4 {
                u32::from_le_bytes([out[0], out[1], out[2], out[3]])
            } else {
                0
            };
            return self.respond(bus, chain, &CtrlHdr::new(t), gw::RESP_ERR_UNSPEC, &[]);
        };
        if force_error {
            return self.respond(bus, chain, &hdr, gw::RESP_ERR_UNSPEC, &[]);
        }
        let (ty, body): (u32, Vec<u8>) = match cmd {
            Command::GetDisplayInfo => {
                let mut info = DisplayInfo::default();
                for (i, m) in info.pmodes.iter_mut().enumerate() {
                    if i < cfg.num_scanouts as usize {
                        *m = DisplayOne {
                            r: Rect::new(0, 0, cfg.width, cfg.height),
                            enabled: 1,
                            flags: 0,
                        };
                    }
                }
                (gw::RESP_OK_DISPLAY_INFO, info.encode().to_vec())
            }
            Command::ResourceCreate2d {
                resource_id,
                format,
                width,
                height,
            } => {
                let known = matches!(
                    format,
                    gw::FORMAT_B8G8R8A8_UNORM
                        | gw::FORMAT_B8G8R8X8_UNORM
                        | gw::FORMAT_A8R8G8B8_UNORM
                        | gw::FORMAT_X8R8G8B8_UNORM
                        | gw::FORMAT_R8G8B8A8_UNORM
                        | gw::FORMAT_X8B8G8R8_UNORM
                        | gw::FORMAT_A8B8G8R8_UNORM
                        | gw::FORMAT_R8G8B8X8_UNORM
                );
                let pixels = u64::from(width) * u64::from(height);
                if resource_id == 0 || self.resources.contains_key(&resource_id) {
                    (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new())
                } else if !known || width == 0 || height == 0 || pixels > cfg.max_pixels {
                    (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                } else {
                    self.resources.insert(
                        resource_id,
                        Resource {
                            format,
                            width,
                            height,
                            backing: Vec::new(),
                            pixels: vec![0u8; (pixels * u64::from(BYTES_PER_PIXEL)) as usize],
                        },
                    );
                    (gw::RESP_OK_NODATA, Vec::new())
                }
            }
            Command::ResourceUnref { resource_id } => {
                if self.resources.remove(&resource_id).is_some() {
                    for s in &mut self.scanouts {
                        if s.resource_id == resource_id {
                            s.resource_id = 0;
                        }
                    }
                    (gw::RESP_OK_NODATA, Vec::new())
                } else {
                    (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new())
                }
            }
            Command::SetScanout {
                r,
                scanout_id,
                resource_id,
            } => {
                if scanout_id >= cfg.num_scanouts {
                    (gw::RESP_ERR_INVALID_SCANOUT_ID, Vec::new())
                } else if resource_id == 0 {
                    let s = &mut self.scanouts[scanout_id as usize];
                    s.resource_id = 0;
                    s.fb.clear();
                    (gw::RESP_OK_NODATA, Vec::new())
                } else if let Some(res) = self.resources.get(&resource_id) {
                    if !r.fits(res.width, res.height) || r.width == 0 || r.height == 0 {
                        (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                    } else {
                        let s = &mut self.scanouts[scanout_id as usize];
                        s.resource_id = resource_id;
                        s.r = r;
                        s.fb = vec![0u8; (r.width * r.height * BYTES_PER_PIXEL) as usize];
                        (gw::RESP_OK_NODATA, Vec::new())
                    }
                } else {
                    (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new())
                }
            }
            Command::ResourceFlush { r, resource_id } => match self.resources.get(&resource_id) {
                None => (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new()),
                Some(res) if !r.fits(res.width, res.height) => {
                    (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                }
                Some(res) => {
                    let res = res.clone();
                    for s in self
                        .scanouts
                        .iter_mut()
                        .filter(|s| s.resource_id == resource_id)
                    {
                        // Copy the shown rectangle of the resource into the framebuffer.
                        let sw = s.r.width as usize * BYTES_PER_PIXEL as usize;
                        for row in 0..s.r.height as usize {
                            let src = (s.r.y as usize + row) * res.stride()
                                + s.r.x as usize * BYTES_PER_PIXEL as usize;
                            s.fb[row * sw..(row + 1) * sw]
                                .copy_from_slice(&res.pixels[src..src + sw]);
                        }
                        s.flushes += 1;
                    }
                    (gw::RESP_OK_NODATA, Vec::new())
                }
            },
            Command::TransferToHost2d {
                r,
                offset,
                resource_id,
            } => match self.resources.get_mut(&resource_id) {
                None => (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new()),
                Some(res) if res.backing.is_empty() => (gw::RESP_ERR_UNSPEC, Vec::new()),
                Some(res) if !r.fits(res.width, res.height) => {
                    (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                }
                Some(res) => {
                    // QEMU: src = offset + stride * row, dst = (r.y + row) * stride + r.x * bpp.
                    let stride = res.stride();
                    let bpp = BYTES_PER_PIXEL as usize;
                    let mut row_buf = vec![0u8; r.width as usize * bpp];
                    let mut ok = true;
                    for row in 0..r.height as usize {
                        let src = offset + (stride * row) as u64;
                        if !res.read_backing(bus, src, &mut row_buf) {
                            ok = false;
                            break;
                        }
                        let dst = (r.y as usize + row) * stride + r.x as usize * bpp;
                        res.pixels[dst..dst + row_buf.len()].copy_from_slice(&row_buf);
                    }
                    if ok {
                        (gw::RESP_OK_NODATA, Vec::new())
                    } else {
                        (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                    }
                }
            },
            Command::ResourceAttachBacking {
                resource_id,
                nr_entries,
            } => {
                let ents = &out[gw::RESOURCE_ATTACH_BACKING_LEN.min(out.len())..];
                if ents.len() < nr_entries as usize * MEM_ENTRY_LEN || nr_entries == 0 {
                    (gw::RESP_ERR_INVALID_PARAMETER, Vec::new())
                } else if let Some(res) = self.resources.get_mut(&resource_id) {
                    res.backing = (0..nr_entries as usize)
                        .map(|i| {
                            let e = MemEntry::decode_at(ents, i * MEM_ENTRY_LEN);
                            (e.addr, e.length)
                        })
                        .collect();
                    (gw::RESP_OK_NODATA, Vec::new())
                } else {
                    (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new())
                }
            }
            Command::ResourceDetachBacking { resource_id } => {
                if let Some(res) = self.resources.get_mut(&resource_id) {
                    res.backing.clear();
                    (gw::RESP_OK_NODATA, Vec::new())
                } else {
                    (gw::RESP_ERR_INVALID_RESOURCE_ID, Vec::new())
                }
            }
            Command::GetEdid { scanout } => {
                if scanout >= cfg.num_scanouts {
                    (gw::RESP_ERR_INVALID_SCANOUT_ID, Vec::new())
                } else if !cfg.edid {
                    (gw::RESP_ERR_UNSPEC, Vec::new())
                } else {
                    let mut body = vec![0u8; 8 + gw::EDID_MAX];
                    body[0..4].copy_from_slice(&128u32.to_le_bytes());
                    body[8..136].copy_from_slice(&Self::edid());
                    (gw::RESP_OK_EDID, body)
                }
            }
        };
        self.respond(bus, chain, &hdr, ty, &body)
    }

    fn respond(
        &mut self,
        bus: &mut Bus,
        chain: &Chain,
        cmd: &CtrlHdr,
        ty: u32,
        body: &[u8],
    ) -> u32 {
        if ty >= gw::RESP_ERR_UNSPEC {
            self.errors += 1;
        }
        let mut resp = CtrlHdr::new(ty);
        if cmd.fenced() {
            resp.flags = gw::FLAG_FENCE;
            resp.fence_id = cmd.fence_id;
            self.fences.push(cmd.fence_id);
        }
        resp.ctx_id = cmd.ctx_id;
        let mut bytes = resp.encode().to_vec();
        bytes.extend_from_slice(body);
        chain.write_in(bus, &bytes)
    }

    /// Handle one cursor-queue chain (no response).
    pub(crate) fn handle_cursor(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let out = chain.out_bytes(bus);
        if out.len() >= gw::UPDATE_CURSOR_LEN {
            self.cursor = Some(UpdateCursor::decode(&out[..gw::UPDATE_CURSOR_LEN]));
        }
        0
    }
}
