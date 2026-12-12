//! Building DDP packages for tests (`ice.pkg` is Intel's; these are
//! well-formed stand-ins in the same format: `ice_ddp.h`).

use ice::wire::ddp::{
    BUF_SIZE, METADATA_BUF, PkgVer, SEG_HDR_SIZE, SID_METADATA, seg_type, sign_type,
};

/// The package version the model's NVM carries and tests download by
/// default (the supported 1.3 line).
pub const DEFAULT_VERSION: PkgVer = PkgVer::new(1, 3, 36, 0);
/// The default package name (`ICE OS Default Package`).
pub const DEFAULT_NAME: &[u8] = b"ICE OS Default Package";

/// A buffer holding the given sections (type, payload), laid out as
/// `struct ice_buf_hdr` + `struct ice_section_entry[]` + data.
#[must_use]
pub fn buffer(sections: &[(u32, &[u8])]) -> Vec<u8> {
    let mut b = vec![0u8; BUF_SIZE];
    let n = sections.len();
    let mut off = 4 + 8 * n;
    b[0..2].copy_from_slice(&(n as u16).to_le_bytes());
    for (i, (ty, data)) in sections.iter().enumerate() {
        let e = 4 + 8 * i;
        b[e..e + 4].copy_from_slice(&ty.to_le_bytes());
        b[e + 4..e + 6].copy_from_slice(&(off as u16).to_le_bytes());
        b[e + 6..e + 8].copy_from_slice(&(data.len() as u16).to_le_bytes());
        b[off..off + data.len()].copy_from_slice(data);
        off += data.len();
    }
    b[2..4].copy_from_slice(&(off as u16).to_le_bytes());
    b
}

/// `struct ice_meta_sect` for `ver` and `name`.
#[must_use]
pub fn meta(ver: PkgVer, name: &[u8]) -> Vec<u8> {
    let mut m = ver.bytes().to_vec();
    let mut n = [0u8; 28];
    n[..name.len().min(28)].copy_from_slice(&name[..name.len().min(28)]);
    m.extend_from_slice(&n);
    m.extend_from_slice(&0x0001_0000u32.to_le_bytes());
    m
}

fn seg_hdr(ty: u32, body: usize, name: &[u8]) -> Vec<u8> {
    let mut h = vec![0u8; SEG_HDR_SIZE];
    h[0..4].copy_from_slice(&ty.to_le_bytes());
    h[4..8].copy_from_slice(&[1, 0, 0, 0]);
    h[8..12].copy_from_slice(&((SEG_HDR_SIZE + body) as u32).to_le_bytes());
    let n = name.len().min(32);
    h[12..12 + n].copy_from_slice(&name[..n]);
    h
}

/// An ice segment of type `ty` over `bufs`.
#[must_use]
pub fn ice_segment(ty: u32, format: PkgVer, bufs: &[Vec<u8>]) -> Vec<u8> {
    let mut body = Vec::new();
    body.extend_from_slice(&1u32.to_le_bytes());
    body.extend_from_slice(&0x1593_8086u32.to_le_bytes());
    body.extend_from_slice(&0u32.to_le_bytes());
    body.extend_from_slice(&1u32.to_le_bytes());
    body.extend_from_slice(&0x0001_0000u32.to_le_bytes());
    body.extend_from_slice(&(bufs.len() as u32).to_le_bytes());
    for b in bufs {
        body.extend_from_slice(b);
    }
    let mut s = seg_hdr(ty, body.len(), b"ICE Configuration Data");
    s[4..8].copy_from_slice(&format.bytes());
    s.extend_from_slice(&body);
    s
}

/// A signing segment authorising `count` buffers of segment `conf` from `start`.
#[must_use]
pub fn sign_segment(
    seg_id: u32,
    sign: u32,
    conf: u32,
    start: u32,
    count: u32,
    last: bool,
) -> Vec<u8> {
    let mut body = Vec::new();
    let flags = ice::wire::ddp::SIGN_FLAGS_VALID
        | if last {
            ice::wire::ddp::SIGN_FLAGS_LAST
        } else {
            0
        };
    for w in [seg_id, sign, conf, start, count, flags] {
        body.extend_from_slice(&w.to_le_bytes());
    }
    body.extend_from_slice(&[0u8; 40]);
    body.extend_from_slice(&1u32.to_le_bytes());
    body.extend_from_slice(&buffer(&[(0x1000_0001, &[0x5A; 256])]));
    let mut s = seg_hdr(seg_type::SIGNING, body.len(), b"Signature");
    s.extend_from_slice(&body);
    s
}

/// A package of `segs` (`struct ice_pkg_hdr` with format 1.0.0.0).
#[must_use]
pub fn package(segs: &[Vec<u8>]) -> Vec<u8> {
    let mut p = vec![1, 0, 0, 0];
    p.extend_from_slice(&(segs.len() as u32).to_le_bytes());
    let mut off = 8 + 4 * segs.len();
    for s in segs {
        p.extend_from_slice(&(off as u32).to_le_bytes());
        off += s.len();
    }
    for s in segs {
        p.extend_from_slice(s);
    }
    p
}

/// The configuration buffers of a package: the metadata section, then
/// `n` sections of parser data, then a label (metadata) buffer.
#[must_use]
pub fn config_buffers(ver: PkgVer, n: usize) -> Vec<Vec<u8>> {
    let m = meta(ver, DEFAULT_NAME);
    let mut bufs = vec![buffer(&[(SID_METADATA, &m), (50, &[1u8; 64])])];
    for i in 0..n {
        bufs.push(buffer(&[(52 + i as u32, &[i as u8; 512])]));
    }
    bufs.push(buffer(&[(METADATA_BUF | 0x10, b"label")]));
    bufs
}

/// An unsigned package for the E810 family (and one for the E830) with
/// `n` parser buffers, version `ver`.
#[must_use]
pub fn unsigned(ver: PkgVer, n: usize) -> Vec<u8> {
    package(&[
        ice_segment(
            seg_type::ICE_E810,
            PkgVer::new(1, 0, 0, 0),
            &config_buffers(ver, n),
        ),
        ice_segment(
            seg_type::ICE_E830,
            PkgVer::new(1, 0, 0, 0),
            &config_buffers(ver, n),
        ),
    ])
}

/// A signed E810 package: the configuration segment and two signing
/// segments authorising its buffers in two runs.
#[must_use]
pub fn signed(ver: PkgVer, n: usize) -> Vec<u8> {
    let bufs = config_buffers(ver, n);
    let half = (bufs.len() as u32 - 1) / 2;
    let total = bufs.len() as u32 - 1;
    package(&[
        ice_segment(seg_type::ICE_E810, PkgVer::new(1, 0, 0, 0), &bufs),
        sign_segment(seg_type::ICE_E810, sign_type::RSA2K, 0, 0, half, false),
        sign_segment(
            seg_type::ICE_E810,
            sign_type::RSA2K,
            0,
            half,
            total - half,
            true,
        ),
    ])
}

/// The default package (unsigned, three parser buffers).
#[must_use]
pub fn default_package() -> Vec<u8> {
    unsigned(DEFAULT_VERSION, 3)
}
