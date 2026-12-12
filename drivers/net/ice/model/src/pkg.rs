//! Building DDP packages for tests (`ice.pkg` is Intel's; these are
//! well-formed stand-ins in the same format: `ice_ddp.h`).

use ice::wire::ddp::{
    BUF_SIZE, METADATA_BUF, PkgVer, SEG_HDR_SIZE, SID_METADATA, seg_type, sign_type,
};
use ice::wire::vlan::{
    BOOST_ENTRY_SIZE, LABEL_NAME_SIZE, META_INIT_SECTION_SIZE, META_VLAN_MODE_BIT,
    SID_LBL_RXPARSER_TMEM, SID_RXPARSER_BOOST_TCAM, SID_RXPARSER_METADATA_INIT,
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

/// Boost TCAM addresses of the default package's DVM-hint entries: one to
/// enable in double VLAN mode, one to disable, and one unrelated entry.
pub const BOOST_DVM: u16 = 0x1A0;
/// The SVM entry's address.
pub const BOOST_SVM: u16 = 0x1A1;
/// An entry no label names.
pub const BOOST_OTHER: u16 = 0x1A2;

/// `struct ice_meta_init_section` for entry 0 with the VLAN mode bit set or
/// clear.
#[must_use]
pub fn meta_init(dvm: bool) -> Vec<u8> {
    let mut s = vec![0u8; META_INIT_SECTION_SIZE];
    s[0..2].copy_from_slice(&1u16.to_le_bytes());
    if dvm {
        s[4 + META_VLAN_MODE_BIT / 8] |= 1 << (META_VLAN_MODE_BIT % 8);
    }
    s
}

/// A boost TCAM section (`struct ice_boost_tcam_section`) with an entry at
/// each address, its key bytes a recognisable pattern.
#[must_use]
pub fn boost_tcam(addrs: &[u16]) -> Vec<u8> {
    let mut s = vec![0u8; 4];
    s[0..2].copy_from_slice(&(addrs.len() as u16).to_le_bytes());
    for a in addrs {
        let mut e = vec![0u8; BOOST_ENTRY_SIZE];
        e[0..2].copy_from_slice(&a.to_le_bytes());
        for (i, b) in e[4..44].iter_mut().enumerate() {
            *b = (*a as u8).wrapping_add(i as u8);
        }
        s.extend_from_slice(&e);
    }
    s
}

/// A label section (`struct ice_label_section`).
#[must_use]
pub fn labels(entries: &[(u16, &[u8])]) -> Vec<u8> {
    let mut s = (entries.len() as u16).to_le_bytes().to_vec();
    for (v, name) in entries {
        s.extend_from_slice(&v.to_le_bytes());
        let mut n = [0u8; LABEL_NAME_SIZE];
        n[..name.len().min(LABEL_NAME_SIZE)]
            .copy_from_slice(&name[..name.len().min(LABEL_NAME_SIZE)]);
        s.extend_from_slice(&n);
    }
    s
}

/// The configuration buffers of a package: the metadata section (with
/// the Rx parser metadata init table, saying whether the package supports
/// double VLAN mode, and the boost TCAM), then `n` sections of parser
/// data, then a label (metadata) buffer naming the DVM and SVM boost
/// entries.
#[must_use]
pub fn config_buffers_with(ver: PkgVer, n: usize, dvm: bool) -> Vec<Vec<u8>> {
    let m = meta(ver, DEFAULT_NAME);
    let mi = meta_init(dvm);
    let bt = boost_tcam(&[BOOST_OTHER, BOOST_DVM, BOOST_SVM]);
    let mut bufs = vec![buffer(&[
        (SID_METADATA, &m),
        (50, &[1u8; 64]),
        (SID_RXPARSER_METADATA_INIT, &mi),
        (SID_RXPARSER_BOOST_TCAM, &bt),
    ])];
    for i in 0..n {
        bufs.push(buffer(&[(52 + i as u32, &[i as u8; 512])]));
    }
    let l = labels(&[
        (0x10, b"TNL_VXLAN_PF0"),
        (BOOST_DVM, b"BOOST_MAC_VLAN_DVM_0"),
        (BOOST_SVM, b"BOOST_MAC_VLAN_SVM_0"),
    ]);
    bufs.push(buffer(&[
        (METADATA_BUF | 0x10, b"label"),
        (SID_LBL_RXPARSER_TMEM, &l),
    ]));
    bufs
}

/// [`config_buffers_with`] for a package that supports double VLAN mode.
#[must_use]
pub fn config_buffers(ver: PkgVer, n: usize) -> Vec<Vec<u8>> {
    config_buffers_with(ver, n, true)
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

/// The default package without double VLAN support in its metadata.
#[must_use]
pub fn svm_package() -> Vec<u8> {
    let bufs = config_buffers_with(DEFAULT_VERSION, 3, false);
    package(&[ice_segment(
        seg_type::ICE_E810,
        PkgVer::new(1, 0, 0, 0),
        &bufs,
    )])
}
