//! Shared encoder for direct writes and BAM command elements.
//! linux: qce50.c, _ce_setup_* and _setup_*_cmdlistptrs.
use crate::{
    regs as r,
    request::{
        Ccm, Cipher, Direction, F8, F9, Hash, HmacKey, Key, Layout, Mobile, Mode, Operation, Sha,
    },
    wire,
};
use hw::Reg;
const SHA1: [u32; 5] = [
    0x6745_2301,
    0xefcd_ab89,
    0x98ba_dcfe,
    0x1032_5476,
    0xc3d2_e1f0,
];
const SHA256: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];
const SINGLE: u32 = r::CRYPTO_FIRST | r::CRYPTO_LAST;
const AES: u32 = 2;
const AES256: u32 = 2 << 3;
fn source(key: Key<'_>, auth: bool) -> u32 {
    match (key, auth) {
        (Key::Hardware(_), false) => r::CRYPTO_USE_HW_KEY_ENCR,
        (Key::Hardware(_), true) => r::CRYPTO_USE_HW_KEY_AUTH,
        (Key::Pipe(_), false) => r::CRYPTO_USE_PIPE_KEY_ENCR,
        (Key::Pipe(_), true) => r::CRYPTO_USE_PIPE_KEY_AUTH,
        _ => 0,
    }
}
fn aes(key: Key<'_>, auth: bool, xts: bool) -> u32 {
    AES | source(key, auth) | if key.aes256(xts) { AES256 } else { 0 }
}
struct List<F> {
    put: F,
}
impl<F: FnMut(Reg<u32>, u32)> List<F> {
    #[inline]
    fn write(&mut self, r: Reg<u32>, v: u32) {
        (self.put)(r, v);
    }
    fn words(&mut self, start: Reg<u32>, words: &[u32]) {
        for (i, &word) in words.iter().enumerate() {
            self.write(start.at(i, 4), word);
        }
    }
    // Network word order with zero fill to the given register span.
    fn bytes(&mut self, start: Reg<u32>, bytes: &[u8], count: usize) {
        for i in 0..count {
            let mut word = [0; 4];
            if let Some(tail) = bytes.get(i * 4..) {
                let n = tail.len().min(4);
                word[..n].copy_from_slice(&tail[..n]);
            }
            self.write(start.at(i, 4), u32::from_be_bytes(word));
        }
    }
    fn encrypt(&mut self, cfg: u32, n: u32, start: u16) {
        self.write(r::CRYPTO_ENCR_SEG_CFG_REG, cfg);
        self.write(r::CRYPTO_ENCR_SEG_SIZE_REG, n);
        self.write(r::CRYPTO_ENCR_SEG_START_REG, u32::from(start));
    }
    fn authenticate(&mut self, cfg: u32, n: u32) {
        self.write(r::CRYPTO_AUTH_SEG_CFG_REG, cfg);
        self.write(r::CRYPTO_AUTH_SEG_SIZE_REG, n);
        self.write(r::CRYPTO_AUTH_SEG_START_REG, 0);
    }
    fn masks(&mut self) {
        self.write(r::CRYPTO_CNTR_MASK_REG, u32::MAX);
        for i in (0..3).rev() {
            self.write(r::CRYPTO_CNTR_MASK_REG2.at(i, 4), u32::MAX);
        }
    }
    fn cipher(&mut self, c: Cipher<'_>, start: u16, n: u32) {
        let xts = matches!(c.mode, Mode::Xts(..));
        let algorithm = match c.key {
            Key::Des(_) => 1,
            Key::TripleDes(_) => 1 | (1 << 3),
            k => aes(k, false, xts),
        };
        let mode = match c.mode {
            Mode::Ecb => 0,
            Mode::Cbc(_) => 1,
            Mode::Ctr(_) => 2,
            Mode::Xts(..) => 3,
        };
        let direction = if c.direction == Direction::Encrypt {
            r::CRYPTO_ENCODE
        } else {
            0
        };
        self.encrypt(algorithm | (mode << 6) | direction, n, start);
        if algorithm & 7 == AES {
            self.masks();
        }
        match c.key {
            Key::Aes(v) if xts => {
                let (data, tweak) = v.split_at(v.len() / 2);
                self.bytes(r::CRYPTO_ENCR_KEY0_REG, data, data.len() / 4);
                self.bytes(r::CRYPTO_ENCR_XTS_KEY0_REG, tweak, tweak.len() / 4);
            }
            Key::Aes(v) => self.bytes(r::CRYPTO_ENCR_KEY0_REG, v, v.len() / 4),
            Key::Des(v) => self.bytes(r::CRYPTO_ENCR_KEY0_REG, v, 2),
            Key::TripleDes(v) => self.bytes(r::CRYPTO_ENCR_KEY0_REG, v, 6),
            Key::Pipe(_) | Key::Hardware(_) => {}
        }
        let reg = r::CRYPTO_CNTR0_IV0_REG;
        match c.mode {
            Mode::Ecb => {}
            Mode::Cbc(iv) => self.bytes(reg, iv, iv.len() / 4),
            Mode::Ctr(iv) => self.bytes(reg, iv, 4),
            Mode::Xts(iv, unit) => {
                let mut tweak = *iv;
                tweak.reverse();
                self.write(r::CRYPTO_ENCR_XTS_DU_SIZE_REG, unit);
                self.bytes(reg, &tweak, 4);
            }
        }
    }
    fn hash(&mut self, hash: Hash<'_>, n: u32, after: bool) {
        let mut cfg = 1;
        if hash.sha == Sha::Sha256 {
            cfg |= 1 << 9;
        }
        if after {
            cfg |= r::CRYPTO_AUTH_AFTER;
        }
        if hash.prior.is_none() {
            cfg |= r::CRYPTO_FIRST;
        }
        if hash.last {
            cfg |= r::CRYPTO_LAST;
        }
        if let Some(key) = hash.key {
            cfg |= 1 << 6;
            match key {
                HmacKey::Bytes(_) => {}
                HmacKey::Pipe => cfg |= r::CRYPTO_USE_PIPE_KEY_AUTH,
                HmacKey::Hardware => cfg |= r::CRYPTO_USE_HW_KEY_AUTH,
            }
        }
        self.authenticate(cfg, n);
        let reg = r::CRYPTO_AUTH_IV0_REG;
        let count = if let Some(prior) = hash.prior {
            self.bytes(reg, prior.digest(), prior.digest().len() / 4);
            prior.byte_count
        } else {
            let initial: &[u32] = match hash.sha {
                Sha::Sha1 => &SHA1,
                Sha::Sha256 => &SHA256,
            };
            self.words(reg, initial);
            [0; 2]
        };
        self.words(r::CRYPTO_AUTH_BYTECNT0_REG, &count);
        if let Some(HmacKey::Bytes(key)) = hash.key {
            self.bytes(r::CRYPTO_AUTH_KEY0_REG, key, 16);
        }
    }
    fn cmac(&mut self, key: Key<'_>, n: u32) {
        self.authenticate(SINGLE | aes(key, true, false) | (15 << 9) | (1 << 6), n);
        self.words(r::CRYPTO_AUTH_IV0_REG, &[0; 16]);
        self.words(r::CRYPTO_AUTH_BYTECNT0_REG, &[0; 2]);
        if let Key::Aes(raw) = key {
            self.bytes(r::CRYPTO_AUTH_KEY0_REG, raw, 16);
        }
    }
    fn ccm(&mut self, c: Ccm<'_>, layout: Layout) -> crate::Result<()> {
        let decrypt = c.direction == Direction::Decrypt;
        let bytes = if decrypt { layout.output } else { layout.input };
        let blocks = wire::ccm(c.nonce, c.tag, layout.associated != 0, bytes)?;
        let dir = if decrypt { 0 } else { r::CRYPTO_ENCODE };
        self.encrypt(
            aes(c.key, false, false) | r::CRYPTO_LAST_CCM | (4 << 6) | dir,
            layout.input,
            layout.associated,
        );
        self.masks();
        let pos = if decrypt { r::CRYPTO_AUTH_AFTER } else { 0 };
        let cfg = SINGLE | aes(c.key, true, false) | (4 << 20) | (u32::from(c.tag - 1) << 9) | pos;
        self.authenticate(cfg, u32::from(layout.associated) + bytes);
        self.words(r::CRYPTO_AUTH_IV0_REG, &[0; 4]);
        self.words(r::CRYPTO_AUTH_BYTECNT0_REG, &[0; 2]);
        if let Key::Aes(key) = c.key {
            self.bytes(r::CRYPTO_AUTH_KEY0_REG, key, 8);
            self.bytes(r::CRYPTO_ENCR_KEY0_REG, key, key.len() / 4);
        }
        self.bytes(r::CRYPTO_AUTH_INFO_NONCE0_REG, &blocks.b0, 4);
        self.bytes(r::CRYPTO_CNTR0_IV0_REG, &blocks.a1, 4);
        self.bytes(r::CRYPTO_ENCR_CCM_INT_CNTR0_REG, &blocks.a0, 4);
        Ok(())
    }
    fn f8(&mut self, f: F8<'_>) {
        let algorithm = match f.algorithm {
            Mobile::Kasumi => 4,
            Mobile::Snow3g => 5,
        };
        self.encrypt(
            algorithm | (u32::from(f.downlink) << 16),
            u32::from(f.length),
            f.start,
        );
        self.authenticate(0, 0);
        self.bytes(r::CRYPTO_ENCR_KEY0_REG, f.key, 4);
        self.words(
            r::CRYPTO_CNTR0_IV0_REG,
            &[f.count, u32::from(f.bearer) | (u32::from(f.packets) << 16)],
        );
    }
    fn f9(&mut self, f: F9<'_>, n: u32) {
        self.encrypt(0, 0, 0);
        let algorithm = match f.algorithm {
            Mobile::Kasumi => 3,
            Mobile::Snow3g => 4,
        };
        self.authenticate(algorithm | SINGLE | (u32::from(f.downlink) << 23), n);
        self.bytes(r::CRYPTO_AUTH_IV0_REG, f.key, 4);
        self.write(r::CRYPTO_AUTH_IV0_REG.at(4, 4), u32::from(f.last_bits));
        self.words(r::CRYPTO_AUTH_BYTECNT0_REG, &[f.fresh, f.count]);
    }
}
// All key/length checks are complete before the first write.
// The same stream is used for CPU programming and BAM descriptors.
pub(crate) fn program(
    pair: u8,
    key_index: bool,
    op: Operation<'_>,
    layout: Layout,
    put: impl FnMut(Reg<u32>, u32),
) -> crate::Result<()> {
    let mut list = List { put };
    list.write(r::CRYPTO_STATUS_REG, 0);
    list.write(
        r::CRYPTO_CONFIG_REG,
        wire::config(pair, false).ok_or(crate::Invalid::Pipe(pair))?,
    );
    if key_index {
        // Another pair can leave its slot behind.
        list.write(r::CRYPTO_KM_KEY_INDEX, 0);
    }
    list.write(r::CRYPTO_SEG_SIZE_REG, layout.total);
    let hardware = match op {
        Operation::Cipher(c) => {
            list.cipher(c, 0, layout.input);
            list.authenticate(0, 0);
            c.key.hardware()
        }
        Operation::Hash(hash) => {
            list.encrypt(0, 0, 0);
            list.hash(hash, layout.input, false);
            matches!(hash.key, Some(HmacKey::Hardware))
        }
        Operation::Cmac(key) => {
            list.encrypt(0, 0, 0);
            list.cmac(key, layout.input);
            key.hardware()
        }
        Operation::Authenc(a) => {
            list.cipher(
                a.cipher,
                a.associated,
                layout.input - u32::from(a.associated),
            );
            list.hash(
                Hash {
                    sha: a.sha,
                    key: Some(HmacKey::Bytes(a.auth_key)),
                    prior: None,
                    last: true,
                },
                layout.input,
                a.cipher.direction == Direction::Encrypt,
            );
            a.cipher.key.hardware()
        }
        Operation::Ccm(c) => {
            list.ccm(c, layout)?;
            c.key.hardware()
        }
        Operation::F8(f) => {
            list.f8(f);
            false
        }
        Operation::F9(f) => {
            list.f9(f, layout.input);
            false
        }
    };
    list.write(
        r::CRYPTO_CONFIG_REG,
        wire::config(pair, true).ok_or(crate::Invalid::Pipe(pair))?,
    );
    let go = if hardware {
        r::CRYPTO_GOPROC_QC_KEY_REG
    } else {
        r::CRYPTO_GOPROC_REG
    };
    list.write(go, r::CRYPTO_GO);
    Ok(())
}
/// The 5.3.0 CCM status workaround. linux: _setup_cipher_null_cmdlistptrs.
pub(crate) fn null(put: impl FnMut(Reg<u32>, u32)) {
    let mut list = List { put };
    list.write(r::CRYPTO_SEG_SIZE_REG, wire::BURST as u32);
    list.encrypt(AES, 0, 0);
    list.authenticate(0, 0);
    list.write(r::CRYPTO_GOPROC_REG, r::CRYPTO_GO);
}
