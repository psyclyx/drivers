//! A tiny TPM 2.0 command responder: the commands Linux's kernel-internal
//! callers send, answered the way the TPM 2.0 Library (Part 3) says, over
//! a startup state machine, PCR banks with real SHA-1/SHA-256 extends and
//! a deterministic RNG. Behaviour is written from the spec, not from the
//! driver; the framing is decoded with `tpm::wire`.

use tpm::wire::alg::Alg;
use tpm::wire::buf::RespReader;
use tpm::wire::cmd::{PLATFORM_PCR, cap, pt};
use tpm::wire::header::{HEADER_SIZE, Header, cc, st};
use tpm::wire::rc::Rc;

use crate::sha::{sha1, sha256};

/// PCRs per bank.
pub const PCR_COUNT: usize = PLATFORM_PCR as usize;
/// `TPM_PT_MANUFACTURER` answered: "PURE".
pub const MANUFACTURER: u32 = u32::from_be_bytes(*b"PURE");
/// `TPM_PT_FAMILY_INDICATOR`: "2.0\0".
pub const FAMILY_INDICATOR: u32 = u32::from_be_bytes(*b"2.0\0");
/// `TPM_PT_TOTAL_COMMANDS` answered.
pub const TOTAL_COMMANDS: u32 = 7;
/// `TPM_PT_MAX_COMMAND_SIZE` / `MAX_RESPONSE_SIZE`.
pub const MAX_COMMAND_SIZE: u32 = 4096;

/// How the responder diverges from a healthy TPM.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ResponderFaults {
    /// Answer the next `n` commands with `TPM2_RC_RETRY`.
    pub retry: u32,
    /// Answer the next `n` commands with `TPM2_RC_TESTING` (self tests
    /// still running).
    pub testing: u32,
    /// Claim a response length larger than the response (and larger than
    /// `TPM_BUFSIZE`) in the header.
    pub oversize_response: bool,
    /// Claim a response length below the header size.
    pub undersize_response: bool,
    /// Report field-upgrade mode: `TPM_PT_TOTAL_COMMANDS` answers an empty
    /// list and `SelfTest` returns `TPM2_RC_UPGRADE`... Linux's Infineon
    /// case: `GetCapability` returns zero properties.
    pub field_upgrade: bool,
    /// `TPM2_Startup` answers `TPM2_RC_FAILURE` (failure mode).
    pub failure_mode: bool,
}

/// One PCR bank.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Bank {
    /// The algorithm.
    pub alg: Alg,
    /// 24 PCR values, each `digest_size` meaningful bytes.
    pub pcrs: Vec<Vec<u8>>,
}

impl Bank {
    fn new(alg: Alg) -> Self {
        let n = usize::from(alg.digest_size().unwrap_or(32));
        Self {
            alg,
            pcrs: (0..PCR_COUNT).map(|_| vec![0u8; n]).collect(),
        }
    }
    fn digest_size(&self) -> usize {
        usize::from(self.alg.digest_size().unwrap_or(32))
    }
    /// `PCR[i] = H(PCR[i] || digest)`.
    fn extend(&mut self, pcr: usize, digest: &[u8]) {
        let mut input = self.pcrs[pcr].clone();
        input.extend_from_slice(digest);
        self.pcrs[pcr] = match self.alg {
            Alg::SHA1 => sha1(&input).to_vec(),
            _ => sha256(&input).to_vec(),
        };
    }
}

/// The startup state (TPM 2.0 Part 1 §12).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartupState {
    /// Powered on, `TPM2_Startup` not yet received: every other command
    /// answers `TPM2_RC_INITIALIZE`.
    Reset,
    /// Operational.
    Started,
    /// `TPM2_Shutdown` received; a `Startup` is needed again.
    Shutdown,
}

/// The responder.
#[derive(Debug, Clone)]
pub struct Responder {
    /// Startup state.
    pub state: StartupState,
    /// PCR banks, in allocation order.
    pub banks: Vec<Bank>,
    /// Faults.
    pub faults: ResponderFaults,
    /// Commands executed, in order (command codes).
    pub executed: Vec<u32>,
    /// Self tests requested `(full)`.
    pub self_tests: Vec<bool>,
    /// The most random bytes one `GetRandom` returns (real TPMs cap at
    /// their largest digest size).
    pub max_random: usize,
    rng: u64,
    /// The one policy session there can be: whether it is for trial, and
    /// its digest so far.
    session: Option<(bool, [u8; 32])>,
}

impl Default for Responder {
    fn default() -> Self {
        Self::new(&[Alg::SHA1, Alg::SHA256], 0x9e37_79b9_7f4a_7c15)
    }
}

impl Responder {
    /// A responder at power-on with `algs` banks and an RNG seed.
    #[must_use]
    pub fn new(algs: &[Alg], seed: u64) -> Self {
        Self {
            state: StartupState::Reset,
            banks: algs.iter().map(|a| Bank::new(*a)).collect(),
            faults: ResponderFaults::default(),
            executed: Vec::new(),
            self_tests: Vec::new(),
            max_random: 48,
            rng: seed | 1,
            session: None,
        }
    }
    /// A responder that firmware already started (`TPM2_Startup` done).
    #[must_use]
    pub fn started(mut self) -> Self {
        self.state = StartupState::Started;
        self
    }
    /// PCR `pcr` of bank `alg`.
    #[must_use]
    pub fn pcr(&self, alg: Alg, pcr: usize) -> Option<&[u8]> {
        self.banks
            .iter()
            .find(|b| b.alg == alg)
            .and_then(|b| b.pcrs.get(pcr))
            .map(Vec::as_slice)
    }
    /// The next RNG byte (xorshift64*).
    fn next_byte(&mut self) -> u8 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        (self.rng.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 56) as u8
    }
    /// The RNG as the driver will see it: the next `n` bytes, without
    /// consuming them.
    #[must_use]
    pub fn peek_random(&self, n: usize) -> Vec<u8> {
        let mut c = self.clone();
        (0..n).map(|_| c.next_byte()).collect()
    }

    /// Execute `cmd`, returning the response bytes.
    pub fn execute(&mut self, cmd: &[u8]) -> Vec<u8> {
        let Some(h) = Header::parse(cmd) else {
            return self.error(st::NO_SESSIONS, Rc(0x0000_0010)); // TPM_RC_INSUFFICIENT-ish
        };
        self.executed.push(h.code);
        if h.length as usize != cmd.len() || (h.length as usize) < HEADER_SIZE {
            return self.error(st::NO_SESSIONS, Rc(0x0000_0115)); // TPM_RC_COMMAND_SIZE
        }
        if h.tag != st::NO_SESSIONS && h.tag != st::SESSIONS {
            return self.error(st::NO_SESSIONS, Rc(0x0000_011e)); // TPM_RC_BAD_TAG
        }
        if self.faults.retry > 0 {
            self.faults.retry -= 1;
            return self.error(st::NO_SESSIONS, Rc::RETRY);
        }
        if self.faults.testing > 0 && h.code != cc::SELF_TEST {
            self.faults.testing -= 1;
            return self.error(st::NO_SESSIONS, Rc::TESTING);
        }
        if self.state != StartupState::Started && h.code != cc::STARTUP {
            return self.error(st::NO_SESSIONS, Rc::INITIALIZE);
        }
        let mut r = RespReader::at(cmd, HEADER_SIZE);
        let body: Vec<u8> = match h.code {
            cc::STARTUP => {
                let su = r.u16().unwrap_or(0xffff);
                if self.faults.failure_mode {
                    return self.error(st::NO_SESSIONS, Rc::FAILURE);
                }
                if self.state == StartupState::Started {
                    return self.error(st::NO_SESSIONS, Rc::INITIALIZE);
                }
                if su > 1 {
                    return self.error(st::NO_SESSIONS, Rc(0x01c4)); // RC_VALUE, param 1
                }
                self.state = StartupState::Started;
                Vec::new()
            }
            cc::SHUTDOWN => {
                let _su = r.u16();
                self.state = StartupState::Shutdown;
                Vec::new()
            }
            cc::SELF_TEST => {
                let full = r.u8().unwrap_or(0) != 0;
                self.self_tests.push(full);
                if self.faults.testing > 0 {
                    self.faults.testing -= 1;
                    return self.error(st::NO_SESSIONS, Rc::TESTING);
                }
                Vec::new()
            }
            cc::GET_RANDOM => {
                let n = usize::from(r.u16().unwrap_or(0)).min(self.max_random);
                let mut body = (n as u16).to_be_bytes().to_vec();
                for _ in 0..n {
                    body.push(self.next_byte());
                }
                body
            }
            cc::GET_CAPABILITY => {
                let capability = r.u32().unwrap_or(0);
                let property = r.u32().unwrap_or(0);
                let count = r.u32().unwrap_or(0);
                match self.get_capability(capability, property, count) {
                    Ok(b) => b,
                    Err(rc) => return self.error(st::NO_SESSIONS, rc),
                }
            }
            cc::PCR_READ => match self.pcr_read(&mut r) {
                Ok(b) => b,
                Err(rc) => return self.error(st::NO_SESSIONS, rc),
            },
            cc::PCR_EXTEND => {
                if h.tag != st::SESSIONS {
                    return self.error(st::NO_SESSIONS, Rc(0x0000_0124)); // RC_AUTH_MISSING
                }
                match self.pcr_extend(&mut r) {
                    // A sessions response: parameter size (0) then the
                    // (empty) response auth area.
                    Ok(()) => {
                        let mut b = 0u32.to_be_bytes().to_vec();
                        b.extend_from_slice(&[0, 0, 0, 0, 0]); // nonce len 0, attrs 0, hmac len 0
                        return self.wrap(st::SESSIONS, Rc::SUCCESS, &b);
                    }
                    Err(rc) => return self.error(st::NO_SESSIONS, rc),
                }
            }
            cc::START_AUTH_SESS | cc::POLICY_PCR | cc::POLICY_GET_DIGEST | cc::FLUSH_CONTEXT => {
                match self.policy(h.code, &mut r) {
                    Ok(b) => b,
                    Err(rc) => return self.error(st::NO_SESSIONS, rc),
                }
            }
            _ => return self.error(st::NO_SESSIONS, Rc::COMMAND_CODE),
        };
        self.wrap(st::NO_SESSIONS, Rc::SUCCESS, &body)
    }

    fn get_capability(&self, capability: u32, property: u32, count: u32) -> Result<Vec<u8>, Rc> {
        let mut body = vec![0u8]; // moreData
        body.extend_from_slice(&capability.to_be_bytes());
        match capability {
            cap::TPM_PROPERTIES => {
                if self.faults.field_upgrade {
                    body.extend_from_slice(&0u32.to_be_bytes());
                    return Ok(body);
                }
                let props: Vec<(u32, u32)> = [
                    (pt::FAMILY_INDICATOR, FAMILY_INDICATOR),
                    (pt::LEVEL, 0),
                    (pt::REVISION, 164),
                    (pt::MANUFACTURER, MANUFACTURER),
                    (pt::VENDOR_STRING_1, u32::from_be_bytes(*b"pure")),
                    (pt::FIRMWARE_VERSION_1, 0x0001_0000),
                    (pt::INPUT_BUFFER, 1024),
                    (pt::PCR_COUNT, PCR_COUNT as u32),
                    (pt::MAX_COMMAND_SIZE, MAX_COMMAND_SIZE),
                    (pt::MAX_RESPONSE_SIZE, MAX_COMMAND_SIZE),
                    (pt::MAX_DIGEST, 32),
                    (pt::TOTAL_COMMANDS, TOTAL_COMMANDS),
                    (pt::PERMANENT, 0),
                    (
                        pt::STARTUP_CLEAR,
                        if self.state == StartupState::Started {
                            0x8000_000f
                        } else {
                            0
                        },
                    ),
                ]
                .into_iter()
                .filter(|(p, _)| *p >= property)
                .take(count as usize)
                .collect();
                body.extend_from_slice(&(props.len() as u32).to_be_bytes());
                for (p, v) in props {
                    body.extend_from_slice(&p.to_be_bytes());
                    body.extend_from_slice(&v.to_be_bytes());
                }
                Ok(body)
            }
            cap::PCRS => {
                body.extend_from_slice(&(self.banks.len() as u32).to_be_bytes());
                for b in &self.banks {
                    body.extend_from_slice(&b.alg.0.to_be_bytes());
                    body.push(3);
                    body.extend_from_slice(&[0xff, 0xff, 0xff]);
                }
                Ok(body)
            }
            cap::COMMANDS => {
                let codes = [
                    cc::SELF_TEST,
                    cc::STARTUP,
                    cc::SHUTDOWN,
                    cc::GET_CAPABILITY,
                    cc::GET_RANDOM,
                    cc::PCR_READ,
                    cc::PCR_EXTEND,
                ];
                let sel: Vec<u32> = codes
                    .into_iter()
                    .filter(|c| *c >= property)
                    .take(count as usize)
                    .collect();
                body.extend_from_slice(&(sel.len() as u32).to_be_bytes());
                for c in sel {
                    // TPMA_CC: commandIndex in the low 16 bits, one handle for
                    // PCR_Extend.
                    let attrs = if c == cc::PCR_EXTEND {
                        c | (1 << 25)
                    } else {
                        c
                    };
                    body.extend_from_slice(&attrs.to_be_bytes());
                }
                Ok(body)
            }
            _ => Err(Rc(0x01c4)), // RC_VALUE parameter 1
        }
    }

    /// Policy sessions over SHA-256 (Part 3 §11.1, §23.7, §23.18, §28.4).
    fn policy(&mut self, code: u32, r: &mut RespReader<'_>) -> Result<Vec<u8>, Rc> {
        const SESSION: u32 = 0x0300_0000;
        const TRIAL: u8 = 3;
        let bad = Rc(0x0000_0115);
        if code == cc::START_AUTH_SESS {
            let _unbound = (r.u32().map_err(|_| bad)?, r.u32().map_err(|_| bad)?);
            for _nonce_and_salt in 0..2 {
                let n = r.u16().map_err(|_| bad)?;
                r.bytes(n.into()).map_err(|_| bad)?;
            }
            if self.session.is_some() {
                return Err(Rc(0x0903)); // RC_SESSION_MEMORY
            }
            self.session = Some((r.u8().map_err(|_| bad)? == TRIAL, [0; 32]));
            let mut body = SESSION.to_be_bytes().to_vec();
            body.extend_from_slice(&[0, 0]); // no nonce
            return Ok(body);
        }
        let handle = r.u32().map_err(|_| bad)?;
        let Some((trial, old)) = self.session.filter(|_| handle == SESSION) else {
            return Err(Rc(0x018b)); // RC_HANDLE handle 1
        };
        match code {
            cc::FLUSH_CONTEXT => {
                self.session = None;
                Ok(Vec::new())
            }
            cc::POLICY_GET_DIGEST => {
                let mut body = 32u16.to_be_bytes().to_vec();
                body.extend_from_slice(&old);
                Ok(body)
            }
            _ => {
                let n = r.u16().map_err(|_| bad)?;
                let said = r.bytes(n.into()).map_err(|_| bad)?.to_vec();
                let selection = r.bytes(r.remaining()).map_err(|_| bad)?.to_vec();
                // One bank with three bytes of PCRs is all that is sent.
                let [0, 0, 0, 1, a, b, 3, bits @ ..] = &selection[..] else {
                    return Err(bad);
                };
                let bank = self.banks.iter();
                let bank = bank
                    .clone()
                    .find(|x| x.alg.0 == u16::from_be_bytes([*a, *b]))
                    .ok_or(Rc(0x0183))?;
                let chosen = (0..PCR_COUNT).filter(|i| bits[i / 8] >> (i % 8) & 1 != 0);
                let now = sha256(
                    &chosen
                        .flat_map(|i| bank.pcrs[i].clone())
                        .collect::<Vec<_>>(),
                );
                // In a trial what the caller says is taken as it is, also
                // if that is nothing (ST's do, libtpms puts `now` there).
                let digest = match (trial, said.is_empty()) {
                    (true, _) => said,
                    (false, true) => now.to_vec(),
                    (false, false) if said == now => said,
                    (false, false) => return Err(Rc(0x01c4)), // RC_VALUE parameter 1
                };
                let mut all = old.to_vec();
                all.extend_from_slice(&code.to_be_bytes());
                all.extend_from_slice(&selection);
                all.extend_from_slice(&digest);
                self.session = Some((trial, sha256(&all)));
                Ok(Vec::new())
            }
        }
    }

    fn pcr_read(&self, r: &mut RespReader<'_>) -> Result<Vec<u8>, Rc> {
        let count = r.u32().map_err(|_| Rc(0x0000_0115))?;
        let mut selections = Vec::new();
        for _ in 0..count.min(8) {
            let alg = Alg(r.u16().map_err(|_| Rc(0x0000_0115))?);
            let size = usize::from(r.u8().map_err(|_| Rc(0x0000_0115))?);
            let bits = r.bytes(size).map_err(|_| Rc(0x0000_0115))?;
            selections.push((alg, bits.to_vec()));
        }
        let mut digests: Vec<Vec<u8>> = Vec::new();
        let mut out_sel: Vec<(Alg, Vec<u8>)> = Vec::new();
        for (alg, bits) in &selections {
            let Some(bank) = self.banks.iter().find(|b| b.alg == *alg) else {
                return Err(Rc(0x0000_0083 | 0x100)); // RC_HASH param 1
            };
            let mut chosen = vec![0u8; bits.len()];
            for (i, byte) in bits.iter().enumerate() {
                for bit in 0..8 {
                    let pcr = i * 8 + bit;
                    if byte & (1 << bit) != 0 && pcr < PCR_COUNT && digests.len() < 8 {
                        digests.push(bank.pcrs[pcr].clone());
                        chosen[i] |= 1 << bit;
                    }
                }
            }
            out_sel.push((*alg, chosen));
        }
        let mut body = 1u32.to_be_bytes().to_vec(); // pcrUpdateCounter
        body.extend_from_slice(&(out_sel.len() as u32).to_be_bytes());
        for (alg, bits) in &out_sel {
            body.extend_from_slice(&alg.0.to_be_bytes());
            body.push(bits.len() as u8);
            body.extend_from_slice(bits);
        }
        body.extend_from_slice(&(digests.len() as u32).to_be_bytes());
        for d in digests {
            body.extend_from_slice(&(d.len() as u16).to_be_bytes());
            body.extend_from_slice(&d);
        }
        Ok(body)
    }

    fn pcr_extend(&mut self, r: &mut RespReader<'_>) -> Result<(), Rc> {
        let bad = Rc(0x0000_0115);
        let pcr = r.u32().map_err(|_| bad)? as usize;
        if pcr >= PCR_COUNT {
            return Err(Rc(0x018b)); // RC_HANDLE handle 1
        }
        let auth_size = r.u32().map_err(|_| bad)? as usize;
        let auth = r.bytes(auth_size).map_err(|_| bad)?;
        // Empty password session: TPM2_RS_PW, nonce 0, attrs, hmac 0.
        if auth.len() != 9
            || auth[..4] != [0x40, 0, 0, 9]
            || auth[4..6] != [0, 0]
            || auth[7..9] != [0, 0]
        {
            return Err(Rc(0x0000_0098 | 0x800)); // RC_BAD_AUTH session 1
        }
        let count = r.u32().map_err(|_| bad)? as usize;
        let mut updates = Vec::new();
        for _ in 0..count {
            let alg = Alg(r.u16().map_err(|_| bad)?);
            let Some(bank) = self.banks.iter().position(|b| b.alg == alg) else {
                return Err(Rc(0x0183)); // RC_HASH param 1
            };
            let n = self.banks[bank].digest_size();
            let d = r.bytes(n).map_err(|_| bad)?;
            updates.push((bank, d.to_vec()));
        }
        if r.remaining() != 0 {
            return Err(bad);
        }
        for (bank, d) in updates {
            self.banks[bank].extend(pcr, &d);
        }
        Ok(())
    }

    fn error(&self, tag: u16, rc: Rc) -> Vec<u8> {
        self.wrap(tag, rc, &[])
    }

    fn wrap(&self, tag: u16, rc: Rc, body: &[u8]) -> Vec<u8> {
        let len = HEADER_SIZE + body.len();
        let claimed = if self.faults.oversize_response {
            0x1_0000
        } else if self.faults.undersize_response {
            4
        } else {
            len as u32
        };
        let mut v = Header::new(tag, claimed, rc.0).to_bytes().to_vec();
        v.extend_from_slice(body);
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tpm::wire::cmd;

    #[test]
    fn startup_state_machine_and_extend() {
        let mut t = Responder::default();
        let mut buf = [0u8; 256];
        let n = cmd::get_random(&mut buf, 8).unwrap();
        let r = t.execute(&buf[..n]);
        assert_eq!(Header::parse(&r).unwrap().code, Rc::INITIALIZE.0);
        let n = cmd::startup(&mut buf, tpm::StartupType::Clear).unwrap();
        assert_eq!(Header::parse(&t.execute(&buf[..n])).unwrap().code, 0);
        assert_eq!(
            Header::parse(&t.execute(&buf[..n])).unwrap().code,
            Rc::INITIALIZE.0
        );
        let n = cmd::get_random(&mut buf, 8).unwrap();
        let r = t.execute(&buf[..n]);
        assert_eq!(r.len(), HEADER_SIZE + 2 + 8);
        let d = [
            tpm::Digest::new(Alg::SHA1, &[1; 20]),
            tpm::Digest::new(Alg::SHA256, &[2; 32]),
        ];
        let n = cmd::pcr_extend(&mut buf, 3, &d, &[20, 32]).unwrap();
        let r = t.execute(&buf[..n]);
        assert_eq!(Header::parse(&r).unwrap().code, 0, "{r:x?}");
        let mut input = vec![0u8; 32];
        input.extend_from_slice(&[2; 32]);
        assert_eq!(t.pcr(Alg::SHA256, 3).unwrap(), &sha256(&input)[..]);
        let mut input = vec![0u8; 20];
        input.extend_from_slice(&[1; 20]);
        assert_eq!(t.pcr(Alg::SHA1, 3).unwrap(), &sha1(&input)[..]);
        let n = cmd::pcr_read(&mut buf, 3, Alg::SHA256).unwrap();
        let r = t.execute(&buf[..n]);
        assert_eq!(
            tpm::wire::resp::pcr_read(&r).unwrap(),
            t.pcr(Alg::SHA256, 3).unwrap()
        );
        let n = cmd::get_pcr_allocation(&mut buf).unwrap();
        let r = t.execute(&buf[..n]);
        let banks = tpm::wire::resp::pcr_allocation(&r).unwrap();
        assert_eq!(banks.count, 2);
        let n = cmd::get_tpm_pt(&mut buf, pt::TOTAL_COMMANDS).unwrap();
        let r = t.execute(&buf[..n]);
        assert_eq!(
            tpm::wire::resp::tpm_pt(&r).unwrap(),
            Some((pt::TOTAL_COMMANDS, TOTAL_COMMANDS))
        );
        let n = cmd::shutdown(&mut buf, tpm::StartupType::State).unwrap();
        t.execute(&buf[..n]);
        assert_eq!(t.state, StartupState::Shutdown);
    }
}
