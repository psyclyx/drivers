//! Sealing on the [`Controller`]: a secret that the TPM only gives back
//! while the PCRs are what the policy says (Linux
//! `security/keys/trusted-keys/trusted_tpm2.c`: `tpm2_seal_trusted`,
//! `tpm2_unseal_trusted`).
//!
//! Every handle is the caller's to [`flush`](Controller::flush): a TPM
//! has room for about three objects and three sessions.

use hw::Hal;

use crate::ctrl::{Controller, Interface};
use crate::error::{BadResponse, Invalid, Result};
use crate::wire::alg::Alg;
use crate::wire::cmd::PLATFORM_PCR;
use crate::wire::object::{self, MAX_PRIVATE, MAX_PUBLIC, MAX_SEALED, POLICY_SIZE, SessionType};

/// A sealed secret outside the TPM. Only the TPM that made it can open it,
/// so it can be stored anywhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sealed {
    private: [u8; MAX_PRIVATE],
    private_len: u16,
    public: [u8; MAX_PUBLIC],
    public_len: u16,
}

impl Sealed {
    /// From its two parts, `None` if one is too long.
    #[must_use]
    pub fn new(private: &[u8], public: &[u8]) -> Option<Self> {
        let mut s = Self {
            private: [0; MAX_PRIVATE],
            private_len: private.len() as u16,
            public: [0; MAX_PUBLIC],
            public_len: public.len() as u16,
        };
        s.private.get_mut(..private.len())?.copy_from_slice(private);
        s.public.get_mut(..public.len())?.copy_from_slice(public);
        Some(s)
    }
    /// The encrypted part.
    #[must_use]
    pub fn private(&self) -> &[u8] {
        &self.private[..usize::from(self.private_len)]
    }
    /// The public part, which has the policy.
    #[must_use]
    pub fn public(&self) -> &[u8] {
        &self.public[..usize::from(self.public_len)]
    }
}

impl<X: Interface> Controller<X> {
    /// `tpm2_create_primary`: the storage key of `hierarchy`
    /// ([`RH_OWNER`](object::RH_OWNER), or
    /// [`RH_NULL`](crate::wire::cmd::RH_NULL) for one that ends with the
    /// next reset). Returns its handle.
    pub async fn create_primary<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        hierarchy: u32,
    ) -> Result<u32> {
        object::create_primary(buf, hierarchy)?;
        let len = self.transmit_cmd(hal, buf, 4).await?;
        Ok(object::handle(&buf[..len])?)
    }

    /// Start a policy or trial session. Returns its handle.
    pub async fn start_session<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        kind: SessionType,
    ) -> Result<u32> {
        let mut nonce = [0; 16];
        self.get_random(hal, buf, &mut nonce).await?;
        object::start_session(buf, kind, &nonce)?;
        let len = self.transmit_cmd(hal, buf, 4).await?;
        Ok(object::handle(&buf[..len])?)
    }

    /// Bind a session to the PCRs in the mask `pcrs`, see
    /// [`object::policy_pcr`].
    pub async fn policy_pcr<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        session: u32,
        digest: Option<&[u8; POLICY_SIZE]>,
        bank: Alg,
        pcrs: u32,
    ) -> Result<()> {
        if pcrs >> PLATFORM_PCR != 0 {
            return Err(Invalid::Pcr(pcrs.ilog2()).into());
        }
        if self.banks().find(bank).is_none() {
            return Err(Invalid::Bank(bank).into());
        }
        object::policy_pcr(buf, session, digest, bank, pcrs)?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }

    /// The policy digest that a session has come to.
    pub async fn policy_digest<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        session: u32,
    ) -> Result<[u8; POLICY_SIZE]> {
        object::policy_digest(buf, session)?;
        let len = self.transmit_cmd(hal, buf, 2).await?;
        Ok(object::digest(&buf[..len])?)
    }

    /// The policy that the PCRs in `pcrs` stay as they are, or are what
    /// `digest` is the hash of.
    ///
    /// Without `digest` this asks a real policy session, which has to put
    /// the PCRs in itself. In a trial session some TPMs do, and others take
    /// the empty digest as it is (ST's in a ThinkPad T480s), which no PCRs
    /// ever match.
    pub async fn pcr_policy<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        digest: Option<&[u8; POLICY_SIZE]>,
        bank: Alg,
        pcrs: u32,
    ) -> Result<[u8; POLICY_SIZE]> {
        let kind = match digest {
            Some(_) => SessionType::Trial,
            None => SessionType::Policy,
        };
        let session = self.start_session(hal, buf, kind).await?;
        let r = match self.policy_pcr(hal, buf, session, digest, bank, pcrs).await {
            Ok(()) => self.policy_digest(hal, buf, session).await,
            Err(e) => Err(e),
        };
        self.flush(hal, buf, session).await?;
        r
    }

    /// Seal `secret` (1..=[`MAX_SEALED`] bytes) below `parent`, so that
    /// only `policy` opens it.
    pub async fn seal<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        parent: u32,
        secret: &[u8],
        policy: &[u8; POLICY_SIZE],
    ) -> Result<Sealed> {
        if secret.is_empty() || secret.len() > MAX_SEALED {
            return Err(Invalid::SecretLength(secret.len()).into());
        }
        object::seal(buf, parent, secret, policy)?;
        let len = self.transmit_cmd(hal, buf, 8).await?;
        let (private, public) = object::sealed(&buf[..len])?;
        let too_long = BadResponse::Truncated {
            got: MAX_PRIVATE,
            want: private.len() as u32,
        };
        Ok(Sealed::new(private, public).ok_or(too_long)?)
    }

    /// Load what [`seal`](Self::seal) made below the same parent. Returns
    /// its handle.
    pub async fn load<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        parent: u32,
        sealed: &Sealed,
    ) -> Result<u32> {
        object::load(buf, parent, sealed.private(), sealed.public())?;
        let len = self.transmit_cmd(hal, buf, 4).await?;
        Ok(object::handle(&buf[..len])?)
    }

    /// Open a sealed secret with the PCRs as they are now: load it, prove
    /// the policy and ask. `Fault::Rc` with
    /// [`Rc::POLICY_FAIL`](crate::wire::Rc::POLICY_FAIL) if they are not
    /// what it was sealed to. Copies the secret to `out` and returns its
    /// length. Leaves no handle behind.
    #[expect(clippy::too_many_arguments, reason = "one TPM2 operation's parameters")]
    pub async fn unseal<H: Hal>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        parent: u32,
        sealed: &Sealed,
        bank: Alg,
        pcrs: u32,
        out: &mut [u8; MAX_SEALED],
    ) -> Result<usize> {
        let item = self.load(hal, buf, parent, sealed).await?;
        let session = match self.start_session(hal, buf, SessionType::Policy).await {
            Ok(s) => s,
            Err(e) => {
                self.flush(hal, buf, item).await?;
                return Err(e);
            }
        };
        let mut r = self.policy_pcr(hal, buf, session, None, bank, pcrs).await;
        if r.is_ok() {
            r = object::unseal(buf, item, session)
                .map(|_| ())
                .map_err(Into::into);
        }
        let r = match r {
            Ok(()) => self.transmit_cmd(hal, buf, 6).await,
            Err(e) => Err(e),
        };
        let r = match r {
            Ok(len) => object::unsealed(&buf[..len])
                .map_err(Into::into)
                .and_then(|s| {
                    let to = out
                        .get_mut(..s.len())
                        .ok_or(BadResponse::DigestSize(s.len() as u16))?;
                    to.copy_from_slice(s);
                    Ok(s.len())
                }),
            Err(e) => Err(e),
        };
        // The secret was in there.
        buf.fill(0);
        // A session ends with the command that used it, but only if that
        // one succeeded.
        if r.is_err() {
            self.flush(hal, buf, session).await?;
        }
        self.flush(hal, buf, item).await?;
        r
    }

    /// `tpm2_flush_context`.
    pub async fn flush<H: Hal>(&mut self, hal: &H, buf: &mut [u8], handle: u32) -> Result<()> {
        object::flush(buf, handle)?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }

    /// `TPM2_PCR_Reset`, for 16 and 23.
    pub async fn pcr_reset<H: Hal>(&mut self, hal: &H, buf: &mut [u8], pcr: u32) -> Result<()> {
        if pcr >= PLATFORM_PCR {
            return Err(Invalid::Pcr(pcr).into());
        }
        object::pcr_reset(buf, pcr)?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }
}
