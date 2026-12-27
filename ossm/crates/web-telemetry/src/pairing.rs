//! Agreeing on a key with an app: the numeric comparison of Bluetooth LE
//! Secure Connections, with the app as initiator. See `docs/device-link.md`,
//! "Pairing Over The WebSocket". Who may pair, and when, is in
//! [`modes::access`].

use hkdf::Hkdf;
use hmac::{Hmac, Mac};
use modes::access::{AppId, AppName};
use p256::ecdh::diffie_hellman;
use p256::elliptic_curve::sec1::{FromEncodedPoint, ToEncodedPoint};
use p256::{EncodedPoint, PublicKey, SecretKey};
use sha2::{Digest, Sha256};

use crate::control::string_field;
use crate::secure::AccessKey;

/// X and Y of a point on P-256
pub const KEY_LENGTH: usize = 64;
pub const NONCE_LENGTH: usize = 16;
pub const COMMIT_LENGTH: usize = 32;

pub type PublicBytes = [u8; KEY_LENGTH];
pub type PairNonce = [u8; NONCE_LENGTH];

/// The first message of an app that wants to pair.
#[derive(Clone, Copy, Debug)]
pub struct Start {
    pub app: AppId,
    pub name: AppName,
    key: PublicKey,
    bytes: PublicBytes,
}

impl Start {
    /// `None` when something is missing, or the key is no point on the curve.
    pub fn parse(text: &str) -> Option<Self> {
        let bytes: PublicBytes = crate::secure::decode_base64(string_field(text, "key"))?;
        let point = EncodedPoint::from_untagged_bytes((&bytes).into());
        Some(Self {
            app: crate::update::parse_hex(string_field(text, "app")?)?,
            name: AppName::new(string_field(text, "name")?)?,
            key: Option::from(PublicKey::from_encoded_point(&point))?,
            bytes,
        })
    }
}

/// The machine's side of one attempt. Everything in it is used once.
pub struct Responder {
    secret: SecretKey,
    nonce: PairNonce,
    app_key: PublicKey,
    transcript: [u8; 32],
    pub key: PublicBytes,
}

fn hmac(key: &[u8], parts: &[&[u8]]) -> [u8; 32] {
    let mut mac = <Hmac<Sha256> as Mac>::new_from_slice(key).expect("HMAC takes any key length");
    parts.iter().for_each(|part| mac.update(part));
    mac.finalize().into_bytes().into()
}

impl Responder {
    /// Takes a while (a point multiplication).
    pub fn new(start: &Start, device: &[u8; 6], random: fn(&mut [u8])) -> Self {
        let secret = loop {
            let mut bytes = [0; 32];
            random(&mut bytes);
            // Out of range: one in 2^32
            if let Ok(secret) = SecretKey::from_slice(&bytes) {
                break secret;
            }
        };
        let mut nonce = [0; NONCE_LENGTH];
        random(&mut nonce);
        Self::with(start, device, secret, nonce)
    }

    fn with(start: &Start, device: &[u8; 6], secret: SecretKey, nonce: PairNonce) -> Self {
        let point = secret.public_key().to_encoded_point(false);
        let mut key = [0; KEY_LENGTH];
        key.copy_from_slice(&point.as_bytes()[1..]);
        let name = start.name.as_str().as_bytes();
        let transcript = Sha256::new()
            .chain_update(b"ossm-pair-v1")
            .chain_update(start.bytes)
            .chain_update(key)
            .chain_update(device)
            .chain_update(start.app)
            .chain_update([name.len() as u8])
            .chain_update(name)
            .finalize()
            .into();
        Self { secret, nonce, app_key: start.key, transcript, key }
    }

    /// Goes out before the app shows its nonce: neither side can choose the code.
    pub fn commit(&self) -> [u8; COMMIT_LENGTH] {
        hmac(&self.nonce, &[b"ossm-pair-v1 commit", &self.transcript])
    }

    /// Goes out after the app's nonce came.
    pub fn nonce(&self) -> &PairNonce {
        &self.nonce
    }

    /// The code both sides show.
    pub fn code(&self, app_nonce: &PairNonce) -> u32 {
        let mac = hmac(app_nonce, &[b"ossm-pair-v1 compare", &self.transcript, &self.nonce]);
        u32::from_be_bytes([mac[0], mac[1], mac[2], mac[3]]) % 1_000_000
    }

    /// The app's own key. Takes a while (a point multiplication).
    pub fn access_key(&self, app_nonce: &PairNonce) -> AccessKey {
        let shared = diffie_hellman(self.secret.to_nonzero_scalar(), self.app_key.as_affine());
        let mut salt = [0; 2 * NONCE_LENGTH];
        salt[..NONCE_LENGTH].copy_from_slice(app_nonce);
        salt[NONCE_LENGTH..].copy_from_slice(&self.nonce);
        let mut key = [0; 32];
        Hkdf::<Sha256>::new(Some(&salt), shared.raw_secret_bytes())
            .expand_multi_info(&[b"ossm-pair-v1 keys", &self.transcript], &mut key)
            .expect("32 bytes is a valid HKDF-SHA256 output length");
        key
    }
}

/// The nonce in the app's second message.
pub fn parse_nonce(text: &str) -> Option<PairNonce> {
    (string_field(text, "type")? == "pair").then_some(())?;
    crate::secure::decode_base64(string_field(text, "nonce"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::secure::decode_base64;
    use std::string::{String, ToString};

    /// Made with other code, see the file
    const EXAMPLE: &str = include_str!("../../../../docs/device-link/pairing.json");

    fn field(name: &str) -> &'static str {
        string_field(EXAMPLE, name).unwrap()
    }

    fn bytes<const N: usize>(name: &str) -> [u8; N] {
        decode_base64(Some(field(name))).unwrap()
    }

    fn start_text(key: &str) -> String {
        std::format!(r#"{{"type":"pair","app":"{}","name":"{}","key":"{key}"}}"#, field("app"), field("name"))
    }

    #[test]
    fn the_shared_example() {
        let start = Start::parse(&start_text(field("appKey"))).unwrap();
        let device = crate::update::parse_hex::<6>(field("device")).unwrap();
        let secret = SecretKey::from_slice(&bytes::<32>("ossmPrivate")).unwrap();
        let ossm = Responder::with(&start, &device, secret, bytes("ossmNonce"));
        assert_eq!(ossm.key, bytes("ossmKey"));
        assert_eq!(ossm.transcript, bytes("transcript"));
        assert_eq!(ossm.commit(), bytes("commit"));
        let nonce = bytes("appNonce");
        assert!(EXAMPLE.contains(&std::format!("\"code\": {},", ossm.code(&nonce))));
        assert_eq!(ossm.access_key(&nonce), bytes("key"));
        // Everything counts
        let other = Responder::with(
            &start, &[1; 6], SecretKey::from_slice(&bytes::<32>("ossmPrivate")).unwrap(), bytes("ossmNonce"),
        );
        assert_ne!(other.code(&nonce), ossm.code(&nonce));
        assert_ne!(other.access_key(&nonce), ossm.access_key(&nonce));
        assert_ne!(ossm.access_key(&[9; 16]), ossm.access_key(&nonce));
    }

    #[test]
    fn a_key_must_be_on_the_curve() {
        let good = field("appKey");
        assert!(Start::parse(&start_text(good)).is_some());
        for bad in [good.replacen("hiX", "hiY", 1), "AA==".to_string(), String::new(), std::format!("{}==", "A".repeat(86))] {
            assert!(Start::parse(&start_text(&bad)).is_none(), "{bad}");
        }
        for (from, to) in [(field("app"), "11223344"), (field("name"), ""), (field("name"), "123456789012345678901234x")] {
            assert!(Start::parse(&start_text(good).replacen(from, to, 1)).is_none());
        }
    }

    #[test]
    fn the_second_message() {
        assert_eq!(parse_nonce(r#"{"type":"pair","nonce":"AAECAwQFBgcICQoLDA0ODw=="}"#), Some(bytes("appNonce")));
        for bad in [r#"{"type":"pair","nonce":"AAEC"}"#, r#"{"type":"pair"}"#, r#"{"type":"handshake","nonce":"AAECAwQFBgcICQoLDA0ODw=="}"#] {
            assert_eq!(parse_nonce(bad), None);
        }
    }
}
