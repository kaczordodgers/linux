// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Dj

use crate::store::crc16_ccitt_false;
use crate::xarm::{XarmReply as Reply, XarmRequest as Request};
use crate::xart_store::{Key, Store, MAX_VALUE};
use kernel::prelude::*;
use kernel::soc::apple::mailbox::Message;

pub(crate) use crate::proto::EP_XARM;

const OP_ROOT_READ: u8 = 0x00;
const OP_ROOT_WRITE: u8 = 0x01;
const OP_SESSION_READ: u8 = 0x05;
const OP_SESSION_WRITE: u8 = 0x06;
const OP_SESSION_DELETE: u8 = 0x07;
pub(crate) const OP_QUERY_PROTECTED: u8 = 0x0e;
const OP_GET_OS_UUID: u8 = 0x13;
const OP_NOTIFY_DISABLE_FIRST: u8 = 0x1d;
const OP_NOTIFY_DISABLE_LAST: u8 = 0x1f;

pub(crate) const STATUS_OK: u8 = 0x00;
const STATUS_UNAVAILABLE: u8 = 0x02;
pub(crate) const STATUS_FAILED: u8 = 0x16;

const ROOT_TYPE_BASE: u8 = 1;
const SESSION_TYPE_BASE: u8 = 3;

/// Root read prefixes its value with seventeen zero bytes.
const ROOT_READ_PREFIX: usize = 17;

/// `0x01` rejects when `(length >> 4) >= 0x7ff`.
const ROOT_WRITE_MAX: usize = 0x7fef;

impl Reply {
    fn ok(req: &Request, length: u16) -> Reply {
        Reply {
            tag: req.tag,
            status: STATUS_OK,
            length,
            args: [0; 3],
        }
    }

    fn fail(req: &Request, status: u8) -> Reply {
        Reply {
            tag: req.tag,
            status,
            length: 0,
            args: [0; 3],
        }
    }
}

pub(crate) fn is_silent(opcode: u8) -> bool {
    (OP_NOTIFY_DISABLE_FIRST..=OP_NOTIFY_DISABLE_LAST).contains(&opcode)
}

pub(crate) fn needs_buffers(opcode: u8) -> bool {
    opcode != OP_QUERY_PROTECTED
}

/// Requests that come with bytes in the outbound buffer. The length of any
/// other request says nothing about that buffer.
fn has_payload(opcode: u8) -> bool {
    matches!(
        opcode,
        OP_ROOT_WRITE | OP_SESSION_READ | OP_SESSION_WRITE | OP_SESSION_DELETE
    )
}

/// The host's view of the outbound buffer, which the enclave fills by DMA.
pub(crate) trait PayloadSlot {
    /// Copies the start of the buffer out; `false` once the buffers are gone.
    fn sample(&self, payload: &mut [u8]) -> bool;
    /// Fills the first `len` bytes with the poison again.
    fn repoison(&self, len: usize);
    /// Waits before the next sample.
    fn pause(&self);
}

/// Whether all of `payload` is there. A write names the checksum of its
/// payload, which the poison alone can fit by chance. The others send a random
/// record ID, which holds a word of poison only while a part of it is missing.
fn payload_landed(req: &Request, payload: &[u8], poison: u8) -> bool {
    match req.opcode {
        OP_ROOT_WRITE | OP_SESSION_WRITE => {
            payload.iter().any(|&b| b != poison)
                && crc16_ccitt_false(payload) == expected_crc(&req.args)
        }
        _ => !payload
            .chunks_exact(4)
            .any(|word| word.iter().all(|&b| b == poison)),
    }
}

/// Takes the payload of `req` from `slot` into `payload`, which has the length
/// that the request names. Returns how often it had to wait for it, or `None`
/// if the enclave wrote nothing.
///
/// The request is not ordered against the enclave's DMA (see
/// [`crate::transfer::take_header`]), so the payload can be missing, or only
/// partly there, when the request arrives. The buffer is poisoned again once
/// it was looked at: the enclave waits for the answer to this request, and the
/// next one must not take these bytes, such as another record's ID, for its
/// own. A payload that still looks incomplete after `attempts` samples is left
/// to the checks in [`service`].
pub(crate) fn take_payload(
    slot: &impl PayloadSlot,
    req: &Request,
    payload: &mut [u8],
    poison: u8,
    attempts: u32,
) -> Option<u32> {
    if payload.is_empty() || !has_payload(req.opcode) {
        return Some(0);
    }
    let mut waits = 0;
    loop {
        if !slot.sample(payload) {
            return None;
        }
        if payload_landed(req, payload, poison) || waits + 1 >= attempts {
            break;
        }
        slot.pause();
        waits += 1;
    }
    slot.repoison(payload.len());
    payload.iter().any(|&b| b != poison).then_some(waits)
}

fn root_key(args: &[u8; 3]) -> Key {
    Key::root(ROOT_TYPE_BASE + (args[0] & 1))
}

fn session_type(args: &[u8; 3]) -> u8 {
    SESSION_TYPE_BASE + (args[0] & 1)
}

fn expected_crc(args: &[u8; 3]) -> u16 {
    u16::from_le_bytes([args[1], args[2]])
}

fn uuid_from(bytes: &[u8]) -> [u8; 16] {
    let mut uuid = [0u8; 16];
    uuid.copy_from_slice(&bytes[..16]);
    uuid
}

pub(crate) struct Serviced {
    pub(crate) reply: Reply,
    pub(crate) reply_bytes: usize,
    pub(crate) read_key: Option<Key>,
}

impl Serviced {
    fn plain(reply: Reply, reply_bytes: usize) -> Self {
        Self {
            reply,
            reply_bytes,
            read_key: None,
        }
    }

    fn read_ok(reply: Reply, reply_bytes: usize, key: Key) -> Self {
        Self {
            reply,
            reply_bytes,
            read_key: Some(key),
        }
    }
}

/// Requests that change the store: a refusal of one means the enclave's state
/// was not persisted.
pub(crate) fn is_write(opcode: u8) -> bool {
    matches!(opcode, OP_ROOT_WRITE | OP_SESSION_WRITE | OP_SESSION_DELETE)
}

pub(crate) fn service(
    req: &Request,
    outbound: &[u8],
    inbound: &mut [u8],
    store: &mut Store,
    protected_data: bool,
    os_uuid: Option<[u8; 16]>,
) -> Serviced {
    match req.opcode {
        OP_ROOT_READ => {
            let key = root_key(&req.args);
            let value = match store.read(&key) {
                Ok(v) => v,
                Err(_) => return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
            };

            let Some(value) = value else {
                return Serviced::plain(Reply::ok(req, 0), 0);
            };
            let total = ROOT_READ_PREFIX + value.len();
            if total > inbound.len() {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            inbound[..ROOT_READ_PREFIX].fill(0);
            inbound[ROOT_READ_PREFIX..total].copy_from_slice(&value);

            Serviced::read_ok(Reply::ok(req, total as u16), total, key)
        }

        OP_ROOT_WRITE => {
            if (req.length as usize) > ROOT_WRITE_MAX || outbound.len() > MAX_VALUE {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            if crc16_ccitt_false(outbound) != expected_crc(&req.args) {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            match store.write(&root_key(&req.args), outbound) {
                Ok(()) => Serviced::plain(Reply::ok(req, 0), 0),
                Err(_) => Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
            }
        }

        OP_SESSION_READ => {
            if outbound.len() != 16 {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            let key = Key::new(session_type(&req.args), uuid_from(outbound));
            match store.read(&key) {
                Ok(Some(value)) => {
                    if value.len() > inbound.len() {
                        return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
                    }
                    inbound[..value.len()].copy_from_slice(&value);
                    Serviced::read_ok(Reply::ok(req, value.len() as u16), value.len(), key)
                }
                Ok(None) => Serviced::plain(Reply::ok(req, 0), 0),
                Err(_) => Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
            }
        }

        OP_SESSION_WRITE => {
            if outbound.len() < 16 {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            if crc16_ccitt_false(outbound) != expected_crc(&req.args) {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            let key = Key::new(session_type(&req.args), uuid_from(outbound));
            match store.write(&key, &outbound[16..]) {
                Ok(()) => Serviced::plain(Reply::ok(req, 0), 0),
                Err(_) => Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
            }
        }

        OP_SESSION_DELETE => {
            if outbound.len() < 16 {
                return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
            }
            let key = Key::new(session_type(&req.args), uuid_from(outbound));
            match store.delete(&key) {
                Ok(true) => Serviced::plain(Reply::ok(req, 0), 0),
                Ok(false) => Serviced::plain(Reply::ok(req, 0), 0),
                Err(_) => Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
            }
        }

        OP_QUERY_PROTECTED => {
            let mut reply = Reply::ok(req, 0);
            reply.args[0] = u8::from(protected_data);
            Serviced::plain(reply, 0)
        }

        OP_GET_OS_UUID => match os_uuid {
            Some(uuid) => {
                if inbound.len() < 16 {
                    return Serviced::plain(Reply::fail(req, STATUS_FAILED), 0);
                }
                inbound[..16].copy_from_slice(&uuid);
                // Reply length must echo the request, not the 16 flushed bytes; setting 16 is wrong.
                Serviced::plain(Reply::ok(req, req.length), 16)
            }
            None => Serviced::plain(Reply::fail(req, STATUS_UNAVAILABLE), 0),
        },

        _ => Serviced::plain(Reply::fail(req, STATUS_FAILED), 0),
    }
}

pub(crate) struct XarmRequest {
    pub(crate) tag: u8,
    pub(crate) opcode: u8,
    pub(crate) length: u16,
    pub(crate) args: [u8; 3],
}

pub(crate) struct XarmReply {
    pub(crate) tag: u8,
    pub(crate) status: u8,
    pub(crate) length: u16,
    pub(crate) args: [u8; 3],
}

pub(crate) fn decode_xarm(msg: &Message) -> XarmRequest {
    let b = msg.msg0.to_le_bytes();
    XarmRequest {
        tag: b[1],
        opcode: b[2],
        length: u16::from_le_bytes([b[3], b[4]]),
        args: [b[5], b[6], b[7]],
    }
}

pub(crate) fn encode_xarm_reply(reply: &XarmReply) -> Message {
    let len = reply.length.to_le_bytes();
    Message {
        msg0: u64::from_le_bytes([
            EP_XARM,
            reply.tag,
            reply.status,
            len[0],
            len[1],
            reply.args[0],
            reply.args[1],
            reply.args[2],
        ]),
        msg1: 0,
    }
}

static_assert!(EP_XARM == 0x13);

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_xarm)]
mod tests {
    use super::*;
    use core::cell::{Cell, RefCell};

    const POISON: u8 = 0x5a;
    const ATTEMPTS: u32 = 8;
    const LEN: usize = 32;

    /// An outbound buffer that the enclave's DMA fills from the start, while
    /// the host pauses between samples.
    struct Dma {
        buffer: RefCell<[u8; LEN]>,
        incoming: Cell<[u8; LEN]>,
        len: Cell<usize>,
        landed: Cell<usize>,
        per_pause: Cell<usize>,
        gone: Cell<bool>,
    }

    impl Dma {
        fn new() -> Dma {
            Dma {
                buffer: RefCell::new([POISON; LEN]),
                incoming: Cell::new([0; LEN]),
                len: Cell::new(0),
                landed: Cell::new(0),
                per_pause: Cell::new(0),
                gone: Cell::new(false),
            }
        }

        /// The enclave writes `bytes`: `now` of them are visible at once, and
        /// `per_pause` more after each pause.
        fn deliver(&self, bytes: &[u8], now: usize, per_pause: usize) {
            let mut incoming = [0; LEN];
            incoming[..bytes.len()].copy_from_slice(bytes);
            self.incoming.set(incoming);
            self.len.set(bytes.len());
            self.landed.set(0);
            self.per_pause.set(per_pause);
            self.land(now);
        }

        fn land(&self, bytes: usize) {
            let landed = core::cmp::min(self.landed.get() + bytes, self.len.get());
            self.buffer.borrow_mut()[..landed].copy_from_slice(&self.incoming.get()[..landed]);
            self.landed.set(landed);
        }
    }

    impl PayloadSlot for Dma {
        fn sample(&self, payload: &mut [u8]) -> bool {
            payload.copy_from_slice(&self.buffer.borrow()[..payload.len()]);
            !self.gone.get()
        }

        fn repoison(&self, len: usize) {
            self.buffer.borrow_mut()[..len].fill(POISON);
        }

        fn pause(&self) {
            self.land(self.per_pause.get());
        }
    }

    fn request(opcode: u8, length: usize, crc: u16) -> Request {
        let crc = crc.to_le_bytes();
        Request {
            tag: 1,
            opcode,
            length: length as u16,
            args: [0, crc[0], crc[1]],
        }
    }

    fn take(dma: &Dma, req: &Request, payload: &mut [u8]) -> Option<u32> {
        take_payload(dma, req, payload, POISON, ATTEMPTS)
    }

    #[test]
    fn a_late_record_id_is_not_the_last_ones() {
        let dma = Dma::new();
        let mut got = [0u8; 16];
        for opcode in [OP_SESSION_READ, OP_SESSION_DELETE] {
            let req = request(opcode, 16, 0);
            dma.deliver(&[0x11; 16], 16, 0);
            assert_eq!(take(&dma, &req, &mut got), Some(0));
            assert_eq!(got, [0x11; 16]);

            // The next request arrives before its record ID does.
            dma.deliver(&[0x22; 16], 0, 16);
            assert_eq!(take(&dma, &req, &mut got), Some(1));
            assert_eq!(got, [0x22; 16]);
        }
    }

    #[test]
    fn a_torn_record_id_is_taken_whole() {
        let dma = Dma::new();
        let mut got = [0u8; 16];
        dma.deliver(&[0x33; 16], 4, 4);
        let req = request(OP_SESSION_READ, 16, 0);
        assert_eq!(take(&dma, &req, &mut got), Some(3));
        assert_eq!(got, [0x33; 16]);
    }

    #[test]
    fn a_torn_write_is_taken_once_its_checksum_fits() {
        let dma = Dma::new();
        let mut value = [0x44u8; LEN];
        // A value may hold the poison.
        value[8..16].fill(POISON);
        let mut got = [0u8; LEN];
        for opcode in [OP_ROOT_WRITE, OP_SESSION_WRITE] {
            let req = request(opcode, LEN, crc16_ccitt_false(&value));
            dma.deliver(&value, 8, 12);
            assert_eq!(take(&dma, &req, &mut got), Some(2));
            assert_eq!(got, value);
        }
    }

    #[test]
    fn a_late_write_with_the_checksum_of_the_poison_is_waited_for() {
        let dma = Dma::new();
        // The generator polynomial, 0x11021, leaves the checksum as it is.
        let mut value = [POISON; LEN];
        value[8] ^= 0x01;
        value[9] ^= 0x10;
        value[10] ^= 0x21;
        let crc = crc16_ccitt_false(&value);
        assert_eq!(crc, crc16_ccitt_false(&[POISON; LEN]));
        let mut got = [0u8; LEN];
        for opcode in [OP_ROOT_WRITE, OP_SESSION_WRITE] {
            dma.deliver(&value, 0, LEN);
            assert_eq!(take(&dma, &request(opcode, LEN, crc), &mut got), Some(1));
            assert_eq!(got, value);
        }
    }

    #[test]
    fn a_write_with_a_wrong_checksum_is_left_to_the_service() {
        let dma = Dma::new();
        let value = [0x55u8; LEN];
        let mut got = [0u8; LEN];
        let req = request(OP_SESSION_WRITE, LEN, !crc16_ccitt_false(&value));
        dma.deliver(&value, LEN, 0);
        assert_eq!(take(&dma, &req, &mut got), Some(ATTEMPTS - 1));
        assert_eq!(got, value);
    }

    #[test]
    fn a_payload_that_never_comes_is_refused() {
        let dma = Dma::new();
        let mut got = [0u8; 16];
        let req = request(OP_SESSION_READ, 16, 0);
        assert_eq!(take(&dma, &req, &mut got), None);

        dma.deliver(&[0x66; 16], 16, 0);
        dma.gone.set(true);
        assert_eq!(take(&dma, &req, &mut got), None);
    }

    #[test]
    fn a_request_without_a_payload_does_not_wait_for_one() {
        let dma = Dma::new();
        let mut got = [0u8; 16];
        for opcode in [OP_ROOT_READ, OP_QUERY_PROTECTED, OP_GET_OS_UUID] {
            assert_eq!(take(&dma, &request(opcode, 16, 0), &mut got), Some(0));
        }
    }
}
