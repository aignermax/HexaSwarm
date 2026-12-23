//! MAVLink v2 framing: [`Encoder`] (with the sequence counter) and the streaming [`Parser`].
//!
//! Frame layout: `0xFD len incompat compat seq sysid compid msgid[3] payload[len] crc[2]`
//! (+ 13 signature bytes when incompat bit 0 is set). The checksum covers `len` to the payload
//! end, then CRC_EXTRA.

use super::Message;
use super::crc::frame_checksum;
use super::wire::trimmed_len;

pub const STX_V2: u8 = 0xFD;
const HEADER_LEN: usize = 10;
const CHECKSUM_LEN: usize = 2;
const SIGNATURE_LEN: usize = 13;
const INCOMPAT_SIGNED: u8 = 0x01;

/// Builds frames for one source (system id, component id).
#[derive(Clone, Debug)]
pub struct Encoder {
    pub sysid: u8,
    pub compid: u8,
    seq: u8,
}

impl Encoder {
    pub fn new(sysid: u8, compid: u8) -> Self {
        Self { sysid, compid, seq: 0 }
    }

    /// Start the sequence counter at `seq` (tests, or resuming a stream).
    pub fn with_seq(mut self, seq: u8) -> Self {
        self.seq = seq;
        self
    }

    pub fn next_seq(&self) -> u8 {
        self.seq
    }

    /// One unsigned v2 frame with a trimmed payload. Advances the sequence counter.
    pub fn encode(&mut self, msg: &Message) -> Vec<u8> {
        let payload = msg.payload();
        let len = trimmed_len(&payload);
        let id = msg.id().to_le_bytes();
        let mut out = Vec::with_capacity(HEADER_LEN + len + CHECKSUM_LEN);
        out.extend_from_slice(&[STX_V2, len as u8, 0, 0, self.seq, self.sysid, self.compid, id[0], id[1], id[2]]);
        out.extend_from_slice(&payload[..len]);
        let extra = Message::crc_extra(msg.id()).expect("every Message variant has a CRC_EXTRA");
        out.extend_from_slice(&frame_checksum(&out[1..], extra).to_le_bytes());
        self.seq = self.seq.wrapping_add(1);
        out
    }
}

/// A decoded frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub seq: u8,
    pub sysid: u8,
    pub compid: u8,
    pub message: Message,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ParserStats {
    pub frames: u64,
    pub crc_errors: u64,
    /// Well-formed frames of message ids this codec does not know (skipped whole, unchecked).
    pub unknown: u64,
    /// Bytes dropped while searching for a start byte.
    pub skipped_bytes: u64,
}

/// Streaming parser: feed it any chunking of the byte stream.
///
/// It resynchronises on garbage (searches for the next 0xFD) and rejects frames whose checksum
/// fails; after a bad checksum it restarts the search one byte after the false start byte, so a
/// real frame hidden behind garbage is usually found. Frames of unknown ids cannot be checked and
/// are skipped by their length field, so a false start byte followed by an unknown id swallows
/// up to 267 bytes, including real frames (as in the C library). Signatures (v2 signing) are skipped, not verified.
#[derive(Clone, Debug, Default)]
pub struct Parser {
    buf: Vec<u8>,
    stats: ParserStats,
}

impl Parser {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> ParserStats {
        self.stats
    }

    pub fn push(&mut self, bytes: &[u8]) -> Vec<Frame> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        while let Some(step) = self.next_frame() {
            if let Some(f) = step {
                out.push(f);
            }
        }
        out
    }

    /// `None`: need more bytes. `Some(None)`: consumed something that was not a frame.
    fn next_frame(&mut self) -> Option<Option<Frame>> {
        let Some(start) = self.buf.iter().position(|&b| b == STX_V2) else {
            self.stats.skipped_bytes += self.buf.len() as u64;
            self.buf.clear();
            return None;
        };
        if start > 0 {
            self.stats.skipped_bytes += start as u64;
            self.buf.drain(..start);
        }
        if self.buf.len() < HEADER_LEN {
            return None;
        }
        let len = self.buf[1] as usize;
        let incompat = self.buf[2];
        if incompat & !INCOMPAT_SIGNED != 0 {
            return Some(self.drop_start_byte());
        }
        let signature = if incompat & INCOMPAT_SIGNED != 0 { SIGNATURE_LEN } else { 0 };
        let total = HEADER_LEN + len + CHECKSUM_LEN + signature;
        if self.buf.len() < total {
            return None;
        }
        let id = u32::from_le_bytes([self.buf[7], self.buf[8], self.buf[9], 0]);
        let Some(extra) = Message::crc_extra(id) else {
            self.stats.unknown += 1;
            self.buf.drain(..total);
            return Some(None);
        };
        let end = HEADER_LEN + len;
        let received = u16::from_le_bytes([self.buf[end], self.buf[end + 1]]);
        if frame_checksum(&self.buf[1..end], extra) != received {
            self.stats.crc_errors += 1;
            return Some(self.drop_start_byte());
        }
        let message = Message::decode(id, &self.buf[HEADER_LEN..end]).expect("known id decodes");
        let frame = Frame { seq: self.buf[4], sysid: self.buf[5], compid: self.buf[6], message };
        self.buf.drain(..total);
        self.stats.frames += 1;
        Some(Some(frame))
    }

    fn drop_start_byte(&mut self) -> Option<Frame> {
        self.buf.drain(..1);
        self.stats.skipped_bytes += 1;
        None
    }
}
