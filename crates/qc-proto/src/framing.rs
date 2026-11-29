//! Quad Cortex USB-HID report framing, message trailer codec, and bounded reassembly.
//!
//! Wire layout (see `PROTOCOL.md` §2):
//! - HID report (129 bytes incl. report ID):
//!   `[report_id: u8][chunk_len: u8 (0..=126)][flags: u8][payload: 126 bytes zero-padded]`
//! - Logical message:
//!   `<protobuf payload (raw or GZIP 1f 8b 08...)> + [command: u16 LE][reserved: u32 LE = 0][hash: u16 LE]`

use crate::descriptors::name_to_cmd;
use crate::error::{ProtoError, Result};
use crate::gzip::{DEFAULT_MAX_DECOMPRESSED_BYTES, GZIP_MAGIC, gunzip_bounded};

/// Input HID report ID (Quad Cortex -> Host).
pub const REPORT_QC_TO_HOST: u8 = 0x01;

/// Output HID report ID (Host -> Quad Cortex).
pub const REPORT_HOST_TO_QC: u8 = 0x02;

/// Continuation chunk flag (middle of a multi-report message).
pub const FLAG_MIDDLE: u8 = 0x00;

/// First chunk flag of a multi-report message.
pub const FLAG_FIRST: u8 = 0x40;

/// Final chunk flag of a multi-report message.
pub const FLAG_LAST: u8 = 0x80;

/// Single-report message flag (`FLAG_FIRST | FLAG_LAST`).
pub const FLAG_SINGLE: u8 = FLAG_FIRST | FLAG_LAST;

/// HID report body size in bytes (excluding the leading report ID byte).
pub const REPORT_SIZE: usize = 128;

/// Full HID write/read buffer size in bytes (`report_id` + 128-byte report body).
pub const REPORT_BUF_SIZE: usize = 1 + REPORT_SIZE;

/// Maximum payload bytes carried in a single HID report (`128 - 2 = 126`).
pub const CHUNK_MAX: usize = REPORT_SIZE - 2;

/// Fixed message trailer size in bytes (`[command: u16 LE][reserved: u32 LE][hash: u16 LE]`).
pub const TRAILER_SIZE: usize = 8;

/// Default maximum reassembly buffer size in bytes (4 MiB).
pub const DEFAULT_MAX_REASSEMBLY_BYTES: usize = 4 * 1024 * 1024;

/// Decoded Quad Cortex message frame (after trailer stripping and optional GZIP decompression).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedMessage {
    /// `CortexMessageType.Enum` command ID (`0..=72`).
    pub command: u16,
    /// Uncompressed protobuf message bytes.
    pub payload: Vec<u8>,
    /// Trailer payload hash (`0` on host -> QC requests).
    pub hash: u16,
}

/// Encode a protobuf payload + 8-byte little-endian trailer into a logical QC wire message.
pub fn encode_message(command: u16, proto_bytes: &[u8], hash: u16) -> Vec<u8> {
    let mut out = Vec::with_capacity(proto_bytes.len() + TRAILER_SIZE);
    out.extend_from_slice(proto_bytes);
    out.extend_from_slice(&command.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&hash.to_le_bytes());
    out
}

/// Encode a protobuf payload by command name (e.g. `"KeepAlive"`, `"Grid"`) + 8-byte trailer.
pub fn encode_named_message(command_name: &str, proto_bytes: &[u8], hash: u16) -> Result<Vec<u8>> {
    let cmd = name_to_cmd(command_name)
        .ok_or_else(|| ProtoError::UnknownCommandName(command_name.to_string()))?;
    Ok(encode_message(cmd, proto_bytes, hash))
}

/// Decode a logical QC wire message into `(command, uncompressed_protobuf_bytes, hash)`.
///
/// Automatically detects and decompresses GZIP-compressed payloads (`1f 8b 08...`),
/// bounded by [`DEFAULT_MAX_DECOMPRESSED_BYTES`].
pub fn decode_message(data: &[u8]) -> Result<DecodedMessage> {
    decode_message_bounded(data, DEFAULT_MAX_DECOMPRESSED_BYTES)
}

/// Decode a logical QC wire message with an explicit cap on GZIP decompression size.
pub fn decode_message_bounded(data: &[u8], max_decompressed: usize) -> Result<DecodedMessage> {
    if data.len() < TRAILER_SIZE {
        return Err(ProtoError::FrameTooShort { len: data.len() });
    }
    let split = data.len() - TRAILER_SIZE;
    let proto = &data[..split];
    let trailer = &data[split..];

    let command = u16::from_le_bytes([trailer[0], trailer[1]]);
    let _reserved = u32::from_le_bytes([trailer[2], trailer[3], trailer[4], trailer[5]]);
    let hash = u16::from_le_bytes([trailer[6], trailer[7]]);

    let payload = if proto.starts_with(&GZIP_MAGIC) {
        gunzip_bounded(proto, max_decompressed)?
    } else {
        proto.to_vec()
    };

    Ok(DecodedMessage {
        command,
        payload,
        hash,
    })
}

/// Split a full logical message into 129-byte HID report buffers (`[report_id, chunk_len, flags, payload..0]`).
pub fn message_to_reports(message: &[u8], report_id: u8) -> Vec<Vec<u8>> {
    message_to_report_arrays(message, report_id)
        .into_iter()
        .map(|arr| arr.to_vec())
        .collect()
}

/// Split a full logical message into fixed-size 129-byte HID report arrays.
pub fn message_to_report_arrays(message: &[u8], report_id: u8) -> Vec<[u8; REPORT_BUF_SIZE]> {
    if message.len() <= CHUNK_MAX {
        let mut buf = [0u8; REPORT_BUF_SIZE];
        buf[0] = report_id;
        buf[1] = message.len() as u8;
        buf[2] = FLAG_SINGLE;
        buf[3..3 + message.len()].copy_from_slice(message);
        return vec![buf];
    }

    let total_chunks = message.len().div_ceil(CHUNK_MAX);
    let mut reports = Vec::with_capacity(total_chunks);
    let mut offset = 0usize;
    let mut index = 0usize;

    while offset < message.len() {
        let end = (offset + CHUNK_MAX).min(message.len());
        let part = &message[offset..end];
        let flag = if end >= message.len() {
            FLAG_LAST
        } else if index == 0 {
            FLAG_FIRST
        } else {
            FLAG_MIDDLE
        };

        let mut buf = [0u8; REPORT_BUF_SIZE];
        buf[0] = report_id;
        buf[1] = part.len() as u8;
        buf[2] = flag;
        buf[3..3 + part.len()].copy_from_slice(part);
        reports.push(buf);

        offset = end;
        index += 1;
    }

    reports
}

/// Bounded multi-report HID message reassembler.
///
/// Enforces a hard `max_bytes` ceiling on both buffered payload length and heap allocation:
/// - Malformed or unterminated `FLAG_FIRST` + infinite `FLAG_MIDDLE` streams are aborted and
///   deallocated immediately once `max_bytes` would be exceeded.
/// - Orphan `FLAG_MIDDLE` / `FLAG_LAST` chunks (e.g. mid-stream attach or trailing chunks after
///   an overflow reset) are safely ignored rather than accumulated or emitted as corrupt tails.
/// - A new `FLAG_FIRST` or `FLAG_SINGLE` cleanly discards any incomplete prior frame and starts fresh.
#[derive(Debug, Clone)]
pub struct Reassembler {
    buf: Vec<u8>,
    max_bytes: usize,
    in_frame: bool,
    overflow_count: u64,
    dropped_count: u64,
}

impl Default for Reassembler {
    fn default() -> Self {
        Self::new()
    }
}

impl Reassembler {
    /// Create a reassembler with [`DEFAULT_MAX_REASSEMBLY_BYTES`] (4 MiB) buffer cap.
    pub fn new() -> Self {
        Self::with_max_buffer(DEFAULT_MAX_REASSEMBLY_BYTES)
    }

    /// Create a reassembler with an explicit maximum reassembly buffer cap in bytes.
    pub fn with_max_buffer(max_bytes: usize) -> Self {
        Self {
            buf: Vec::new(),
            max_bytes,
            in_frame: false,
            overflow_count: 0,
            dropped_count: 0,
        }
    }

    /// Maximum reassembly buffer size in bytes.
    pub fn max_buffer(&self) -> usize {
        self.max_bytes
    }

    /// Current buffered bytes awaiting `FLAG_LAST`.
    pub fn buffered_len(&self) -> usize {
        self.buf.len()
    }

    /// Current heap capacity of the internal reassembly buffer.
    pub fn buffered_capacity(&self) -> usize {
        self.buf.capacity()
    }

    /// Whether the reassembler is currently mid-frame (after `FLAG_FIRST`, before `FLAG_LAST`).
    pub fn in_frame(&self) -> bool {
        self.in_frame
    }

    /// Number of frames aborted due to exceeding `max_buffer()`.
    pub fn overflow_count(&self) -> u64 {
        self.overflow_count
    }

    /// Number of abandoned frames or orphan continuation chunks dropped.
    pub fn dropped_count(&self) -> u64 {
        self.dropped_count
    }

    /// Clear any partial frame and release internal buffer capacity.
    pub fn reset(&mut self) {
        self.buf = Vec::new();
        self.in_frame = false;
    }

    /// Feed a 129-byte report buffer that includes the leading `report_id` byte.
    pub fn push_report(&mut self, report_with_id: &[u8]) -> Result<Option<Vec<u8>>> {
        self.feed(report_with_id, true)
    }

    /// Feed a 128-byte report body without a leading `report_id` byte (`[chunk_len, flags, payload...]`).
    pub fn push_payload(&mut self, report_without_id: &[u8]) -> Result<Option<Vec<u8>>> {
        self.feed(report_without_id, false)
    }

    /// Feed a raw HID report (`has_report_id = true` when byte 0 is the report ID, `false` when
    /// byte 0 is `chunk_len`). Returns `Ok(Some(message))` when a complete message finishes.
    pub fn feed(&mut self, report: &[u8], has_report_id: bool) -> Result<Option<Vec<u8>>> {
        let body = if has_report_id {
            if report.is_empty() {
                return Err(ProtoError::InvalidReport {
                    reason: "empty report buffer".into(),
                });
            }
            &report[1..]
        } else {
            report
        };

        if body.len() < 2 {
            return Err(ProtoError::InvalidReport {
                reason: format!("report body too short ({} bytes; need >= 2)", body.len()),
            });
        }

        let chunk_len = body[0] as usize;
        let flags = body[1];

        if flags & !FLAG_SINGLE != 0 {
            return Err(ProtoError::InvalidReport {
                reason: format!("unknown report flags: 0x{flags:02x}"),
            });
        }
        if chunk_len > CHUNK_MAX {
            return Err(ProtoError::InvalidReport {
                reason: format!("chunk_len {chunk_len} exceeds CHUNK_MAX ({CHUNK_MAX})"),
            });
        }
        if 2 + chunk_len > body.len() {
            return Err(ProtoError::InvalidReport {
                reason: format!(
                    "chunk_len {chunk_len} exceeds available report bytes ({})",
                    body.len() - 2
                ),
            });
        }

        let payload = &body[2..2 + chunk_len];

        if flags & FLAG_FIRST != 0 {
            // Starting a new frame discards any incomplete prior frame and frees its buffer.
            if self.in_frame {
                self.buf = Vec::new();
                self.in_frame = false;
                self.dropped_count += 1;
            }

            if payload.len() > self.max_bytes {
                self.overflow_count += 1;
                self.dropped_count += 1;
                return Err(ProtoError::ReassemblyOverflow {
                    max_bytes: self.max_bytes,
                    attempted: payload.len(),
                });
            }

            if flags & FLAG_LAST != 0 {
                // FLAG_SINGLE: single-chunk complete message, zero persistent buffer allocation.
                return Ok(Some(payload.to_vec()));
            }

            self.append_bounded(payload);
            self.in_frame = true;
            return Ok(None);
        }

        // Continuation chunk: FLAG_MIDDLE (0x00) or FLAG_LAST (0x80).
        if !self.in_frame {
            self.dropped_count += 1;
            return Ok(None);
        }

        let attempted = self.buf.len().saturating_add(payload.len());
        if attempted > self.max_bytes {
            self.buf = Vec::new();
            self.in_frame = false;
            self.overflow_count += 1;
            self.dropped_count += 1;
            return Err(ProtoError::ReassemblyOverflow {
                max_bytes: self.max_bytes,
                attempted,
            });
        }

        self.append_bounded(payload);

        if flags & FLAG_LAST != 0 {
            self.in_frame = false;
            let completed = std::mem::take(&mut self.buf);
            Ok(Some(completed))
        } else {
            Ok(None)
        }
    }

    fn append_bounded(&mut self, payload: &[u8]) {
        let needed = payload.len();
        if needed == 0 {
            return;
        }
        if self.buf.capacity() - self.buf.len() < needed {
            let grown = self
                .buf
                .capacity()
                .max(CHUNK_MAX)
                .saturating_mul(2)
                .max(self.buf.len() + needed)
                .min(self.max_bytes);
            self.buf.reserve_exact(grown - self.buf.len());
        }
        self.buf.extend_from_slice(payload);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gzip::gzip_bytes;

    #[test]
    fn encode_and_decode_message_roundtrip() {
        let proto = b"\x08\x01\x18\x01";
        let raw = encode_message(32, proto, 0x1234);
        assert_eq!(raw.len(), proto.len() + TRAILER_SIZE);

        let decoded = decode_message(&raw).expect("decode should succeed");
        assert_eq!(decoded.command, 32);
        assert_eq!(decoded.payload, proto);
        assert_eq!(decoded.hash, 0x1234);
    }

    #[test]
    fn decode_message_auto_gunzips_compressed_payload() {
        let original: Vec<u8> = (0..1024).map(|i| (i % 251) as u8).collect();
        let compressed = gzip_bytes(&original);
        let framed = encode_message(51, &compressed, 0xbeef);

        let decoded = decode_message(&framed).expect("auto-gunzip decode");
        assert_eq!(decoded.command, 51);
        assert_eq!(decoded.hash, 0xbeef);
        assert_eq!(decoded.payload, original);
    }

    #[test]
    fn decode_message_rejects_short_frames() {
        for len in 0..TRAILER_SIZE {
            let short = vec![0u8; len];
            let err = decode_message(&short).unwrap_err();
            assert!(matches!(err, ProtoError::FrameTooShort { len: l } if l == len));
        }
    }

    #[test]
    fn single_and_multi_report_chunking_and_reassembly() {
        let mut rx = Reassembler::new();

        // Boundary sizes: 0, 1, 126 (SINGLE), 127 (FIRST+LAST), 252 (FIRST+LAST), 253 (FIRST+MIDDLE+LAST), 1000
        for size in [0usize, 1, 126, 127, 252, 253, 1000] {
            let payload: Vec<u8> = (0..size).map(|i| (i * 7 + 3) as u8).collect();
            let msg = encode_message(15, &payload, 0x0042);
            let reports = message_to_reports(&msg, REPORT_HOST_TO_QC);

            if msg.len() <= CHUNK_MAX {
                assert_eq!(reports.len(), 1);
                assert_eq!(reports[0][2], FLAG_SINGLE);
            } else {
                assert!(reports.len() >= 2);
                assert_eq!(reports[0][2], FLAG_FIRST);
                for mid in &reports[1..reports.len() - 1] {
                    assert_eq!(mid[2], FLAG_MIDDLE);
                }
                assert_eq!(reports.last().unwrap()[2], FLAG_LAST);
            }

            let mut completed = Vec::new();
            for rep in &reports {
                assert_eq!(rep.len(), REPORT_BUF_SIZE);
                assert_eq!(rep[0], REPORT_HOST_TO_QC);
                if let Some(done) = rx.feed(rep, true).expect("valid report") {
                    completed.push(done);
                }
            }
            assert_eq!(completed.len(), 1);
            assert_eq!(completed[0], msg);
            assert_eq!(rx.buffered_len(), 0);
            assert_eq!(rx.buffered_capacity(), 0);
        }
    }

    #[test]
    fn reassembler_supports_reports_without_report_id() {
        let mut rx = Reassembler::new();
        let msg = encode_message(10, &[0xaa; 300], 0);
        let reports = message_to_reports(&msg, REPORT_QC_TO_HOST);

        let mut got = None;
        for rep in &reports {
            if let Some(m) = rx.push_payload(&rep[1..]).expect("feed without id") {
                got = Some(m);
            }
        }
        assert_eq!(got.as_deref(), Some(msg.as_slice()));
    }

    #[test]
    fn bounded_reassembler_caps_memory_on_unterminated_stream_and_recovers() {
        let cap = 300usize;
        let mut rx = Reassembler::with_max_buffer(cap);

        // Start a frame with FLAG_FIRST (126 bytes).
        let mut first = [0u8; REPORT_BUF_SIZE];
        first[0] = REPORT_QC_TO_HOST;
        first[1] = CHUNK_MAX as u8;
        first[2] = FLAG_FIRST;
        first[3..3 + CHUNK_MAX].fill(0x11);
        assert_eq!(rx.push_report(&first).unwrap(), None);
        assert_eq!(rx.buffered_len(), 126);
        assert!(rx.buffered_capacity() <= cap);

        // Feed 10,000 middle chunks without FLAG_LAST — must overflow at chunk 3 (378 > 300),
        // free its buffer immediately, and keep memory strictly <= cap forever.
        let mut middle = [0u8; REPORT_BUF_SIZE];
        middle[0] = REPORT_QC_TO_HOST;
        middle[1] = CHUNK_MAX as u8;
        middle[2] = FLAG_MIDDLE;
        middle[3..3 + CHUNK_MAX].fill(0x22);

        // Second chunk: 126 + 126 = 252 <= 300 -> ok.
        assert_eq!(rx.push_report(&middle).unwrap(), None);
        assert_eq!(rx.buffered_len(), 252);
        assert!(rx.buffered_capacity() <= cap);

        // Third chunk: 252 + 126 = 378 > 300 -> overflow error & immediate reset!
        let err = rx.push_report(&middle).unwrap_err();
        assert!(matches!(
            err,
            ProtoError::ReassemblyOverflow {
                max_bytes: 300,
                attempted: 378
            }
        ));
        assert_eq!(rx.buffered_len(), 0);
        assert_eq!(rx.buffered_capacity(), 0);
        assert!(!rx.in_frame());
        assert_eq!(rx.overflow_count(), 1);

        // 10,000 more middle chunks + a trailing FLAG_LAST must NOT allocate or emit a corrupt tail.
        for _ in 0..10_000 {
            assert_eq!(rx.push_report(&middle).unwrap(), None);
            assert_eq!(rx.buffered_len(), 0);
            assert_eq!(rx.buffered_capacity(), 0);
        }
        let mut orphan_last = [0u8; REPORT_BUF_SIZE];
        orphan_last[0] = REPORT_QC_TO_HOST;
        orphan_last[1] = 10;
        orphan_last[2] = FLAG_LAST;
        assert_eq!(rx.push_report(&orphan_last).unwrap(), None);

        // Next valid multi-chunk message within cap must reassemble cleanly!
        let valid_msg = encode_message(32, &[0x55; 180], 7);
        let valid_reports = message_to_reports(&valid_msg, REPORT_QC_TO_HOST);
        let mut out = None;
        for r in &valid_reports {
            if let Some(m) = rx.push_report(r).unwrap() {
                out = Some(m);
            }
            assert!(rx.buffered_capacity() <= cap);
        }
        assert_eq!(out.as_deref(), Some(valid_msg.as_slice()));
    }

    #[test]
    fn reassembler_discards_abandoned_partial_frame_on_new_first() {
        let mut rx = Reassembler::with_max_buffer(1024);

        let mut abandoned_first = [0u8; REPORT_BUF_SIZE];
        abandoned_first[0] = REPORT_QC_TO_HOST;
        abandoned_first[1] = 50;
        abandoned_first[2] = FLAG_FIRST;
        abandoned_first[3..53].fill(0x99);
        assert_eq!(rx.push_report(&abandoned_first).unwrap(), None);
        assert_eq!(rx.buffered_len(), 50);

        // New message arrives before old one terminated -> old bytes discarded, new message intact.
        let fresh = encode_message(13, b"\x08\x01\x18\x03", 0);
        let fresh_reports = message_to_reports(&fresh, REPORT_QC_TO_HOST);
        let got = rx
            .push_report(&fresh_reports[0])
            .unwrap()
            .expect("single completes");
        assert_eq!(got, fresh);
        assert_eq!(rx.dropped_count(), 1);
        assert_eq!(rx.buffered_len(), 0);
    }

    #[test]
    fn reassembler_rejects_malformed_reports() {
        let mut rx = Reassembler::new();
        assert!(rx.push_report(&[]).is_err());
        assert!(rx.push_report(&[REPORT_QC_TO_HOST, 0]).is_err());
        // chunk_len > CHUNK_MAX (127 > 126)
        let mut bad_len = [0u8; REPORT_BUF_SIZE];
        bad_len[0] = REPORT_QC_TO_HOST;
        bad_len[1] = 127;
        bad_len[2] = FLAG_SINGLE;
        assert!(rx.push_report(&bad_len).is_err());
        // invalid flags bit
        let mut bad_flags = [0u8; REPORT_BUF_SIZE];
        bad_flags[0] = REPORT_QC_TO_HOST;
        bad_flags[1] = 4;
        bad_flags[2] = 0x01;
        assert!(rx.push_report(&bad_flags).is_err());
    }
}
