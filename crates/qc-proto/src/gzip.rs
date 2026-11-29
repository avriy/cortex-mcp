//! Pure-Rust, bounded RFC 1952 (GZIP) + RFC 1951 (DEFLATE) codec.
//!
//! Large Quad Cortex protobuf payloads (and sub-fields like `ModelRepo` or
//! `BinaryPreset`) are compressed with standard GZIP (`1f 8b 08`). Decompression
//! strictly enforces `max_output` before growing the output buffer so malformed
//! or malicious compressed frames can never exhaust memory.

use crate::error::{ProtoError, Result};

/// GZIP 3-byte magic header (`ID1=0x1f`, `ID2=0x8b`, `CM=0x08` deflate).
pub const GZIP_MAGIC: [u8; 3] = [0x1f, 0x8b, 0x08];

/// Default upper bound on decompressed payload size (16 MiB).
pub const DEFAULT_MAX_DECOMPRESSED_BYTES: usize = 16 * 1024 * 1024;

const FTEXT: u8 = 0x01;
const FHCRC: u8 = 0x02;
const FEXTRA: u8 = 0x04;
const FNAME: u8 = 0x08;
const FCOMMENT: u8 = 0x10;

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];
const CL_ORDER: [usize; 19] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
];

/// Decompress a GZIP stream (searching for the `1f 8b 08` magic if preceded by a prefix),
/// bounded by [`DEFAULT_MAX_DECOMPRESSED_BYTES`].
pub fn gunzip(data: &[u8]) -> Result<Vec<u8>> {
    gunzip_bounded(data, DEFAULT_MAX_DECOMPRESSED_BYTES)
}

/// Decompress a GZIP stream with an explicit maximum output size in bytes.
pub fn gunzip_bounded(data: &[u8], max_output: usize) -> Result<Vec<u8>> {
    let start = data
        .windows(3)
        .position(|w| w == GZIP_MAGIC)
        .ok_or_else(|| ProtoError::GzipDecode("gzip magic header not found".into()))?;
    let buf = &data[start..];
    if buf.len() < 10 {
        return Err(ProtoError::GzipDecode("gzip header truncated".into()));
    }
    let flg = buf[3];
    if flg & 0xe0 != 0 {
        return Err(ProtoError::GzipDecode(format!(
            "unsupported reserved gzip flags: 0x{flg:02x}"
        )));
    }
    let _ = FTEXT; // informational bit only
    let mut pos = 10usize;

    if flg & FEXTRA != 0 {
        if pos + 2 > buf.len() {
            return Err(ProtoError::GzipDecode("gzip FEXTRA length truncated".into()));
        }
        let xlen = u16::from_le_bytes([buf[pos], buf[pos + 1]]) as usize;
        pos += 2;
        if pos + xlen > buf.len() {
            return Err(ProtoError::GzipDecode("gzip FEXTRA data truncated".into()));
        }
        pos += xlen;
    }
    if flg & FNAME != 0 {
        while pos < buf.len() && buf[pos] != 0 {
            pos += 1;
        }
        if pos >= buf.len() {
            return Err(ProtoError::GzipDecode("gzip FNAME unterminated".into()));
        }
        pos += 1;
    }
    if flg & FCOMMENT != 0 {
        while pos < buf.len() && buf[pos] != 0 {
            pos += 1;
        }
        if pos >= buf.len() {
            return Err(ProtoError::GzipDecode("gzip FCOMMENT unterminated".into()));
        }
        pos += 1;
    }
    if flg & FHCRC != 0 {
        if pos + 2 > buf.len() {
            return Err(ProtoError::GzipDecode("gzip FHCRC truncated".into()));
        }
        pos += 2;
    }

    let mut reader = BitReader::new(&buf[pos..]);
    let out = inflate(&mut reader, max_output)?;
    reader.align_to_byte();

    // Always verify the 8-byte GZIP trailer (CRC32 + ISIZE).
    if reader.remaining_bytes() < 8 {
        return Err(ProtoError::GzipDecode("gzip 8-byte trailer truncated".into()));
    }
    let expected_crc = reader.read_u32_le()?;
    let expected_isize = reader.read_u32_le()?;
    let actual_crc = crc32(&out);
    if actual_crc != expected_crc {
        return Err(ProtoError::GzipDecode(format!(
            "gzip CRC32 mismatch: expected 0x{expected_crc:08x}, got 0x{actual_crc:08x}"
        )));
    }
    let actual_isize = (out.len() as u64 & 0xffff_ffff) as u32;
    if actual_isize != expected_isize {
        return Err(ProtoError::GzipDecode(format!(
            "gzip ISIZE mismatch: expected {expected_isize}, got {actual_isize}"
        )));
    }

    Ok(out)
}

/// Compress `data` into a standard RFC 1952 GZIP stream (using LZ77 + fixed Huffman).
pub fn gzip_bytes(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(18 + data.len());
    // 10-byte GZIP header: magic (1f 8b), deflate (08), flags=0, mtime=0, xfl=0, os=255.
    out.extend_from_slice(&[0x1f, 0x8b, 0x08, 0x00, 0, 0, 0, 0, 0x00, 0xff]);

    let mut bw = BitWriter::new(&mut out);
    // Single final block (BFINAL=1) using fixed Huffman codes (BTYPE=01).
    bw.write_bits(1, 1);
    bw.write_bits(0b01, 2);

    // Lightweight LZ77 hash table (3-byte sequences -> most recent offset).
    const HASH_BITS: usize = 12;
    const HASH_SIZE: usize = 1 << HASH_BITS;
    let mut head = [usize::MAX; HASH_SIZE];
    let mut prev = vec![usize::MAX; data.len().clamp(1, 32768)];
    let prev_mask = prev.len() - 1;

    let hash3 = |b: &[u8], i: usize| -> usize {
        (((b[i] as usize) << 8) ^ ((b[i + 1] as usize) << 4) ^ (b[i + 2] as usize))
            & (HASH_SIZE - 1)
    };

    let mut i = 0usize;
    while i < data.len() {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;

        if i + 3 <= data.len() {
            let h = hash3(data, i);
            let mut cand = head[h];
            head[h] = i;
            if !prev.is_empty() {
                prev[i & prev_mask] = cand;
            }

            let mut chain_steps = 0usize;
            while cand != usize::MAX && i > cand && i - cand <= 32768 && chain_steps < 16 {
                let max_l = (data.len() - i).min(258);
                if data[cand + best_len.min(max_l - 1)] == data[i + best_len.min(max_l - 1)] {
                    let mut l = 0usize;
                    while l < max_l && data[cand + l] == data[i + l] {
                        l += 1;
                    }
                    if l >= 3 && l > best_len {
                        best_len = l;
                        best_dist = i - cand;
                        if l == 258 {
                            break;
                        }
                    }
                }
                if prev.is_empty() {
                    break;
                }
                let next = prev[cand & prev_mask];
                if next >= cand {
                    break;
                }
                cand = next;
                chain_steps += 1;
            }
        }

        if best_len >= 3 {
            write_fixed_length_distance(&mut bw, best_len, best_dist);
            for step in 1..best_len {
                let pos = i + step;
                if pos + 3 <= data.len() {
                    let h = hash3(data, pos);
                    let prev_cand = head[h];
                    head[h] = pos;
                    if !prev.is_empty() {
                        prev[pos & prev_mask] = prev_cand;
                    }
                }
            }
            i += best_len;
        } else {
            write_fixed_literal(&mut bw, data[i] as u16);
            i += 1;
        }
    }

    // End-of-block symbol 256.
    write_fixed_literal(&mut bw, 256);
    bw.finish_byte();

    let crc = crc32(data);
    let isize_le = (data.len() as u64 & 0xffff_ffff) as u32;
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(&isize_le.to_le_bytes());
    out
}

fn write_fixed_literal(bw: &mut BitWriter<'_>, sym: u16) {
    match sym {
        0..=143 => bw.write_huffman_msb(0x30 + sym, 8),
        144..=255 => bw.write_huffman_msb(0x190 + (sym - 144), 9),
        256..=279 => bw.write_huffman_msb(sym - 256, 7),
        280..=287 => bw.write_huffman_msb(0xc0 + (sym - 280), 8),
        _ => unreachable!(),
    }
}

fn write_fixed_length_distance(bw: &mut BitWriter<'_>, len: usize, dist: usize) {
    let mut len_idx = 0usize;
    for (idx, &base) in LEN_BASE.iter().enumerate() {
        if len >= base as usize {
            len_idx = idx;
        } else {
            break;
        }
    }
    write_fixed_literal(bw, 257 + len_idx as u16);
    let extra_l = LEN_EXTRA[len_idx];
    if extra_l > 0 {
        bw.write_bits((len as u32) - (LEN_BASE[len_idx] as u32), extra_l);
    }

    let mut dist_idx = 0usize;
    for (idx, &base) in DIST_BASE.iter().enumerate() {
        if dist >= base as usize {
            dist_idx = idx;
        } else {
            break;
        }
    }
    bw.write_huffman_msb(dist_idx as u16, 5);
    let extra_d = DIST_EXTRA[dist_idx];
    if extra_d > 0 {
        bw.write_bits((dist as u32) - (DIST_BASE[dist_idx] as u32), extra_d);
    }
}

fn inflate(reader: &mut BitReader<'_>, max_output: usize) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    let fixed_lit = HuffmanTree::fixed_lit_len()?;
    let fixed_dist = HuffmanTree::fixed_dist()?;

    loop {
        let bfinal = reader.read_bits(1)?;
        let btype = reader.read_bits(2)?;

        match btype {
            0 => {
                // Uncompressed stored block.
                reader.align_to_byte();
                let len = reader.read_u16_le()? as usize;
                let nlen = reader.read_u16_le()? as usize;
                if (len ^ 0xffff) != nlen {
                    return Err(ProtoError::GzipDecode(
                        "stored block LEN/NLEN complement mismatch".into(),
                    ));
                }
                if out.len().saturating_add(len) > max_output {
                    return Err(ProtoError::DecompressedTooLarge {
                        max_bytes: max_output,
                    });
                }
                let slice = reader.read_exact_bytes(len)?;
                out.extend_from_slice(slice);
            }
            1 => {
                decode_huffman_block(reader, &fixed_lit, &fixed_dist, &mut out, max_output)?;
            }
            2 => {
                let (dyn_lit, dyn_dist) = read_dynamic_trees(reader)?;
                decode_huffman_block(reader, &dyn_lit, &dyn_dist, &mut out, max_output)?;
            }
            _ => {
                return Err(ProtoError::GzipDecode(
                    "invalid DEFLATE block type 3".into(),
                ));
            }
        }

        if bfinal == 1 {
            break;
        }
    }

    Ok(out)
}

fn read_dynamic_trees(reader: &mut BitReader<'_>) -> Result<(HuffmanTree, HuffmanTree)> {
    let hlit = reader.read_bits(5)? as usize + 257;
    let hdist = reader.read_bits(5)? as usize + 1;
    let hclen = reader.read_bits(4)? as usize + 4;
    if hlit > 286 || hdist > 32 {
        return Err(ProtoError::GzipDecode(
            "dynamic Huffman HLIT/HDIST out of range".into(),
        ));
    }

    let mut cl_lengths = [0u8; 19];
    for &sym in CL_ORDER.iter().take(hclen) {
        cl_lengths[sym] = reader.read_bits(3)? as u8;
    }
    let cl_tree = HuffmanTree::from_lengths(&cl_lengths)?;

    let total = hlit + hdist;
    let mut lengths = Vec::with_capacity(total);
    while lengths.len() < total {
        let sym = cl_tree.decode(reader)?;
        match sym {
            0..=15 => lengths.push(sym as u8),
            16 => {
                let prev = *lengths.last().ok_or_else(|| {
                    ProtoError::GzipDecode("repeat code 16 with no previous length".into())
                })?;
                let repeat = reader.read_bits(2)? as usize + 3;
                if lengths.len() + repeat > total {
                    return Err(ProtoError::GzipDecode(
                        "code length repeat overflows table".into(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, prev);
            }
            17 => {
                let repeat = reader.read_bits(3)? as usize + 3;
                if lengths.len() + repeat > total {
                    return Err(ProtoError::GzipDecode(
                        "zero repeat 17 overflows table".into(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, 0);
            }
            18 => {
                let repeat = reader.read_bits(7)? as usize + 11;
                if lengths.len() + repeat > total {
                    return Err(ProtoError::GzipDecode(
                        "zero repeat 18 overflows table".into(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, 0);
            }
            _ => {
                return Err(ProtoError::GzipDecode(format!(
                    "invalid code-length symbol {sym}"
                )));
            }
        }
    }

    let lit_tree = HuffmanTree::from_lengths(&lengths[..hlit])?;
    let dist_tree = HuffmanTree::from_lengths(&lengths[hlit..])?;
    Ok((lit_tree, dist_tree))
}

fn decode_huffman_block(
    reader: &mut BitReader<'_>,
    lit_tree: &HuffmanTree,
    dist_tree: &HuffmanTree,
    out: &mut Vec<u8>,
    max_output: usize,
) -> Result<()> {
    loop {
        let sym = lit_tree.decode(reader)?;
        match sym {
            0..=255 => {
                if out.len() >= max_output {
                    return Err(ProtoError::DecompressedTooLarge {
                        max_bytes: max_output,
                    });
                }
                out.push(sym as u8);
            }
            256 => break,
            257..=285 => {
                let idx = (sym - 257) as usize;
                let extra = LEN_EXTRA[idx];
                let length = LEN_BASE[idx] as usize + reader.read_bits(extra)? as usize;

                let dist_sym = dist_tree.decode(reader)? as usize;
                if dist_sym >= DIST_BASE.len() {
                    return Err(ProtoError::GzipDecode(format!(
                        "invalid distance symbol {dist_sym}"
                    )));
                }
                let dist_extra = DIST_EXTRA[dist_sym];
                let distance =
                    DIST_BASE[dist_sym] as usize + reader.read_bits(dist_extra)? as usize;
                if distance == 0 || distance > out.len() {
                    return Err(ProtoError::GzipDecode(format!(
                        "back-reference distance {distance} exceeds output length {}",
                        out.len()
                    )));
                }
                if out.len().saturating_add(length) > max_output {
                    return Err(ProtoError::DecompressedTooLarge {
                        max_bytes: max_output,
                    });
                }
                out.reserve(length);
                let start = out.len() - distance;
                for i in 0..length {
                    let b = out[start + i];
                    out.push(b);
                }
            }
            _ => {
                return Err(ProtoError::GzipDecode(format!(
                    "invalid literal/length symbol {sym}"
                )));
            }
        }
    }
    Ok(())
}

struct HuffmanTree {
    counts: [u16; 16],
    symbols: Vec<u16>,
}

impl HuffmanTree {
    fn from_lengths(lengths: &[u8]) -> Result<Self> {
        let mut counts = [0u16; 16];
        for &len in lengths {
            if len as usize > 15 {
                return Err(ProtoError::GzipDecode(format!(
                    "Huffman code length {len} exceeds 15"
                )));
            }
            if len > 0 {
                counts[len as usize] += 1;
            }
        }

        // Check oversubscribed tree.
        let mut left = 1i32;
        for &cnt in &counts[1..] {
            left <<= 1;
            left -= cnt as i32;
            if left < 0 {
                return Err(ProtoError::GzipDecode(
                    "oversubscribed Huffman tree".into(),
                ));
            }
        }

        let mut offsets = [0usize; 16];
        let mut total_syms = 0usize;
        for bits in 1..=15 {
            offsets[bits] = total_syms;
            total_syms += counts[bits] as usize;
        }

        let mut symbols = vec![0u16; total_syms];
        for (sym, &len) in lengths.iter().enumerate() {
            if len > 0 {
                let slot = offsets[len as usize];
                symbols[slot] = sym as u16;
                offsets[len as usize] += 1;
            }
        }

        Ok(Self { counts, symbols })
    }

    fn fixed_lit_len() -> Result<Self> {
        let mut lengths = [0u8; 288];
        lengths[0..=143].fill(8);
        lengths[144..=255].fill(9);
        lengths[256..=279].fill(7);
        lengths[280..=287].fill(8);
        Self::from_lengths(&lengths)
    }

    fn fixed_dist() -> Result<Self> {
        let lengths = [5u8; 32];
        Self::from_lengths(&lengths)
    }

    fn decode(&self, reader: &mut BitReader<'_>) -> Result<u16> {
        let mut code = 0i32;
        let mut first = 0i32;
        let mut index = 0usize;
        for len in 1..=15 {
            code |= reader.read_bits(1)? as i32;
            let count = self.counts[len] as i32;
            if code - count < first {
                return Ok(self.symbols[index + (code - first) as usize]);
            }
            index += count as usize;
            first += count;
            first <<= 1;
            code <<= 1;
        }
        Err(ProtoError::GzipDecode("invalid Huffman code".into()))
    }
}

struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    bit_buf: u64,
    bit_count: u8,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            bit_buf: 0,
            bit_count: 0,
        }
    }

    fn read_bits(&mut self, n: u8) -> Result<u32> {
        if n == 0 {
            return Ok(0);
        }
        while self.bit_count < n {
            if self.pos >= self.data.len() {
                return Err(ProtoError::GzipDecode(
                    "unexpected EOF in DEFLATE bitstream".into(),
                ));
            }
            self.bit_buf |= (self.data[self.pos] as u64) << self.bit_count;
            self.pos += 1;
            self.bit_count += 8;
        }
        let mask = (1u64 << n) - 1;
        let val = (self.bit_buf & mask) as u32;
        self.bit_buf >>= n;
        self.bit_count -= n;
        Ok(val)
    }

    fn align_to_byte(&mut self) {
        let drop_bits = self.bit_count % 8;
        self.bit_buf >>= drop_bits;
        self.bit_count -= drop_bits;
    }

    fn remaining_bytes(&self) -> usize {
        (self.bit_count as usize / 8) + (self.data.len() - self.pos)
    }

    fn next_aligned_byte(&mut self) -> Result<u8> {
        debug_assert_eq!(self.bit_count % 8, 0);
        if self.bit_count >= 8 {
            let b = (self.bit_buf & 0xff) as u8;
            self.bit_buf >>= 8;
            self.bit_count -= 8;
            Ok(b)
        } else if self.pos < self.data.len() {
            let b = self.data[self.pos];
            self.pos += 1;
            Ok(b)
        } else {
            Err(ProtoError::GzipDecode("unexpected EOF".into()))
        }
    }

    fn read_u16_le(&mut self) -> Result<u16> {
        let b0 = self.next_aligned_byte()?;
        let b1 = self.next_aligned_byte()?;
        Ok(u16::from_le_bytes([b0, b1]))
    }

    fn read_u32_le(&mut self) -> Result<u32> {
        let b0 = self.next_aligned_byte()?;
        let b1 = self.next_aligned_byte()?;
        let b2 = self.next_aligned_byte()?;
        let b3 = self.next_aligned_byte()?;
        Ok(u32::from_le_bytes([b0, b1, b2, b3]))
    }

    fn read_exact_bytes(&mut self, len: usize) -> Result<&'a [u8]> {
        debug_assert_eq!(self.bit_count % 8, 0);
        // Rewind buffered whole bytes back into `self.pos` so we can borrow a slice directly.
        let buffered_bytes = (self.bit_count / 8) as usize;
        self.pos -= buffered_bytes;
        self.bit_buf = 0;
        self.bit_count = 0;
        if self.pos + len > self.data.len() {
            return Err(ProtoError::GzipDecode(
                "stored block payload truncated".into(),
            ));
        }
        let slice = &self.data[self.pos..self.pos + len];
        self.pos += len;
        Ok(slice)
    }
}

struct BitWriter<'a> {
    out: &'a mut Vec<u8>,
    bit_buf: u32,
    bit_count: u8,
}

impl<'a> BitWriter<'a> {
    fn new(out: &'a mut Vec<u8>) -> Self {
        Self {
            out,
            bit_buf: 0,
            bit_count: 0,
        }
    }

    fn write_bits(&mut self, val: u32, n: u8) {
        self.bit_buf |= (val & ((1u32 << n) - 1)) << self.bit_count;
        self.bit_count += n;
        while self.bit_count >= 8 {
            self.out.push((self.bit_buf & 0xff) as u8);
            self.bit_buf >>= 8;
            self.bit_count -= 8;
        }
    }

    fn write_huffman_msb(&mut self, code: u16, n: u8) {
        for shift in (0..n).rev() {
            let bit = ((code >> shift) & 1) as u32;
            self.write_bits(bit, 1);
        }
    }

    fn finish_byte(&mut self) {
        if self.bit_count > 0 {
            self.out.push((self.bit_buf & 0xff) as u8);
            self.bit_buf = 0;
            self.bit_count = 0;
        }
    }
}

/// Standard IEEE 802.3 CRC-32 (`0xEDB88320` reflected polynomial).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_empty_and_small_and_repetitive() {
        for sample in [
            b"".as_slice(),
            b"hello quad cortex".as_slice(),
            &[0xab; 10_000],
        ] {
            let compressed = gzip_bytes(sample);
            assert_eq!(&compressed[..3], &GZIP_MAGIC);
            let decompressed = gunzip(&compressed).expect("gunzip failed");
            assert_eq!(decompressed, sample);
        }
    }

    #[test]
    fn decompresses_python_zlib_dynamic_and_stored_vectors() {
        // BTYPE=0 (stored block) generated by Python `zlib.compressobj(0, zlib.DEFLATED, 31)`.
        let gz_stored: &[u8] = &[
            31, 139, 8, 0, 0, 0, 0, 0, 4, 19, 1, 26, 0, 229, 255, 115, 116, 111, 114, 101, 100,
            32, 98, 108, 111, 99, 107, 32, 112, 97, 121, 108, 111, 97, 100, 32, 49, 50, 51, 52, 53,
            192, 35, 11, 27, 26, 0, 0, 0,
        ];
        assert_eq!(gunzip(gz_stored).unwrap(), b"stored block payload 12345");

        // BTYPE=2 (dynamic Huffman, 3110 bytes) generated by Python `zlib.compressobj(9, zlib.DEFLATED, 31)`.
        let gz_dyn: &[u8] = &[
            31, 139, 8, 0, 0, 0, 0, 0, 2, 19, 157, 214, 75, 74, 197, 64, 16, 70, 225, 185, 171,
            200, 18, 82, 175, 60, 132, 12, 28, 185, 12, 137, 218, 94, 2, 137, 87, 66, 28, 184, 123,
            65, 186, 198, 141, 103, 1, 103, 244, 127, 116, 215, 113, 127, 47, 251, 75, 255, 216,
            189, 173, 87, 185, 221, 207, 159, 229, 249, 123, 187, 214, 179, 123, 58, 190, 246, 237,
            99, 43, 103, 119, 91, 183, 207, 165, 239, 174, 179, 188, 238, 101, 233, 31, 142, 191,
            68, 154, 137, 100, 98, 53, 209, 102, 162, 153, 12, 53, 177, 102, 98, 153, 204, 53, 241,
            102, 226, 153, 104, 77, 162, 153, 68, 38, 81, 147, 161, 153, 12, 153, 76, 53, 25, 155,
            201, 152, 137, 212, 100, 106, 38, 83, 38, 94, 147, 185, 153, 204, 153, 140, 57, 37,
            153, 31, 236, 47, 0, 128, 0, 1, 2, 8, 8, 48, 32, 0, 129, 0, 5, 2, 24, 8, 112, 160, 192,
            129, 146, 119, 0, 56, 80, 224, 64, 129, 3, 5, 14, 20, 56, 80, 224, 64, 129, 3, 5, 14,
            12, 56, 48, 224, 192, 200, 135, 0, 28, 24, 112, 96, 192, 129, 1, 7, 6, 28, 24, 112, 96,
            192, 129, 3, 7, 14, 28, 56, 112, 224, 228, 50, 0, 14, 28, 56, 112, 224, 192, 129, 3, 7,
            14, 28, 56, 8, 224, 32, 128, 131, 0, 14, 2, 56, 8, 114, 34, 2, 7, 1, 28, 4, 112, 16,
            192, 65, 252, 203, 193, 47, 15, 255, 209, 1, 38, 12, 0, 0,
        ];
        let mut expected = Vec::new();
        for i in 0..60 {
            expected.extend_from_slice(
                format!(
                    "model_{i}: category=Guitar Amplifier gain={} treble={}\n",
                    i % 10,
                    (i * 3) % 10
                )
                .as_bytes(),
            );
        }
        let out = gunzip(gz_dyn).expect("dynamic huffman gunzip");
        assert_eq!(out, expected);
    }

    #[test]
    fn enforces_max_output_cap_against_bombs() {
        let big = vec![0u8; 64 * 1024];
        let compressed = gzip_bytes(&big);
        assert!(compressed.len() < 512);
        let err = gunzip_bounded(&compressed, 4096).unwrap_err();
        assert!(matches!(
            err,
            ProtoError::DecompressedTooLarge { max_bytes: 4096 }
        ));
    }
}
