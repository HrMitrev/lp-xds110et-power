//! High-speed frame parser for the XDS110 EnergyTrace 256 kS/s stream.

use crate::config::{FRAME_LEN, SAMPLES_PER_FRAME};
use crate::protocol::signed24;

/// Header bytes `[2..6]` of every valid 1030-byte EnergyTrace analog frame:
/// payload length `1024` (`0x0400` u16le) followed by `0x00, 0x00`.
const FRAME_LEN_AND_FLAGS: [u8; 4] = [0x00, 0x04, 0x00, 0x00];

/// A single sample from the EnergyTrace stream
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    pub adc: i32,
    pub status: u8,
}

/// Parses bulk IN frames from the stream byte buffer with read-cursor compaction
/// and zero per-frame heap allocations.
pub struct FrameParser {
    buf: Vec<u8>,
    head: usize,
    preamble_seen: bool,
    expected_preamble: [u8; 3],
    last_seq: Option<u8>,
    bad_status_samples: u64,
    scratch: [Sample; SAMPLES_PER_FRAME],
}

impl Default for FrameParser {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameParser {
    pub fn new() -> Self {
        Self::with_setup_freq(48_000)
    }

    pub fn with_setup_freq(freq: u32) -> Self {
        let f = (freq as u16).to_le_bytes();
        Self {
            buf: Vec::with_capacity(64 * 1024),
            head: 0,
            preamble_seen: false,
            expected_preamble: [0x35, f[0], f[1]],
            last_seq: None,
            bad_status_samples: 0,
            scratch: [Sample { adc: 0, status: 0 }; SAMPLES_PER_FRAME],
        }
    }

    /// Number of samples whose lower status nibble was non-zero (indicates byte misalignment).
    pub fn bad_status_samples(&self) -> u64 {
        self.bad_status_samples
    }

    /// Push incoming chunk of bytes
    pub fn push_chunk(&mut self, chunk: &[u8]) {
        if self.head == self.buf.len() {
            self.buf.clear();
            self.head = 0;
        }
        self.buf.extend_from_slice(chunk);
    }

    #[inline]
    fn is_valid_frame_header(slice: &[u8]) -> bool {
        slice.len() >= 6 && slice[0] == 0x68 && slice[2..6] == FRAME_LEN_AND_FLAGS
    }

    /// Parse all complete frames in the internal buffer, invoking `on_frame(lost, samples)`
    /// for each frame without allocating per frame.
    pub fn parse_each<E>(
        &mut self,
        mut on_frame: impl FnMut(u32, &[Sample; SAMPLES_PER_FRAME]) -> Result<(), E>,
    ) -> Result<(), E> {
        let mut pos = self.head;
        let len = self.buf.len();

        while pos < len {
            let rem = len - pos;

            // Check for initial 3-byte sync preamble `[0x35, freq_lo, freq_hi]`
            if !self.preamble_seen && self.buf[pos] == 0x35 {
                if rem < 3 {
                    break;
                }
                let matches_expected = self.buf[pos..pos + 3] == self.expected_preamble;
                let followed_by_frame =
                    rem >= 9 && Self::is_valid_frame_header(&self.buf[pos + 3..]);
                if matches_expected || followed_by_frame {
                    self.preamble_seen = true;
                    pos += 3;
                    continue;
                }
            }

            // Need a full 1030-byte frame before decoding
            if rem < FRAME_LEN {
                break;
            }

            // Verify magic byte AND payload length/flags bytes to avoid false-sync on 0x68 data
            if !Self::is_valid_frame_header(&self.buf[pos..]) {
                pos += 1;
                continue;
            }

            let seq = self.buf[pos + 1];
            let lost = match self.last_seq {
                Some(last) => seq.wrapping_sub(last).wrapping_sub(1) as u32,
                None => 0,
            };
            self.last_seq = Some(seq);

            // Parse 256 big-endian 32-bit words starting at offset pos + 6
            let payload_start = pos + 6;
            for (i, slot) in self.scratch.iter_mut().enumerate() {
                let off = payload_start + i * 4;
                let word = u32::from_be_bytes([
                    self.buf[off],
                    self.buf[off + 1],
                    self.buf[off + 2],
                    self.buf[off + 3],
                ]);
                let status = (word & 0xFF) as u8;
                if (status & 0x0F) != 0 {
                    self.bad_status_samples += 1;
                }
                *slot = Sample {
                    adc: signed24(word >> 8),
                    status,
                };
            }

            pos += FRAME_LEN;
            self.head = pos;
            on_frame(lost, &self.scratch)?;
        }

        self.head = pos;
        self.compact_if_needed();
        Ok(())
    }

    fn compact_if_needed(&mut self) {
        if self.head == self.buf.len() {
            self.buf.clear();
            self.head = 0;
        } else if self.head >= 16 * 1024 && self.head * 2 >= self.buf.len() {
            self.buf.drain(..self.head);
            self.head = 0;
        }
    }

    /// Convenience helper returning parsed frames as a `Vec` (primarily for tests).
    #[cfg(test)]
    pub fn parse_next_frames(&mut self) -> Vec<(u32, [Sample; SAMPLES_PER_FRAME])> {
        let mut results = Vec::new();
        let _ = self.parse_each::<std::convert::Infallible>(|lost, samples| {
            results.push((lost, *samples));
            Ok(())
        });
        results
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_frame(seq: u8) -> Vec<u8> {
        let mut frame = vec![0u8; FRAME_LEN];
        frame[0] = 0x68;
        frame[1] = seq;
        frame[2..6].copy_from_slice(&FRAME_LEN_AND_FLAGS);
        frame
    }

    #[test]
    fn test_preamble_and_frame_parsing() {
        let mut parser = FrameParser::new();

        // Push 3-byte preamble
        parser.push_chunk(&[0x35, 0x80, 0xbb]);

        let mut frame = make_frame(0x01);
        // Sample 0: ADC = 1000, Status = 0xd0
        let w0: u32 = (1000 << 8) | 0xd0;
        frame[6..10].copy_from_slice(&w0.to_be_bytes());

        parser.push_chunk(&frame);

        let parsed = parser.parse_next_frames();
        assert_eq!(parsed.len(), 1);
        let (lost, samples) = &parsed[0];
        assert_eq!(*lost, 0);
        assert_eq!(samples[0].adc, 1000);
        assert_eq!(samples[0].status, 0xd0);
        assert_eq!(parser.bad_status_samples(), 0);
    }

    #[test]
    fn test_sequence_loss_detection() {
        let mut parser = FrameParser::new();

        parser.push_chunk(&make_frame(10));
        let p1 = parser.parse_next_frames();
        assert_eq!(p1[0].0, 0);

        // Frame 2 has seq 13 (2 frames lost: 11 and 12)
        parser.push_chunk(&make_frame(13));
        let p2 = parser.parse_next_frames();
        assert_eq!(p2[0].0, 2);
    }

    #[test]
    fn test_resync_skips_spurious_0x68_bytes() {
        let mut parser = FrameParser::new();
        // Leading noise containing a false 0x68 magic without valid length/flags
        parser.push_chunk(&[0x12, 0x68, 0x05, 0xAA, 0xBB, 0xCC, 0xDD]);
        parser.push_chunk(&make_frame(7));

        let parsed = parser.parse_next_frames();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].0, 0);
    }

    #[test]
    fn test_detects_bad_status_nibble() {
        let mut parser = FrameParser::new();
        let mut frame = make_frame(0);
        // Low nibble 0x05 != 0 indicates misaligned ADC sample
        let w0: u32 = (500 << 8) | 0x15;
        frame[6..10].copy_from_slice(&w0.to_be_bytes());
        parser.push_chunk(&frame);

        let parsed = parser.parse_next_frames();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parser.bad_status_samples(), 1);
    }
}
