//! Standard UVC pieces the USB link needs, as pure functions: reassembling frames from
//! isochronous payloads, the probe/commit block, and reading the Y16 frame sizes out of the
//! video-streaming interface's class-specific descriptors (which is also how a MetroX is told
//! apart from a POP 4: both enumerate as 2207:110C, product "REVO_PRODUCT").
//!
//! References: USB Video Class 1.1, section 2.4.3.3 (payload header), 4.3.1.1 (probe/commit),
//! 3.9.2 (format and frame descriptors). MetroX specifics: `docs/protocol/metrox.md`.

/// UVC format index of Y16 on the MetroX depth function.
pub const Y16_FORMAT_INDEX: u8 = 2;
/// 5 fps in 100 ns units, the interval the MetroX streams at.
pub const FRAME_INTERVAL_5FPS: u32 = 2_000_000;
/// Length of a UVC 1.0/1.1 probe/commit block.
pub const PROBE_COMMIT_LEN: usize = 26;

/// Payload header bits (`bmHeaderInfo`).
pub const HEADER_FID: u8 = 0x01;
pub const HEADER_EOF: u8 = 0x02;
pub const HEADER_ERR: u8 = 0x40;

/// The `guidFormat` of Y16 (`'Y','1','6',' '` + the standard media-subtype suffix).
pub const GUID_Y16: [u8; 16] =
    [0x59, 0x31, 0x36, 0x20, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71];

/// Reassembles whole frames from isochronous packets, each packet = UVC payload header + data.
///
/// Rules (the same as `metrox_cap.c` in Sirgio Datum):
/// - a packet shorter than 2 bytes is ignored; a header length `< 2` or `> packet length` counts
///   as a bad packet and is otherwise ignored;
/// - when the FID bit differs from the previous packet's, the frame in progress ends first;
/// - the ERR bit marks the frame in progress as bad;
/// - the data after the header is appended; more data than `frame_bytes` marks the frame bad
///   (and the excess is not kept);
/// - the EOF bit ends the frame in progress after this packet's data, and the next packet's FID
///   is not compared with this one;
/// - an ended frame is *completed* when it has exactly `frame_bytes` bytes and is not bad,
///   *dropped* when it has any other non-zero length or is bad, and ignored when empty.
#[derive(Debug, Clone)]
pub struct PayloadAssembler {
    frame_bytes: usize,
    // implementation state
    buf: Vec<u8>,
    last_fid: Option<bool>,
    bad: bool,
    completed: u64,
    dropped: u64,
    bad_packets: u64,
}

impl PayloadAssembler {
    pub fn new(frame_bytes: usize) -> Self {
        Self {
            frame_bytes,
            buf: Vec::new(),
            last_fid: None,
            bad: false,
            completed: 0,
            dropped: 0,
            bad_packets: 0,
        }
    }

    /// Feeds one packet; returns the frames it completed (in order, usually zero or one).
    pub fn push(&mut self, packet: &[u8]) -> Vec<Vec<u8>> {
        if packet.len() < 2 {
            return Vec::new();
        }
        let hl = packet[0] as usize;
        let info = packet[1];
        if hl < 2 || hl > packet.len() {
            self.bad_packets += 1;
            return Vec::new();
        }

        let mut out = Vec::new();
        let fid = (info & HEADER_FID) != 0;
        // FID toggled: finish the frame in progress first.
        if let Some(last_fid) = self.last_fid {
            if fid != last_fid {
                out.extend(self.finish_frame_internal());
            }
        }
        self.last_fid = Some(fid);

        if (info & HEADER_ERR) != 0 {
            self.bad = true;
        }

        // Append data after the header.
        let dl = packet.len() - hl;
        if dl > 0 {
            if self.buf.len() + dl <= self.frame_bytes {
                self.buf.extend_from_slice(&packet[hl..]);
            } else {
                self.bad = true;
            }
        }

        // EOF ends the frame.
        if (info & HEADER_EOF) != 0 {
            let completed_frame = self.finish_frame_internal();
            self.last_fid = None;
            if let Some(frame) = completed_frame {
                out.push(frame);
            }
        }

        out
    }

    // Private helper: finish the current frame and update counters. Returns Some(frame) if completed, None otherwise.
    fn finish_frame_internal(&mut self) -> Option<Vec<u8>> {
        if self.buf.is_empty() && !self.bad {
            return None;
        }
        
        let result = if self.buf.len() == self.frame_bytes && !self.bad {
            self.completed += 1;
            Some(std::mem::take(&mut self.buf))
        } else {
            self.dropped += 1;
            std::mem::take(&mut self.buf); // Clear but don't return dropped frames
            None
        };
        
        self.bad = false;
        result
    }

    /// Forgets the frame in progress (after a stalled transfer ring was cancelled).
    pub fn reset(&mut self) {
        self.buf.clear();
        self.last_fid = None;
        self.bad = false;
    }

    pub fn completed(&self) -> u64 {
        self.completed
    }

    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    pub fn bad_packets(&self) -> u64 {
        self.bad_packets
    }
}

/// A probe/commit block: `bmHint` = 1 (keep the frame interval), `bFormatIndex`, `bFrameIndex`,
/// `dwFrameInterval` (little endian, 100 ns units); every other field 0.
pub fn probe_commit(format_index: u8, frame_index: u8, interval_100ns: u32) -> [u8; PROBE_COMMIT_LEN] {
    let mut block = [0u8; PROBE_COMMIT_LEN];
    block[0] = 1; // bmHint: keep the frame interval
    block[2] = format_index;
    block[3] = frame_index;
    block[4..8].copy_from_slice(&interval_100ns.to_le_bytes());
    block
}

/// `dwMaxVideoFrameSize` (bytes 18..22) and `dwMaxPayloadTransferSize` (22..26) of a probe
/// answer, for logging.
pub fn probe_sizes(block: &[u8; PROBE_COMMIT_LEN]) -> (u32, u32) {
    let frame_size = u32::from_le_bytes([block[18], block[19], block[20], block[21]]);
    let payload_size = u32::from_le_bytes([block[22], block[23], block[24], block[25]]);
    (frame_size, payload_size)
}

/// The Y16 format found in a video-streaming interface's class-specific descriptors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Y16Format {
    pub format_index: u8,
    /// `(bFrameIndex, wWidth, wHeight)` of every frame descriptor of that format, in order.
    pub frames: Vec<(u8, u16, u16)>,
}

/// Walks the concatenated class-specific descriptors of a VideoStreaming interface (what libusb
/// calls the interface's `extra` bytes): a sequence of `[bLength, bDescriptorType, ...]` records.
/// Records with `bDescriptorType == 0x24` (CS_INTERFACE) and `bDescriptorSubtype` (byte 2):
/// - `0x04` VS_FORMAT_UNCOMPRESSED: `bFormatIndex` @3, `guidFormat` @5..21;
/// - `0x05` VS_FRAME_UNCOMPRESSED: `bFrameIndex` @3, `wWidth` @5..7, `wHeight` @7..9 (LE);
///   a frame descriptor belongs to the closest preceding format descriptor.
///
/// Returns the first uncompressed format whose GUID is [`GUID_Y16`] with its frames. Stops at a
/// record with `bLength < 3` or running past the end; never panics on malformed input.
pub fn find_y16_format(extra: &[u8]) -> Option<Y16Format> {
    let mut pos = 0;
    let mut current_format_index: u8 = 0;
    let mut frames_for_current_format: Vec<(u8, u16, u16)> = Vec::new();

    while pos < extra.len() {
        let record_len = extra[pos] as usize;
        if record_len < 3 || pos + record_len > extra.len() {
            break;
        }

        let desc_type = extra[pos + 1];
        if desc_type == 0x24 {
            // CS_INTERFACE descriptor
            let subtype = extra[pos + 2];
            
            match subtype {
                0x04 => {
                    // VS_FORMAT_UNCOMPRESSED
                    current_format_index = extra[pos + 3];
                    
                    // Check if this is Y16 and collect frames for it
                    if pos + 5 + 16 <= extra.len() && &extra[pos + 5..pos + 21] == &GUID_Y16[..] {
                        // Found Y16 format, now collect all its frame descriptors
                        let mut y16_frames = Vec::new();
                        
                        // Continue scanning for frame descriptors belonging to this format
                        let mut next_pos = pos + record_len;
                        while next_pos < extra.len() {
                            let next_record_len = extra[next_pos] as usize;
                            if next_record_len < 3 || next_pos + next_record_len > extra.len() {
                                break;
                            }
                            
                            let next_desc_type = extra[next_pos + 1];
                            if next_desc_type == 0x24 && extra[next_pos + 2] == 0x05 {
                                // VS_FRAME_UNCOMPRESSED descriptor
                                if next_pos + 9 <= extra.len() {
                                    let frame_index = extra[next_pos + 3];
                                    let width = u16::from_le_bytes([extra[next_pos + 5], extra[next_pos + 6]]);
                                    let height = u16::from_le_bytes([extra[next_pos + 7], extra[next_pos + 8]]);
                                    y16_frames.push((frame_index, width, height));
                                }
                            } else if next_desc_type == 0x24 && extra[next_pos + 2] == 0x04 {
                                // Another format descriptor - stop collecting frames for current Y16
                                break;
                            }
                            
                            next_pos += next_record_len;
                        }
                        
                        return Some(Y16Format {
                            format_index: current_format_index,
                            frames: y16_frames,
                        });
                    } else {
                        // Not Y16, reset frames for this format
                        frames_for_current_format.clear();
                    }
                }
                0x05 => {
                    // VS_FRAME_UNCOMPRESSED - only if we have a current Y16 format
                    if !frames_for_current_format.is_empty() || current_format_index != 0 {
                        if pos + 9 <= extra.len() {
                            let frame_index = extra[pos + 3];
                            let width = u16::from_le_bytes([extra[pos + 5], extra[pos + 6]]);
                            let height = u16::from_le_bytes([extra[pos + 7], extra[pos + 8]]);
                            
                            // Only add if this is for the current Y16 format
                            frames_for_current_format.push((frame_index, width, height));
                        }
                    }
                }
                _ => {}
            }
        }

        pos += record_len;
    }

    None
}

/// True when a Y16 format has the MetroX's frame sizes (800x600 and 1600x1200). The POP 4, which
/// shares VID/PID 2207:110C, offers Y16 640x512 / 640x1024 / 640x2560 / 1920x512 / 2560x1024.
pub fn is_metrox_y16(format: &Y16Format) -> bool {
    // Check if any frame has the MetroX dimensions (800x600 or 1600x1200)
    format.frames.iter().any(|&(_, w, h)| (w == 800 && h == 600) || (w == 1600 && h == 1200))
}
