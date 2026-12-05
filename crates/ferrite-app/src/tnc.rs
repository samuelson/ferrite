//! The KISS TNC (manual chapter 26): packet, apart from APRS, as a feature of its own.
//!
//! A host (a PC or phone: a packet terminal, Winlink among them) drives the radio over the cable or Bluetooth
//! (KISS-6). Its frames wait for a clear moment (p-persistence, KISS-2) and go out in one key-up, as many as fit
//! (KISS-14); with ACKMODE on each is echoed back as it ends (KISS-16). KISS holds slot C while it is on (KISS-9,
//! [`crate::aprs::Holder::Kiss`]) and C sits on the TNC's own frequency, never the APRS one (KISS-17,
//! [`App::kiss_freq`]), so a packet session on another channel leaves APRS where it is.
//!
//! The rest of the feature, laid out as the other self-contained modes are (SSTV, ACARS):
//! - [`crate::screens::kiss`]: its screen (MENU 0 3 9, "KISS TNC" under Tools), which turns KISS on and sets the
//!   frequency;
//! - `firmware::tasks::tnc`: the firmware's side (the port's bytes, the key-up, the ACKMODE echo);
//! - `uaprs::kiss`: the protocol itself (frames on the wire, the settings a host may send, p-persistence).
//!
//! Nothing here knows about Winlink: a packet session is KISS, ACKMODE and a frequency.

use crate::aprs::{region_freq, APRS_SLOT, F_MAX, F_MIN};
use crate::aprs_live::FRAME_MAX;
use crate::App;
use ferrite_core::freq::Freq10;

/// KISS-11, KISS-12: what the KISS TNC does with a frame its decoder ends: the AX.25 frame to send (port 0,
/// command 0, 15 bytes up to [`FRAME_MAX`]), or nothing (a setting applied to `params`, a hardware command
/// ignored, another port, a length out of range). The firmware's KISS port (cable or Bluetooth) feeds each byte
/// to the decoder and this.
pub fn kiss_frame<'a>(r: &uaprs::kiss::Received<'a>, params: &mut uaprs::kiss::Params) -> Option<&'a [u8]> {
    if !r.for_single_port() {
        return None; // KISS-11: one port, port 0
    }
    match params.apply(r) {
        uaprs::kiss::Command::Data(d) if (15..=FRAME_MAX).contains(&d.len()) => Some(d),
        _ => None,
    }
}

/// KISS-2.1 (decision 516): the shortest TX delay a client's frames go out with, 100 ms (10 ms units; the bottom of
/// 0 5 9 3's range, APRS-48): with less, the frame starts before most receivers' squelch has opened.
pub const KISS_TXDELAY_MIN: u8 = 10;

/// KISS-2.1: the client's TX delay (KISS command 1, 10 ms units), raised to [`KISS_TXDELAY_MIN`].
pub fn kiss_txdelay(asked: u8) -> u8 {
    asked.max(KISS_TXDELAY_MIN)
}

/// KISS-14 (decision 516): the bytes [`KissQueue`] holds, frames and their 3-byte headers: an AX.25 connected
/// mode's whole window at the largest frame — seven of 255 bytes of information are 7 x (15 + 255 + 3) = 1911, or
/// about fourteen APRS packets. It was 1024, three of the longest frames: enough for APRS packets, too little for a
/// packet session, whose fourth frame of every window was dropped and had to be resent (found on the air, Dec 4,
/// 2026: the session connected, then stalled).
pub const KISS_QUEUE: usize = 2048;

/// KISS-14 (decision 516): the client's frames waiting to go, in order, each with the TX delay it was sent with
/// (KISS-2). A client sends several frames at once (an AX.25 connection's window, a message and a position);
/// before, one waited and the rest were dropped as they came, so a connected-mode packet session lost frames on
/// every window and timed out (ferrite#286). Frames sit back to back: a length (2 bytes, little-endian), the TX
/// delay (10 ms units), the frame. A frame that doesn't fit is dropped and counted ([`KissQueue::dropped`]).
pub struct KissQueue<const N: usize = KISS_QUEUE> {
    buf: [u8; N],
    used: usize,
    frames: u8,
    dropped: u32,
}

impl<const N: usize> Default for KissQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> KissQueue<N> {
    const HEAD: usize = 3;

    pub const fn new() -> Self {
        KissQueue { buf: [0; N], used: 0, frames: 0, dropped: 0 }
    }

    /// `frame` (with its TX delay) at the back. False, and counted, when there is no room for it.
    pub fn push(&mut self, frame: &[u8], txdelay_10ms: u8) -> bool {
        let need = Self::HEAD + frame.len();
        if frame.len() > FRAME_MAX || self.used + need > N || self.frames == u8::MAX {
            self.dropped = self.dropped.wrapping_add(1);
            return false;
        }
        let at = self.used;
        self.buf[at..at + 2].copy_from_slice(&(frame.len() as u16).to_le_bytes());
        self.buf[at + 2] = txdelay_10ms;
        self.buf[at + Self::HEAD..at + need].copy_from_slice(frame);
        self.used += need;
        self.frames += 1;
        true
    }

    /// The front frame's length, if any.
    fn front_len(&self) -> Option<usize> {
        (self.frames > 0).then(|| u16::from_le_bytes([self.buf[0], self.buf[1]]) as usize)
    }

    /// The front frame into `out` (at least its length): its length and TX delay. The rest move up.
    pub fn pop(&mut self, out: &mut [u8]) -> Option<(usize, u8)> {
        let len = self.front_len()?;
        let txdelay = self.buf[2];
        out[..len].copy_from_slice(&self.buf[Self::HEAD..Self::HEAD + len]);
        self.drop_front();
        Some((len, txdelay))
    }

    /// KISS-14: as many frames from the front as fit in `buf` ([`ferrite_core::audio::burst_push`]'s layout), for
    /// one key-up: the bytes used, the frames, and the first frame's TX delay (the burst's).
    pub fn pop_burst(&mut self, buf: &mut [u8]) -> Option<(usize, usize, u8)> {
        self.pop_burst_each(buf, |_| {})
    }

    /// KISS-14, KISS-16: [`KissQueue::pop_burst`], also handing each frame it takes to `each`: the ACKMODE echo
    /// keeps them until the key-up's audio is out, then sends them back with command 12.
    pub fn pop_burst_each(&mut self, buf: &mut [u8], mut each: impl FnMut(&[u8])) -> Option<(usize, usize, u8)> {
        let txdelay = self.buf.get(2).copied().filter(|_| self.frames > 0)?;
        let (mut used, mut n) = (0, 0);
        while let Some(len) = self.front_len() {
            let frame = &self.buf[Self::HEAD..Self::HEAD + len];
            let Some(end) = ferrite_core::audio::burst_push(buf, used, frame) else { break };
            each(frame);
            used = end;
            n += 1;
            self.drop_front();
        }
        (n > 0).then_some((used, n, txdelay))
    }

    /// The front frame dropped (KISS-13: no clear moment in time).
    pub fn drop_front(&mut self) {
        if let Some(len) = self.front_len() {
            let n = Self::HEAD + len;
            self.buf.copy_within(n..self.used, 0);
            self.used -= n;
            self.frames -= 1;
        }
    }

    /// Everything dropped (KISS off, Low Power Mode).
    pub fn clear(&mut self) {
        (self.used, self.frames) = (0, 0);
    }

    pub fn is_empty(&self) -> bool {
        self.frames == 0
    }

    /// Frames waiting.
    pub fn len(&self) -> usize {
        self.frames as usize
    }

    /// Frames dropped for want of room since power on.
    pub fn dropped(&self) -> u32 {
        self.dropped
    }
}

impl App {
    /// KISS-17: the KISS TNC's frequency, its own (kept in the settings) or the region's; never [`App::aprs_freq`],
    /// so a packet session on another channel leaves APRS where it is.
    pub fn kiss_freq(&self) -> Freq10 {
        match self.set.kiss_f5k {
            0 => region_freq(self.set.region()),
            k => k as Freq10 * 500,
        }
    }

    /// KISS-17: the TNC's frequency by the knob, 5 kHz steps from where it is, within chip 0's range. C retunes only
    /// while KISS holds it.
    pub(crate) fn step_kiss_freq(&mut self, d: i32) {
        let f = (self.kiss_freq() as i64 + d as i64 * 500).clamp(F_MIN as i64, F_MAX as i64) as Freq10;
        let _ = self.set_kiss_freq(f); // clamped and on the grid already
    }

    /// KISS-17: the TNC's frequency typed: 64-300 MHz on the 5 kHz grid, the region's own kept as 0, as the APRS
    /// frequency is. APRS keeps its own; C moves only while KISS holds it.
    pub(crate) fn set_kiss_freq(&mut self, f: Freq10) -> Result<(), &'static str> {
        if !(F_MIN..=F_MAX).contains(&f) {
            return Err("Out of range: KISS takes 64-300 MHz");
        }
        if !f.is_multiple_of(500) {
            return Err("Off the grid: KISS takes 5 kHz steps");
        }
        self.set.kiss_f5k = if f == region_freq(self.set.region()) { 0 } else { (f / 500) as u16 };
        if self.set.kiss_on() {
            self.send_slot(APRS_SLOT); // KISS-9: C follows its holder's frequency
        }
        Ok(())
    }
}
