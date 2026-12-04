//! The KISS TNC's side of the UI task (chapter 26, KISS-17), beside the APRS task: the host's bytes in, its frames
//! queued for slot C, and the ACKMODE echo of what went out.
//!
//! Slot C, the key-up and the unkey are the APRS task's ([`super::aprs`]): one task owns the slot's transmissions
//! (KISS-9: KISS holds C), and its `Tx` state machine keys through `transmit::data_key`. What lives here is
//! everything that is the TNC's own: the port's decoder, the settings a host sends (KISS-1 to KISS-5, 12), the
//! queue (KISS-14), p-persistence (KISS-2), the 5 s wait for a clear moment (KISS-13) and the echo (KISS-16).
//! The protocol itself is `uaprs::kiss`; the app's side (the queue helpers, the frequency) is
//! [`ferrite_app::tnc`]; the screen is [`ferrite_app::screens::kiss`].

use super::dsp::Frame;
use core::cell::RefCell;
use critical_section::Mutex;
use ferrite_app::aprs_live::uaprs::kiss;
use ferrite_app::aprs_live::{CLEAR_WAIT_MS, FRAME_MAX};
use ferrite_app::tnc::{kiss_frame, kiss_txdelay, KissQueue};
use ferrite_core::audio::{burst_push, BURST_MAX};
use ferrite_ui::text::Buf;

/// KISS-2's TX delay default, 300 ms, until the host sends its own (command 1).
const TXDELAY_10MS: u8 = 30;

/// The TNC's state: the port's bytes, the settings the host sent, the frames waiting to go (KISS-14), and their
/// channel access.
pub struct Tnc {
    /// The port's bytes in: KISS frames, from the cable or Bluetooth.
    dec: kiss::Decoder,
    /// The settings a host sends (KISS-1 to KISS-5, and 12 ACKMODE), in KISS's units.
    params: kiss::Params,
    /// The host's frames waiting for a clear moment, oldest first (KISS-14).
    q: KissQueue,
    /// KISS-13: since when the front frame has waited for a clear moment (its 5 s), once it is the one being tried.
    at: Option<u32>,
    /// KISS-2: channel access by p-persistence.
    access: kiss::Access,
}

/// KISS-16 (Winlink Packet, BPQ's and Dire Wolf's ACKMODE): the frames of the key-up on air, in the burst's
/// layout ([`burst_push`]: a 2-byte length ahead of each), so each can be echoed to the host once its audio is out.
/// In BSS, not on the UI task's stack (SBAR-23), as the frames it copies are not there either.
struct Aired {
    buf: [u8; BURST_MAX],
    used: usize,
}

static AIRED: Mutex<RefCell<Aired>> = Mutex::new(RefCell::new(Aired { buf: [0; BURST_MAX], used: 0 }));

/// A frame going out in this key-up, kept for the ACKMODE echo (KISS-16). A burst longer than the buffer keeps the
/// frames that fit; the echo then reports fewer than went out, which a host is free to read as a late one.
fn aired_push(f: &[u8]) {
    critical_section::with(|cs| {
        let mut a = AIRED.borrow_ref_mut(cs);
        let at = a.used;
        if let Some(end) = burst_push(&mut a.buf, at, f) {
            a.used = end;
        }
    });
}

/// The next aired frame into `f` (oldest first), or false when the key-up's frames have all been taken.
fn aired_pop(f: &mut Frame) -> bool {
    critical_section::with(|cs| {
        let mut a = AIRED.borrow_ref_mut(cs);
        let used = a.used;
        let len = a.buf.get(..2).map(|l| u16::from_le_bytes([l[0], l[1]]) as usize);
        let Some(len) = len.filter(|&len| len <= FRAME_MAX && used >= 2 + len) else {
            a.used = 0;
            return false;
        };
        f.len = len as u16;
        f.b[..len].copy_from_slice(&a.buf[2..2 + len]);
        a.buf.copy_within(2 + len..used, 0);
        a.used = used - (2 + len);
        true
    })
}

fn aired_clear() {
    critical_section::with(|cs| AIRED.borrow_ref_mut(cs).used = 0);
}

impl Tnc {
    pub fn new() -> Self {
        Tnc {
            dec: kiss::Decoder::new(),
            params: kiss::Params { tx_delay: TXDELAY_10MS, ..kiss::Params::default() },
            q: KissQueue::new(),
            at: None,
            access: kiss::Access::default(),
        }
    }

    /// A byte from the port, the cable or Bluetooth (KISS-6; TERM-2's route on the cable).
    pub fn input(&mut self, b: u8) {
        let Some(r) = self.dec.push(b) else { return };
        // KISS-11: port 0; the shortest AX.25 frame is two addresses and a control byte (15). KISS-12: only data
        // acts; settings change `params`, and hardware commands (PTT tests, a frequency set, a save) do nothing
        // KISS-14: behind any already waiting, with the TX delay it came with
        let (port, command, len) = (r.port, r.command, r.data.len());
        match kiss_frame(&r, &mut self.params) {
            Some(d) => {
                // KISS-2.1: never under 100 ms
                let txdelay = kiss_txdelay(self.params.tx_delay);
                let ok = self.q.push(d, txdelay);
                let asked = self.params.tx_delay;
                kiss_log(|b| {
                    let _ = ufmt::uwrite!(b, "kiss: frame {} B, txdelay {} ms", d.len(), txdelay as u16 * 10);
                    if asked != txdelay {
                        let _ = ufmt::uwrite!(b, " (raised from {} ms)", asked as u16 * 10);
                    }
                    b.push(b", ");
                    if ok {
                        let _ = ufmt::uwrite!(b, "queued {}", self.q.len());
                    } else {
                        let _ = ufmt::uwrite!(b, "dropped: queue full ({} so far)", self.q.dropped());
                    }
                });
            }
            None => kiss_log(|b| {
                let _ = ufmt::uwrite!(b, "kiss: port {} command {} ({} B), not a frame to send", port, command, len);
            }),
        }
    }

    /// A frame is waiting to go (PWR-26.15: the UI task turns faster meanwhile).
    pub fn queued(&self) -> bool {
        !self.q.is_empty()
    }

    /// KISS-13, KISS-14: the front frame's 5 s starts once it is the one being tried (the frames ahead have gone).
    pub fn tried(&mut self, idle: bool, now_ms: u32) {
        self.at = match (self.q.is_empty(), self.at, idle) {
            (true, ..) => None,
            (false, None, true) => Some(now_ms),
            (false, at, _) => at,
        };
    }

    /// KISS-13: the front frame has waited its 5 s for a clear moment: it isn't sent.
    pub fn waited_out(&self, now_ms: u32) -> bool {
        self.at.is_some_and(|t| now_ms.wrapping_sub(t) >= CLEAR_WAIT_MS)
    }

    /// The front frame is being tried now (a key-up of its own): the next one gets its own 5 s.
    pub fn trying(&mut self) {
        self.at = None;
    }

    /// KISS-2: may the front frame key now, by p-persistence on C's squelch?
    pub fn may_send(&mut self, now_ms: u32, busy: bool, random: u8) -> bool {
        self.access.may_send(&self.params, now_ms, busy, random)
    }

    /// KISS-14, KISS-16: the front frames, packed for one key-up ([`ferrite_core::audio::burst_push`]'s layout):
    /// the burst's length, the TX delay it goes out with, and the frames. With ACKMODE on each is kept, to be
    /// echoed as the key-up ends (KISS-16).
    pub fn burst(&mut self, buf: &mut [u8]) -> Option<(u16, u8, usize)> {
        aired_clear();
        let ack = self.params.ack_mode;
        let (used, n, txdelay) = self.q.pop_burst_each(buf, |f| {
            if ack {
                aired_push(f);
            }
        })?;
        Some((used as u16, txdelay, n))
    }

    /// The front frame dropped: KISS turned off, the channel stayed busy, or the Radio task refused it (the client
    /// resends as it sees fit).
    pub fn drop_front(&mut self) {
        self.q.drop_front();
    }

    /// KISS-13: a client's frames don't outlive KISS (nor wait in Low Power Mode, PWR-24).
    pub fn clear(&mut self) {
        self.q.clear();
        self.at = None;
    }

    /// KISS-16: the frames of the key-up whose audio finished, echoed to the host with command 12 (with ACKMODE on).
    pub fn echo(&self, kiss_cable: bool) {
        if self.params.ack_mode {
            echo_aired(kiss_cable);
        }
    }

    /// The key-up's frames are not echoed after all (it timed out, so they may not all have gone).
    pub fn discard_air(&self) {
        aired_clear();
    }
}

/// KISS-16 (ACKMODE): each frame of the key-up whose audio finished, echoed to the host with command 12, on the
/// port it came in on: the host starts its retry timer from the frame's end, not from its own send.
fn echo_aired(kiss_cable: bool) {
    let out = if kiss_cable { &crate::chan::TERM_OUT } else { &crate::chan::BT_OUT };
    let mut f = Frame { len: 0, txdelay_10ms: 0, fx25: 0, level: 1, b: [0; FRAME_MAX] };
    let mut any = false;
    while aired_pop(&mut f) {
        // decision 290: held against the DSP task's audio frames, as every thread-mode writer of TERM_OUT
        crate::chan::term_out_locked(|| {
            kiss::encode_cmd(0, kiss::ACKMODE, f.bytes(), |b| {
                out.put(b); // KISS-4: a full ring drops the rest of the frame
            });
        });
        if kiss_cable {
            crate::hal::uart::tx_ring(crate::report::UART_CPS, &crate::chan::TERM_OUT);
        }
        any = true;
    }
    if any {
        crate::chan::TERM_WAKE.signal(());
    }
}

/// The cable log's KISS lines (TERM-28, bench builds only; ferrite#343): each frame from the client, and what
/// became of it.
pub(super) fn kiss_log(f: impl FnOnce(&mut Buf<96>)) {
    crate::bringup::linef(f);
}
