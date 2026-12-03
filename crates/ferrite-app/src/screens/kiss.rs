//! The KISS TNC (chapter 26) as a full screen of its own (MENU 0 3 9): packet, not APRS, on the TNC's frequency.
//!
//! KISS-17: the screen turns KISS on (0 5 3's KISS, the cable unless SIDE2 says Bluetooth) and takes slot C to
//! [`App::kiss_freq`], its own frequency, kept apart from the APRS one (0 5 4) so a packet session on another
//! channel leaves APRS where it is. APRS mode waits while it holds C (KISS-10). BACK turns KISS off and gives C
//! back. The host keys the transmitter: this screen has no PTT of its own.

use super::entry::{self, Entry, EntryFor, FreqSet};
use super::shared::*;
use super::{Cx, Hints, View};
use crate::aprs::{region_freq, APRS_SLOT};
use crate::chan::ChannelStore;
use crate::keys::{KeyEvent, Press};
use crate::settings::KISS_PORTS;
use crate::{App, Screen};
use ferrite_core::keys::Key;
use ferrite_core::msg::LiveAll;
use ferrite_ui::assets::*;
use ferrite_ui::gfx::*;
use ferrite_ui::panel::Panel;
use ferrite_ui::text::Buf;
use ferrite_ui::widgets as w;
use ufmt::uwrite;

/// No cursor: the frequency and the port live in settings, not here.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Kiss;

/// MENU 0 3 9: the TNC on, on its own frequency. Off, it starts on the cable (SIDE2 flips to Bluetooth), so the
/// screen always opens on a port; Low Power Mode refuses the screen before it opens (PWR-24, [`App::open`]).
pub fn open(app: &mut App) -> Screen {
    if !app.set.kiss_on() {
        if app.set.kiss_port == 0 {
            // Nothing chosen yet: the cable, which is what a host with a serial lead has (KISS-6.1 keeps the choice).
            // A port already chosen (Bluetooth with Bluetooth off) is kept, and the screen says what is missing.
            app.set.kiss_via = 1;
        }
        app.set_aprs_select(3);
    }
    Screen::Kiss(Kiss)
}

/// The screen is up, or under the frequency box: PTT does nothing either way (the host keys the transmitter).
pub(crate) fn up(app: &App) -> bool {
    matches!(app.screen, Screen::Kiss(_)) || app.back.iter().flatten().any(|s| matches!(s, Screen::Kiss(_)))
}

/// Cable or Bluetooth. SIDE2 flips between the two; Off is not a choice here (0 5 3 does that).
fn flip_port(app: &mut App) {
    let via = if app.set.kiss_port_kept() == 1 { 2 } else { 1 };
    app.set.kiss_via = via;
    app.set.kiss_port = via;
    app.c_follow(); // KISS-9: the port moved, so C's slot settings and the link follow it
    app.show_toast(b"KISS port", KISS_PORTS[via as usize % KISS_PORTS.len()].as_bytes(), false);
}

fn port_name(app: &App) -> &'static str {
    KISS_PORTS[app.set.kiss_port as usize % KISS_PORTS.len()]
}

/// Bluetooth chosen while Bluetooth is off: the screen stays, and says so.
fn bt_off(app: &App) -> bool {
    app.set.kiss_port == 2 && !app.set.bt
}

/// Idle, RX or TX from slot C.
fn traffic(live: &LiveAll) -> &'static str {
    if live.tx.keyed && live.tx.slot == APRS_SLOT {
        "TX"
    } else if live.slots[APRS_SLOT as usize].squelch_open {
        "RX"
    } else {
        "Idle"
    }
}

/// The readback line (LINK-19.4): the same facts the screen draws.
pub(crate) fn line<S: ChannelStore, const N: usize>(app: &App, live: &LiveAll, store: &S, b: &mut Buf<N>) {
    let (sent, heard) = store.data().kiss_counts();
    let f = crate::slot::mhz3(app.kiss_freq());
    let _ = uwrite!(b, "kiss {} {} sent {} heard {}", core::str::from_utf8(f.as_bytes()).unwrap_or(""), port_name(app), sent, heard);
    if bt_off(app) {
        b.push(b" bluetooth off");
    } else {
        b.push(b" ");
        b.push(traffic(live).as_bytes());
    }
}

impl View for Kiss {
    fn name(self) -> &'static str {
        "KISS TNC"
    }

    fn title(self, _: &App, b: &mut Buf<10>) {
        b.set(b"KISS"); // SBAR-5: 8 or fewer
    }

    /// SIDE1 is not the monitor here: the host owns the transmitter.
    fn own_side1(self) -> bool {
        true
    }

    /// The host keys the transmitter (KISS-3). PTT, SLOT and V/M do nothing.
    fn ptt(self, _: &mut App, _down: bool) {}

    fn key(self, app: &mut App, e: KeyEvent, _: &impl ChannelStore) {
        match (e.key, e.press) {
            (Key::Up, Press::Short | Press::Repeat) => app.step_kiss_freq(1),
            (Key::Down, Press::Short | Press::Repeat) => app.step_kiss_freq(-1),
            (Key::Menu, Press::Short) => entry::open_setting(app, FreqSet::Kiss),
            // A digit starts the frequency, as on a VFO: the box opens with it typed, and the mode stays under it.
            (Key::Digit(d), Press::Short) => {
                app.open_screen(Screen::Entry(Entry::new(EntryFor::Setting(FreqSet::Kiss), Some(d))));
            }
            (Key::Hash, Press::Short) => {
                let _ = app.set_kiss_freq(region_freq(app.set.region()));
                let f = crate::slot::mhz3(app.kiss_freq());
                app.show_toast(b"Region default", f.as_bytes(), false);
            }
            (Key::Side(2), Press::Short) => flip_port(app),
            (Key::Exit, Press::Short) => {
                // KISS-13: a client's frames don't outlive KISS, and the mode goes with the screen
                if app.set.kiss_on() {
                    app.set_aprs_select(0);
                }
                app.back();
            }
            _ => {}
        }
    }

    fn knob(self, app: &mut App, d: i32, _: &impl ChannelStore) {
        app.step_kiss_freq(d);
    }

    fn render(self, app: &mut App, lcd: &mut impl Panel, cx: &Cx<impl ChannelStore>) {
        let f = app.kiss_freq();
        if app.dirty(R_TOP, Mix::new().h(&f).get()) {
            ferrite_ui::canvas::banded(lcd, 0, 21, 240, 79, BG, |lcd| {
                w::field(lcd, 8, 224, 28, 46, 40, b"Packet frequency", const { &w::st(&UI_12, SUB, BG, Align::Left) });
                w::freq(lcd, 8, 232, 94, f, &DIG_46, &DIG_28, TEXT, SUB, BG);
            });
        }
        let port = port_name(app);
        let off = bt_off(app);
        let (sent, heard) = cx.store.data().kiss_counts();
        let state = traffic(cx.live);
        if app.dirty(R_NOTE, Mix::new().h(&port).h(&off).h(&sent).h(&heard).h(&state).get()) {
            ferrite_ui::canvas::banded(lcd, 0, 100, 240, 143, BG, |lcd| {
                w::field(lcd, 8, 224, 108, 130, 124, port.as_bytes(), const { &w::st(&UI_15B, TEXT, BG, Align::Left) });
                if off {
                    w::field(lcd, 8, 224, 136, 154, 148, b"Bluetooth is off", const { &w::st(&UI_12B, AMBER, BG, Align::Left) });
                    w::field(lcd, 8, 224, 156, 174, 168, b"Turn it on: MENU 0 9 2 1", const { &w::st(&UI_12, SUB, BG, Align::Left) });
                }
                let mut counts = Buf::<32>::new();
                let _ = uwrite!(counts, "Sent {} \u{b7} Heard {}", sent, heard);
                let y = if off { 188 } else { 148 };
                w::field(lcd, 8, 224, y, y + 18, y + 13, counts.as_bytes(), const { &w::st(&UI_12, TEXT, BG, Align::Left) });
                if !off {
                    let c = match state {
                        "TX" => AMBER,
                        "RX" => GREEN,
                        _ => DIM,
                    };
                    w::field(lcd, 8, 224, 176, 198, 192, state.as_bytes(), &w::st(&UI_15B, c, BG, Align::Left));
                }
            });
        }
    }

    fn hints(self, _: &App) -> Hints {
        Hints::new(&[("0-9", "Freq"), ("SIDE2", "Port"), ("BACK", "Back")])
    }
}

