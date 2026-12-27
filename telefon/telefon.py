#!/usr/bin/env python3
"""BoLED per Telefon beschriften. Einrichtung und Bedienung: siehe README.md"""

import argparse
import configparser
import logging
import os
import queue
import signal
import sys
import threading
import time

import baresip
from multitap import MultiTap

BREITE, HOEHE = 120, 7
ZEICHENBREITE, ZEICHENHOEHE = 4, 6
SPALTEN = BREITE // ZEICHENBREITE
HIER = os.path.dirname(os.path.abspath(__file__))
ANSAGE = os.path.join(HIER, "ansage.wav")
KONFIGURATION = "~/.config/boled/telefon.ini"


class Anzeige:
    "Zeichnet Text und Cursor auf ein Display aus flipflapflop."

    def __init__(self, display, schrift, textscroller):
        self.display = display
        self._text = textscroller(display, "", schrift)
        self._zuletzt = None

    def zeigen(self, text, cursor=False, offen=False):
        """Der Cursor steht unter dem offenen Zeichen, sonst dahinter.
        Gesendet wird nur bei Änderungen."""
        if cursor and not offen:
            text += " "
        sichtbar = text[-SPALTEN:]
        if (sichtbar, cursor) == self._zuletzt:
            return
        self._zuletzt = (sichtbar, cursor)
        self.display.clear()
        self._text.statictext(sichtbar)
        if cursor:
            x = (len(sichtbar) - 1) * ZEICHENBREITE
            for i in range(ZEICHENBREITE - 1):
                self.display.px(x + i, HOEHE - 1, True)
        self.display.show()


class Steuerung:
    "Verbindet Telefonereignisse, Texteingabe und Anzeige."

    def __init__(self, anzeige, pause):
        self.anzeige = anzeige
        self.eingabe = MultiTap(pause)
        self.im_anruf = False
        self.zeichnen()

    def ereignis(self, art, taste, zeit):
        if art == baresip.ANRUF:
            self.eingabe.leeren()
            self.im_anruf = True
        elif art == baresip.TASTE:
            self.eingabe.taste(taste, zeit)
        elif art == baresip.AUFGELEGT:
            self.im_anruf = False
        self.zeichnen()

    def tick(self, zeit):
        self.eingabe.tick(zeit)
        self.zeichnen()

    def zeichnen(self):
        self.anzeige.zeigen(self.eingabe.text, self.im_anruf, self.eingabe.offen)


def anzeige_erstellen(pfad, geraet=None):
    "Ohne Gerät erscheint die Anzeige in der Konsole."
    pfad = os.path.abspath(os.path.expanduser(pfad))
    if not os.path.isdir(pfad):
        sys.exit(f"flipflapflop nicht gefunden: {pfad}")
    sys.path.append(pfad)
    import displayprovider
    import flipdotfont
    if geraet:
        import fffserial
        display = fffserial.SerialDisplay(BREITE, HOEHE, serial_device=geraet,
                                          baud=115200, buffered=True)
    else:
        display = displayprovider.DisplayBase(BREITE, HOEHE)
    schrift = flipdotfont.Font(os.path.join(pfad, "ressources/fonts/4x6.bdf"),
                               ZEICHENBREITE, ZEICHENHOEHE)
    return Anzeige(display, schrift, flipdotfont.TextScroller)


def tastatur_lesen(q):
    "Tasten von stdin: 0-9 * #, a = neuer Anruf, e = auflegen, q = Ende."
    import termios
    import tty
    fd = sys.stdin.fileno()
    vorher = termios.tcgetattr(fd) if os.isatty(fd) else None
    try:
        if vorher:
            tty.setcbreak(fd)
        q.put((baresip.ANRUF, None))
        while (z := os.read(fd, 1).decode("ascii", "ignore")) != "q":
            if vorher is None and z == "":
                break
            if z == "a":
                q.put((baresip.ANRUF, None))
            elif z == "e":
                q.put((baresip.AUFGELEGT, None))
            elif z and z in "0123456789*#":
                q.put((baresip.TASTE, z))
    finally:
        if vorher:
            termios.tcsetattr(fd, termios.TCSADRAIN, vorher)
        q.put((baresip.BEENDET, None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=KONFIGURATION)
    parser.add_argument("--konsole", action="store_true",
                        help="Anzeige in der Konsole statt über die serielle Schnittstelle")
    parser.add_argument("--tastatur", action="store_true",
                        help="Tasten von der Tastatur statt per Anruf")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    # interpolation=None: Prozentzeichen im Passwort zulassen
    ini = configparser.ConfigParser(interpolation=None)
    gelesen = ini.read(os.path.expanduser(args.config), encoding="utf-8")
    if not gelesen and not args.tastatur:
        sys.exit(f"Konfiguration fehlt: {args.config} (Vorlage: telefon.beispiel.ini)")
    if not ini.has_section("telefon"):
        ini.add_section("telefon")
    conf = ini["telefon"]
    if not args.tastatur and not conf.get("passwort"):
        sys.exit("In der Konfiguration fehlt das Passwort.")

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    q = queue.Queue()
    anzeige = anzeige_erstellen(
        conf.get("flipflapflop") or os.path.join(HIER, "../../flipflapflop"),
        None if args.konsole else conf.get("geraet", "/dev/ttyUSB0"))
    steuerung = Steuerung(anzeige, conf.getfloat("pause", 1.0))

    telefon = None
    try:
        if args.tastatur:
            leser = threading.Thread(target=tastatur_lesen, args=(q,), daemon=True)
            leser.start()
        else:
            telefon = baresip.Baresip(
                q, conf.get("server", "voip.eventphone.de"),
                conf["nebenstelle"], conf["passwort"], ansage=ANSAGE)
            telefon.starten()
        while True:
            try:
                art, taste = q.get(timeout=0.1)
            except queue.Empty:
                steuerung.tick(time.monotonic())
                continue
            if art == baresip.BEENDET:
                return 0 if args.tastatur else 1
            steuerung.ereignis(art, taste, time.monotonic())
    except KeyboardInterrupt:
        return 0
    finally:
        if telefon:
            telefon.beenden()


if __name__ == "__main__":
    sys.exit(main())
