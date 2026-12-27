import os
import tempfile
import unittest
import wave

import baresip
import telefon
from multitap import MultiTap


def tippen(m, tasten, abstand=0.2, start=0.0):
    for i, t in enumerate(tasten):
        m.taste(t, start + i * abstand)


class MultiTapTest(unittest.TestCase):
    def setUp(self):
        self.m = MultiTap(pause=1.0)

    def test_durchlauf(self):
        for anzahl, zeichen in enumerate("ABC2ÄA", 1):
            self.m.leeren()
            tippen(self.m, "2" * anzahl)
            self.assertEqual(self.m.text, zeichen)

    def test_andere_taste_legt_fest(self):
        tippen(self.m, "4426")
        self.assertEqual(self.m.text, "HAM")

    def test_pause_legt_fest(self):
        tippen(self.m, "22", abstand=1.0)
        self.assertEqual(self.m.text, "AA")

    def test_raute_legt_fest(self):
        tippen(self.m, "2#22")
        self.assertEqual(self.m.text, "AB")

    def test_stern_loescht(self):
        tippen(self.m, "23*2")
        self.assertEqual(self.m.text, "AA")
        tippen(self.m, "****")
        self.assertEqual(self.m.text, "")

    def test_unbekannte_taste(self):
        tippen(self.m, ["2", "A", ""])
        self.assertEqual(self.m.text, "A")


class BaresipTest(unittest.TestCase):
    def test_netstring_zerteilt(self):
        leser = baresip.NetstringLeser()
        empfangen = []
        for b in b"5:hallo,0:,12:a:b,c:d,e:f,,":
            empfangen += leser.lesen(bytes([b]))
        self.assertEqual(empfangen, [b"hallo", b"", b"a:b,c:d,e:f,"])

    def test_fremder_anruf_wird_ignoriert(self):
        f = baresip.Ereignisfilter()
        self.assertEqual(f.uebersetzen({"type": "CALL_ESTABLISHED", "id": "x"}),
                         (baresip.ANRUF, None))
        self.assertIsNone(f.uebersetzen({"type": "CALL_CLOSED", "id": "y"}))
        self.assertEqual(
            f.uebersetzen({"type": "CALL_DTMF_START", "id": "x", "param": "5"}),
            (baresip.TASTE, "5"))
        self.assertEqual(f.uebersetzen({"type": "CALL_CLOSED", "id": "x"}),
                         (baresip.AUFGELEGT, None))


class SteuerungTest(unittest.TestCase):
    def setUp(self):
        # loop:// ist eine Schleife in pyserial, kein echtes Gerät
        self.anzeige = telefon.anzeige_erstellen(
            telefon.os.path.join(telefon.HIER, "../../flipflapflop"), "loop://")
        self.addCleanup(self.anzeige.display.close)
        self.s = telefon.Steuerung(self.anzeige, 1.0)
        self.gesendet()

    def gesendet(self):
        ser = self.anzeige.display.ser
        return ser.read(ser.in_waiting)

    def test_anruf_ablauf(self):
        self.s.ereignis(baresip.ANRUF, None, 0)
        self.gesendet()
        self.s.ereignis(baresip.TASTE, "2", 0)
        bild = self.gesendet()
        self.assertEqual((len(bild), bild[0]), (121, 0x81))
        self.assertTrue(all(b < 0x80 for b in bild[1:]))

        self.s.ereignis(baresip.AUFGELEGT, None, 1)
        self.assertEqual(self.s.eingabe.text, "A")
        self.assertTrue(any(self.gesendet()[1:]))

        self.s.ereignis(baresip.ANRUF, None, 2)
        self.assertEqual(self.s.eingabe.text, "")

    def test_sendet_nur_bei_aenderung(self):
        self.s.tick(1)
        self.assertEqual(self.gesendet(), b"")

    def test_langer_text(self):
        self.anzeige.zeigen("X" * 40 + "A", cursor=True, offen=True)
        puffer = self.anzeige.display.buffer
        cursor = [x for x in range(120) if puffer[6 * 120 + x]]
        self.assertEqual(cursor, [116, 117, 118])


class TonTest(unittest.TestCase):
    def setUp(self):
        ordner = tempfile.TemporaryDirectory()
        self.addCleanup(ordner.cleanup)
        self.ziel = os.path.join(ordner.name, "ton.wav")

    def lesen(self, pfad):
        with wave.open(pfad, "rb") as w:
            return w.readframes(w.getnframes())

    def test_ansage_dann_stille(self):
        ansage = self.lesen(telefon.ANSAGE)
        baresip.ton_schreiben(self.ziel, 60, telefon.ANSAGE)
        ton = self.lesen(self.ziel)
        self.assertEqual(len(ton), 2 * baresip.RATE * 60)
        self.assertTrue(any(ansage))
        self.assertEqual(ton[:len(ansage)], ansage)
        self.assertFalse(any(ton[len(ansage):]))

    def test_falsches_format(self):
        with wave.open(self.ziel, "wb") as w:
            w.setnchannels(2)
            w.setsampwidth(2)
            w.setframerate(44100)
        with self.assertRaises(ValueError):
            baresip.ton_schreiben(self.ziel + "2", 1, self.ziel)


if __name__ == "__main__":
    unittest.main()
