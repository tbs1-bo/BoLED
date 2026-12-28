# BoLED
Ansteuerung einer Brose Innenanzeige mit roten LEDs aus ÖPNV-Fahrzeugen

![BoLED auf dem 39C3](media/39c3.jpg)

## Schaltung
Die Schaltung der Innenanzeige wurde mithilfe eines Multimesters analysiert und dokumentiert.

![Brose Innenanzeige Schaltplan](schaltung/Brose_Innenanzeige_Schaltung.jpg)


Die wichtigsten Informationen zu den ICs wurden den Datenblättern entnommen.

![Datenblattauszüge 1](schaltung/datenblattauszug1.jpg)

![Datenblattauszüge 2](schaltung/datenblattauszug2.jpg)

## Anschluss
USB-Seriell-Adapter (3,3 V) mit TX an GPIO16, RX an GPIO17 und GND an GND des ESP32.

## Beschriften per Telefon
Das Programm zum Beschriften per DECT-Telefon liegt jetzt im Projekt [flipflapflop](https://github.com/tbs1-bo/flipflapflop/tree/master/telefon) und steuert dort eine Flipdot-Anzeige.
