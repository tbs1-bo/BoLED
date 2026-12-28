# BoLED
Ansteuerung einer Brose Innenanzeige mit roten LEDs aus ÖPNV-Fahrzeugen

![BoLED auf dem 39C3](media/39c3.jpg)

## Schaltung
Die Schaltung der Innenanzeige wurde mithilfe eines Multimesters analysiert und dokumentiert.

![Brose Innenanzeige Schaltplan](schaltung/Brose_Innenanzeige_Schaltung.jpg)


Die wichtigsten Informationen zu den ICs wurden den Datenblättern entnommen.

![Datenblattauszüge 1](schaltung/datenblattauszug1.jpg)

![Datenblattauszüge 2](schaltung/datenblattauszug2.jpg)

## Beschriften per Telefon
Das Programm in `telefon/` nimmt SIP-Anrufe an (z. B. von einem DECT-Telefon im Eventphone-Netz) und zeigt getippten Text sofort auf der Anzeige.

| Taste | Wirkung |
|---|---|
| `2`–`9` | Buchstaben durch mehrfaches Drücken: `2` = A, `22` = B, `222` = C |
| `1` | Satzzeichen `. , ! ? - : /` |
| `0` | Leerzeichen |
| `*` | letztes Zeichen löschen |
| `#` | Buchstaben sofort festlegen, sonst nach 1 s Pause |

Zu Beginn erklärt eine Ansage die Bedienung. Tippen geht schon währenddessen.

Nach dem Auflegen bleibt der Text stehen, ein neuer Anruf beginnt mit leerer Anzeige. Ein Anruf dauert höchstens 10 Minuten.

### Ansage
Die Ansage liegt in `telefon/ansage.wav` und lässt sich durch eine eigene Aufnahme ersetzen (mono, 16 Bit, 8000 Hz):

    sox aufnahme.wav -r 8000 -c 1 -b 16 telefon/ansage.wav

### Einrichtung
Verkabelung: USB-Seriell-Adapter (3,3 V) mit TX an GPIO16, RX an GPIO17 und GND an GND des ESP32.

[flipflapflop](https://github.com/tbs1-bo/flipflapflop) muss neben diesem Repo liegen und eine `configuration.py` enthalten (Kopie von `configuration_sample.py`).

    sudo apt install baresip-core python3-serial
    mkdir -p ~/.config/boled
    install -m 600 telefon/telefon.beispiel.ini ~/.config/boled/telefon.ini

**Nicht mit baresip 1.1.0 (Debian trixie) verwenden:** Diese Version verwirft wiederholte gleiche Tasten, `333` ergibt D statt F. Version anzeigen: `baresip -h 2>&1 | head -1`. Abhilfe ist ein selbst gebautes baresip, erprobt mit 4.14.0:

    sudo apt remove baresip-core
    sudo apt install git cmake build-essential pkg-config libssl-dev zlib1g-dev
    mkdir -p ~/src && cd ~/src
    git clone --depth 1 -b v4.14.0 https://github.com/baresip/re
    git clone --depth 1 -b v4.14.0 https://github.com/baresip/baresip
    cmake -S re -B re/build -DCMAKE_BUILD_TYPE=Release
    cmake --build re/build -j2
    sudo cmake --install re/build
    sudo ldconfig
    cmake -S baresip -B baresip/build -DCMAKE_BUILD_TYPE=Release
    cmake --build baresip/build -j2
    sudo cmake --install baresip/build
    sudo ldconfig

Das Paket `baresip-core` darf nicht installiert bleiben, sonst werden dessen Module geladen.

In `telefon.ini` Nebenstelle und Passwort eintragen. Die Nebenstelle darf nur auf einem Gerät gleichzeitig angemeldet sein. Dann starten:

    cd telefon
    python3 telefon.py                        # Anruf → LED-Anzeige
    python3 telefon.py --konsole              # Anruf → Terminal
    python3 telefon.py --konsole --tastatur   # ohne Telefon und Anzeige
    python3 -m unittest                       # Tests

Dauerbetrieb auf dem Raspberry Pi (Pfade und Benutzer in der Unit anpassen):

    sudo cp boled-telefon.service /etc/systemd/system/
    sudo systemctl enable --now boled-telefon
