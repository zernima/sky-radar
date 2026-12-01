# Sky-Radar für Guition ESP32-4848S040

Flugzeug- und Satelliten-Radar für das 4"-Panel (480×480, ESP32-S3).

- **Flugzeuge:** Live-Positionen von OpenSky im Umkreis von 10 bis 200 km, mit Kurspfeil, Callsign und Flight Level. Zwischen zwei Abfragen werden die Positionen fortgeschrieben, damit sich die Punkte flüssig bewegen.
- **Satelliten:** Himmelsansicht mit Zenit in der Mitte und Horizont am Rand. Die Bahndaten (TLE) kommen von Celestrak, die Positionen rechnet der ESP32 selbst. Raumstationen sind gelb, dazu wird der nächste ISS-Überflug angezeigt.

## Installation (ohne Programmieren)
Öffne die Installationsseite dieses Repos (GitHub Pages) in Chrome oder Edge. Stecke das Panel per USB-C an und klicke auf **Installieren**. Danach verbindest du dich mit dem Handy mit dem WLAN `Sky-Radar-Setup` und trägst dort WLAN, Standort und OpenSky-Zugang ein.

Einstellungen kannst du später unter der Adresse ändern, die unten auf dem Radar angezeigt wird.

## Bedienung
| Tippen auf | Wirkung |
|---|---|
| Kopfzeile | zwischen Flugzeugen und Satelliten umschalten |
| ein Ziel | Details anzeigen, bei Satelliten zusätzlich die Bahn der nächsten 15 min |
| leere Fläche | Auswahl aufheben |
| − / + unten | Reichweite ändern (nur im Flugzeugmodus) |

## OpenSky-Zugang
Auf opensky-network.org einloggen, unter *Account → API Client* einen Client anlegen und `client_id` und `client_secret` auf der Einstellungsseite eintragen. Ohne Zugang läuft das Radar anonym, holt dann aber nur alle 4 Minuten neue Daten.

## Entwickler
PlatformIO-Projekt mit Arduino-Core 3 (pioarduino). Jeder Push auf `main` baut das Gesamt-Image und veröffentlicht die Installationsseite (`web/`) über GitHub Actions.
