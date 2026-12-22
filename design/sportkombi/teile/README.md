# Einzelne Karosserieteile

Motorhaube, Kotflügel, Vordertür, Hintertür, Seitenwand mit hinterem Radlauf, Dach, Heckklappe, Stoßfänger vorn und hinten.
Vorlage ist die rechte Seite, die linke ist gespiegelt.

- `huelle.py`: glatte Fläche mit scharfer Schulterlinie, abgeleitet aus `../karosserie/flaeche.py`; Radlauflippe.
- `teile.py`: Umrisse und Fugen aller Teile (Fugenbreite 3,8 mm).
- `netz.py [Teil …]`: feines Spielnetz `netz_*.npz` (`t` Punkte in Metern, `n` Normalen, `haut` = Zahl der Dreiecke der Außenhaut, danach der Kantenumschlag). Bei Haube, Dach, Heckklappe und Stoßfängern steckt nur die rechte Hälfte in der Datei.
- `licht.py`: Scheinwerfer und Rückleuchten (rechts) als Spielnetz `licht_*.npz`; `m` = Material je Dreieck, `namen` = Materialliste. Jede Lichtfunktion hat ein eigenes Material: Tagfahrlicht, Abblendlicht, Fernlicht, Blinker, Rücklicht, Bremslicht, Rückfahrlicht. Die Rückleuchte ist geteilt: `seite` sitzt an der Seitenwand, `klappe` bewegt sich mit der Heckklappe.
- `cad.py [Teil …]`: schreibt die Vorlagen für 3D Builds, `*.part.txt` und `main.asm.txt`.
- `cad_licht.py`: Vorlagen der Leuchten für 3D Builds, `headlight_*` und `taillight_*`, dazu `main.asm.txt`. Immer nach `cad.py` ausführen, das die Datei ohne Leuchten schreibt.
- `bild.py bild.png s|f|r|F|R|a|b|t|L|M 0|1`: Bild von der Seite, vorn, hinten …; L und M sind die Leuchten nah; 1 zeigt das Netz. `LICHT=0` schaltet die Leuchten aus. Vorher `netz.py` und `licht.py` ausführen.

Dreiecke im Spielnetz, beide Seiten zusammen, mit Kantenumschlag:

| Teil | Dreiecke |
|---|---|
| Motorhaube | 1.958 |
| Kotflügel (2) | 4.036 |
| Vordertüren (2) | 2.544 |
| Hintertüren (2) | 2.638 |
| Seitenwände (2) | 8.150 |
| Dach | 1.556 |
| Heckklappe | 3.830 |
| Stoßfänger vorn | 3.404 |
| Stoßfänger hinten | 2.868 |
| Karosserie | 30.984 |
| Scheinwerfer (2) | 16.810 |
| Rückleuchten außen (2) | 5.788 |
| Rückleuchten in der Klappe (2) | 2.378 |
| Leuchten | 24.976 |
| zusammen | 55.960 |

Offen:

- Die Radlauflippe (6 mm) steckt nur im Spielnetz, nicht in den Vorlagen für 3D Builds. Dort sind auch einige umgelegte Kanten schmaler (Seitenwand 7 mm, Dach und Stoßfänger 3 bis 4 mm).
- In 3D Builds sind die Leuchtengläser undurchsichtig und Brems- und Rückfahrlicht glatte Blöcke; im Spielnetz sind es kleine Prismen.
- Kleine Fehler: winziger Knick der Schulterlinie an der hinteren Türfuge, innere untere Ecken der Kennzeichenmulde leicht unsauber.
- Türgriffe mit Griffmulden, Tankklappe, Scheiben, Grill, Einsätze in Lufteinlässen und Kiemen, Diffusor, Frontlippe, Schweller, Dachkantenspoiler, Reling und Spiegel fehlen.
- Im Spiel noch nicht getestet; UVs, Material und jbeam fehlen.
