# Einzelne Karosserieteile

Motorhaube, Kotflügel, Vordertür, Hintertür, Seitenwand mit hinterem Radlauf, Dach, Heckklappe, Stoßfänger vorn und hinten.
Vorlage ist die rechte Seite, die linke ist gespiegelt.

- `huelle.py`: glatte Fläche mit scharfer Schulterlinie, abgeleitet aus `../karosserie/flaeche.py`; Radlauflippe.
- `teile.py`: Umrisse und Fugen aller Teile (Fugenbreite 3,8 mm).
- `netz.py [Teil …]`: feines Spielnetz `netz_*.npz` (`t` Punkte in Metern, `n` Normalen, `haut` = Zahl der Dreiecke der Außenhaut, danach der Kantenumschlag). Bei Haube, Dach, Heckklappe und Stoßfängern steckt nur die rechte Hälfte in der Datei.
- `licht.py`: Scheinwerfer und Rückleuchten (rechts) als Spielnetz `licht_*.npz`; `m` = Material je Dreieck, `namen` = Materialliste. Jede Lichtfunktion hat ein eigenes Material: Tagfahrlicht, Abblendlicht, Fernlicht, Blinker, Rücklicht, Bremslicht, Rückfahrlicht. Die Rückleuchte ist geteilt: `seite` sitzt an der Seitenwand, `klappe` bewegt sich mit der Heckklappe.
- `anbau.py`: Nieren, Einsätze der Lufteinlässe, Kiemen, Diffusor und Endrohre (rechts) als Spielnetz `anbau_*.npz`, Aufbau wie bei `licht_*.npz`.
- `cad.py [Teil …]`: schreibt die Vorlagen für 3D Builds, `*.part.txt` und `main.asm.txt`.
- `cad_anbau.py`: Vorlagen der Anbauteile für 3D Builds. Nach `cad.py`, vor `cad_licht.py` ausführen.
- `cad_licht.py`: Vorlagen der Leuchten für 3D Builds, `headlight_*` und `taillight_*`, dazu `main.asm.txt`. Immer zuletzt ausführen; `cad.py` schreibt die Datei ohne Leuchten und Anbauteile.
- `bild.py bild.png s|f|r|F|R|a|b|t|L|M 0|1`: Bild von der Seite, vorn, hinten …; L und M sind die Leuchten nah; 1 zeigt das Netz. `LICHT=0` schaltet die Leuchten aus. Weitere Ansichten: N Front, D Diffusor, G und T Heckklappe, S Radlauf hinten. Vorher `netz.py`, `licht.py` und `anbau.py` ausführen.

Dreiecke im Spielnetz, beide Seiten zusammen, mit Kantenumschlag:

| Teil | Dreiecke |
|---|---|
| Motorhaube | 2.736 |
| Kotflügel (2) | 3.972 |
| Vordertüren (2) | 2.508 |
| Hintertüren (2) | 2.436 |
| Seitenwände (2) | 7.824 |
| Dach | 1.556 |
| Heckklappe | 3.322 |
| Stoßfänger vorn | 3.092 |
| Stoßfänger hinten | 3.022 |
| Karosserie | 30.468 |
| Scheinwerfer (2) | 16.328 |
| Rückleuchten außen (2) | 5.864 |
| Rückleuchten in der Klappe (2) | 2.496 |
| Leuchten | 24.688 |
| Nieren (2) | 5.842 |
| Lufteinlässe | 2.946 |
| Kiemen (2) | 714 |
| Diffusor | 2.444 |
| Endrohre (4) | 2.880 |
| Anbauteile | 14.826 |
| zusammen | 69.982 |

Die Hüllfläche ist an der Frontecke unter dem Scheinwerfer und am ganzen Heck neu aufgebaut: glatte Fläche statt der unruhigen Nachzeichnung, Kanten und Umrisse bleiben. Verschiebung gegen vorher, senkrecht zur Fläche:

| Bereich | Median | 95 % | größte |
|---|---|---|---|
| unter dem Scheinwerfer | 0,7 mm | 2,6 mm | 3,6 mm |
| Seite über dem Hinterrad | 0,9 mm | 4,1 mm | 5,9 mm |
| neben der Heckscheibe | 0,3 mm | 2,3 mm | 3,7 mm |
| Heck unten | 0,7 mm | 2,5 mm | 5,3 mm |
| Türen | 0,0 mm | 0,1 mm | 1,2 mm |

Offen:

- Die Radlauflippe (6 mm) steckt nur im Spielnetz, nicht in den Vorlagen für 3D Builds. Dort sind auch einige umgelegte Kanten schmaler (Seitenwand 7 mm, Dach und Stoßfänger 3 bis 4 mm).
- In 3D Builds sind die Leuchtengläser undurchsichtig und Brems- und Rückfahrlicht glatte Blöcke; im Spielnetz sind es kleine Prismen.
- Kleine Fehler: Lichtreflexe auf der Motorhaube über dem Scheinwerfer leicht zackig, Ende des hinteren Blinkers wirkt rot, kleine helle Stelle an der Oberkante des Diffusors.
- Türgriffe mit Griffmulden, Tankklappe, Scheiben, Innenraum, Räder, Radhausschalen, Frontlippe, Schweller, Dachkantenspoiler, Reling und Spiegel fehlen.
- Im Spiel noch nicht getestet; UVs, Material und jbeam fehlen.
