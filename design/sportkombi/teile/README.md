# Einzelne Karosserieteile

Motorhaube, Kotflügel, Vordertür, Hintertür, Seitenwand mit hinterem Radlauf, Dach, Heckklappe, Stoßfänger vorn und hinten.
Vorlage ist die rechte Seite, die linke ist gespiegelt.

- `huelle.py`: glatte Fläche mit scharfer Schulterlinie, abgeleitet aus `../karosserie/flaeche.py`; Radlauflippe.
- `teile.py`: Umrisse und Fugen aller Teile (Fugenbreite 3,8 mm).
- `netz.py [Teil …]`: feines Spielnetz `netz_*.npz` (`t` Punkte in Metern, `n` Normalen, `haut` = Zahl der Dreiecke der Außenhaut, danach der Kantenumschlag). Bei Haube, Dach, Heckklappe und Stoßfängern steckt nur die rechte Hälfte in der Datei.
- `licht.py`: Scheinwerfer und Rückleuchten (rechts) als Spielnetz `licht_*.npz`; `m` = Material je Dreieck, `namen` = Materialliste. Jede Lichtfunktion hat ein eigenes Material: Tagfahrlicht, Abblendlicht, Fernlicht, Blinker, Rücklicht, Bremslicht, Rückfahrlicht. Die Rückleuchte ist geteilt: `seite` sitzt an der Seitenwand, `klappe` bewegt sich mit der Heckklappe.
- `anbau.py`: Nieren, Einsätze der Lufteinlässe, Kiemen, Diffusor und Endrohre (rechts) als Spielnetz `anbau_*.npz`, Aufbau wie bei `licht_*.npz`.
- `scheiben.py`: Scheiben mit schwarzen Rahmen, Säulenblenden, Windlauf, Radhausschalen und flacher Unterboden (rechts) als `anbau_*.npz`. Die Fenster sind je Tür getrennt (`fenster_vorn`, `fenster_hinten`, `fenster_seite`), die Heckscheibe gehört zur Klappe.
- `raeder.py`: Räder und Bremsen vorn und hinten, `rad_*.npz` und `bremse_*.npz`; Feld `ort` = Radmitte. Alle Radmaße stehen oben in `RAEDER`.
- `cad.py [Teil …]`: schreibt die Vorlagen für 3D Builds, `*.part.txt` und `main.asm.txt`.
- `cad_anbau.py`: Vorlagen der Anbauteile für 3D Builds. Nach `cad.py`, vor `cad_licht.py` ausführen.
- `cad_raeder.py`: Vorlagen der Scheiben, Räder, Bremsen und Radhausschalen für 3D Builds. Ebenfalls vor `cad_licht.py` ausführen.
- `cad_licht.py`: Vorlagen der Leuchten für 3D Builds, `headlight_*` und `taillight_*`, dazu `main.asm.txt`. Immer zuletzt ausführen; `cad.py` schreibt die Datei ohne Leuchten und Anbauteile.
- `bild.py bild.png s|f|r|F|R|a|b|t|L|M 0|1`: Bild von der Seite, vorn, hinten …; L und M sind die Leuchten nah; 1 zeigt das Netz. `LICHT=0` schaltet die Leuchten aus. Weitere Ansichten: N Front, D Diffusor, G und T Heckklappe, S Radlauf hinten. Statt eines Kürzels geht auch eine Kamera: `'((x,y,z),(Ziel x,y,z),Brennweite)'`, y = Fahrtrichtung nach hinten. Vorher `netz.py`, `licht.py`, `anbau.py`, `scheiben.py` und `raeder.py` ausführen.

Dreiecke im Spielnetz, beide Seiten zusammen, mit Kantenumschlag:

| Teil | Dreiecke |
|---|---|
| Motorhaube | 2.746 |
| Kotflügel (2) | 4.228 |
| Vordertüren (2) | 2.508 |
| Hintertüren (2) | 2.436 |
| Seitenwände (2) | 8.088 |
| Dach | 1.556 |
| Heckklappe | 3.322 |
| Stoßfänger vorn | 3.228 |
| Stoßfänger hinten | 3.154 |
| **Karosserie** | **31.266** |
| Scheinwerfer (2) | 16.326 |
| Rückleuchten außen (2) | 5.872 |
| Rückleuchten in der Klappe (2) | 2.496 |
| **Leuchten** | **24.694** |
| Nieren (2) | 5.842 |
| Lufteinlässe | 2.946 |
| Kiemen (2) | 714 |
| Diffusor | 2.452 |
| Endrohre (4) | 2.880 |
| **Anbauteile** | **14.834** |
| Fenster Vordertüren (2) | 1.528 |
| Fenster Hintertüren (2) | 1.800 |
| Fenster Seitenwände (2) | 1.438 |
| Säulenblenden innen (2) | 940 |
| Frontscheibe mit Windlauf | 1.660 |
| Heckscheibe | 1.086 |
| **Scheiben** | **8.452** |
| Radhausschalen und Unterboden | 1.504 |
| Räder (4 × 5.560) | 22.240 |
| Bremsen (4 × 526) | 2.104 |
| **Räder und Radhäuser** | **25.848** |
| **zusammen** | **105.094** |

Räder und Freigang (`raeder.py`, Mitte der Räder bei X 2968 und 0):

| | vorn | hinten |
|---|---|---|
| Reifen, Felge | 255/35 R20, 8,5J | 285/30 R20, 10J |
| Spur | 1630 mm | 1650 mm |
| Kleinster Abstand Reifen zum Blech, geradeaus | 34 mm | 43 mm |
| Luft über dem Reifen bis zur Radlaufkante | 29,5 mm | 31 mm |
| Reifen steht oben hinter der Radlaufkante | 7 mm | 12,5 mm |
| Reifen berührt beim Einfedern die Schale ab etwa | 40 mm | 50 mm |
| Reifen berührt beim Einfedern das Blech ab etwa | 50 mm | 80 mm |

Lenkeinschlag bis 42° ist in Fahrhöhe und bei 30 mm Einfedern frei, bei 50 mm streift der Reifen. Gemessen ohne Sturzänderung.
Auf Höhe der Achse ist die Karosserie schmaler als am Bogen; dort steht der Reifen 12 bis 38 mm weiter außen als das Blech.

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
- Kleine Fehler: ein winziger schwarzer Strich in der Mulde des Kennzeichens (vom Schild verdeckt), Frontscheibe an einer Stelle 4 mm höher als die Säule.
- Die Datei mit der fertigen Form (`design.mesh.txt`) schreibt 3D Builds bei dieser Größe nicht mehr; das Öffnen dauert auf langsamen Geräten länger.
- Reifen ohne Profil, das kommt über die Textur.
- Türgriffe mit Griffmulden, Tankklappe, Innenraum, Frontlippe, Schweller, Dachkantenspoiler, Reling und Spiegel fehlen.
- Im Spiel noch nicht getestet; UVs, Material und jbeam fehlen.
