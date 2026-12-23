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
- `kit.py [Teil …]`: Außenspiegel, Türgriffe, Tankklappe, Frontlippe, Schweller, Dachspoiler mit drittem Bremslicht, Reling, Antenne, Wischer, leere Kennzeichen, Zierstreifen und ein schlichter Platzhalter für den Innenraum, als `anbau_*.npz`. Spiegel und Griffe haben je Tür eigene Dateien, das dritte Bremslicht ein eigenes Material (`bremslicht_oben`). Dateien mit dem Feld `ganz` sind vollständig und werden nicht gespiegelt; die Tankklappe sitzt nur rechts. Achsen der Netze: +x ist die linke Wagenseite.
- `cad.py [Teil …]`: schreibt die Vorlagen für 3D Builds, `*.part.txt` und `main.asm.txt`.
- `cad_anbau.py`: Vorlagen der Anbauteile für 3D Builds. Nach `cad.py`, vor `cad_licht.py` ausführen.
- `cad_raeder.py`: Vorlagen der Scheiben, Räder, Bremsen und Radhausschalen für 3D Builds. Ebenfalls vor `cad_licht.py` ausführen.
- `cad_kit.py`: Vorlagen zu `kit.py` für 3D Builds, ohne Wischer und Innenraum. Vor `cad_licht.py` ausführen.
- `cad_licht.py`: Vorlagen der Leuchten für 3D Builds, `headlight_*` und `taillight_*`, dazu `main.asm.txt`. Immer zuletzt ausführen; `cad.py` schreibt die Datei ohne Leuchten und Anbauteile.
- `bild.py bild.png s|f|r|F|R|a|b|t|L|M 0|1`: Bild von der Seite, vorn, hinten …; L und M sind die Leuchten nah; 1 zeigt das Netz. `LICHT=0` schaltet die Leuchten aus. Weitere Ansichten: N Front, D Diffusor, G und T Heckklappe, S Radlauf hinten. Statt eines Kürzels geht auch eine Kamera: `'((x,y,z),(Ziel x,y,z),Brennweite)'`, y = Fahrtrichtung nach hinten. Vorher `netz.py`, `licht.py`, `anbau.py`, `scheiben.py`, `raeder.py` und `kit.py` ausführen.

Dreiecke im Spielnetz, beide Seiten zusammen, mit Kantenumschlag:

| Teil | Dreiecke |
|---|---|
| Motorhaube | 2.746 |
| Kotflügel (2) | 4.228 |
| Vordertüren (2) | 3.408 |
| Hintertüren (2) | 3.274 |
| Seitenwände (2) | 8.088 |
| Dach | 1.556 |
| Heckklappe | 3.322 |
| Stoßfänger vorn | 3.228 |
| Stoßfänger hinten | 3.154 |
| **Karosserie** | **33.004** |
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
| Außenspiegel (2) | 3.124 |
| Türgriffe (4) | 2.264 |
| Zierstreifen | 1.874 |
| Frontlippe | 1.690 |
| Schweller (2) | 1.496 |
| Dachspoiler mit Bremslicht | 1.382 |
| Dachreling (2) | 1.044 |
| Wischer (3) | 720 |
| Antenne | 448 |
| Tankklappe | 238 |
| Kennzeichen (2) | 196 |
| **Anbauteile, zweiter Teil (`kit.py`)** | **14.476** |
| Innenraum, Platzhalter | 2.174 |
| Fenster Vordertüren (2) | 1.528 |
| Fenster Hintertüren (2) | 1.800 |
| Fenster Seitenwände (2) | 1.438 |
| Säulenblenden innen (2) | 940 |
| Frontscheibe mit Windlauf | 1.692 |
| Heckscheibe | 1.086 |
| **Scheiben** | **8.484** |
| Radhausschalen und Unterboden | 2.144 |
| Räder (4 × 5.560) | 22.240 |
| Bremsen (4 × 526) | 2.104 |
| **Räder und Radhäuser** | **26.488** |
| **zusammen** | **124.154** |

Räder und Freigang (`raeder.py`, Mitte der Räder bei X 2968 und 0):

| | vorn | hinten |
|---|---|---|
| Reifen, Felge | 255/35 R20, 8,5J | 285/30 R20, 10J |
| Spur | 1630 mm | 1650 mm |
| Kleinster Abstand Reifen zum Blech, geradeaus | 34 mm | 43 mm |
| Luft über dem Reifen bis zur Radlaufkante | 29,5 mm | 31 mm |
| Reifen steht oben hinter der Radlaufkante | 7 mm | 12,5 mm |
| Reifen berührt beim Einfedern die Schale ab etwa | 50 mm | 70 mm |
| Reifen berührt beim Einfedern das Blech ab etwa | 50 mm | 85 mm |

Lenkeinschlag bis 42° ist in Fahrhöhe und bei 30 mm Einfedern frei, bei 50 mm streift der Reifen. Gemessen ohne Sturzänderung, mit Frontlippe und Schwellern. Vorn begrenzt damit das Blech den Federweg; hinten kommt die Schale zuletzt etwa 15 mm früher als das Blech.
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
- Kleine Fehler: ein winziger schwarzer Strich in der Mulde des Kennzeichens (vom Schild verdeckt).
- Die Datei mit der fertigen Form (`design.mesh.txt`) schreibt 3D Builds bei dieser Größe nicht mehr; das Öffnen dauert auf langsamen Geräten länger.
- Reifen ohne Profil, das kommt über die Textur.
- Der Zierstreifen ist hier ein dünnes Netz 0,9 mm über dem Lack (Material `zierstreifen`), an jeder Fuge getrennt. Im Spiel wird er eine Textur, ebenso die Fuge der Tankklappe.
- In 3D Builds fehlen die Griffmulden, die Wischer, der Platzhalter-Innenraum und die Blinkerlinie im Spiegel; die Radhausschalen haben dort noch die alte, niedrigere Form, und das hintere Kennzeichen steht einige Millimeter weiter ab.
- Der Innenraum ist nur ein Platzhalter.
- Im Spiel noch nicht getestet; UVs, Material und jbeam fehlen.
