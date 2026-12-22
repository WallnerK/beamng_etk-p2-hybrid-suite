# Einzelne Karosserieteile

Motorhaube, Kotflügel, Vordertür, Hintertür, Seitenwand mit hinterem Radlauf, Dach, Heckklappe, Stoßfänger vorn und hinten.
Vorlage ist die rechte Seite, die linke ist gespiegelt.

- `huelle.py`: glatte Fläche mit scharfer Schulterlinie, abgeleitet aus `../karosserie/flaeche.py`; Radlauflippe.
- `teile.py`: Umrisse und Fugen aller Teile (Fugenbreite 3,8 mm).
- `netz.py [Teil …]`: feines Spielnetz `netz_*.npz` (`t` Punkte in Metern, `n` Normalen, `haut` = Zahl der Dreiecke der Außenhaut, danach der Kantenumschlag). Bei Haube, Dach, Heckklappe und Stoßfängern steckt nur die rechte Hälfte in der Datei.
- `cad.py [Teil …]`: schreibt die Vorlagen für 3D Builds, `*.part.txt` und `main.asm.txt`.
- `bild.py bild.png s|f|r|F|R|a|b|t 0|1`: Bild von der Seite, vorn, hinten …; 1 zeigt das Netz. Vorher `netz.py` ausführen.

Dreiecke im Spielnetz, Außenhaut + Kantenumschlag:

| Teil | Dreiecke |
|---|---|
| Motorhaube | 914 + 244 |
| Kotflügel (je Seite) | 998 + 320 |
| Vordertür (je Seite) | 584 + 180 |
| Hintertür (je Seite) | 597 + 186 |
| Seitenwand (je Seite) | 1.825 + 746 |
| Dach | 720 + 168 |
| Heckklappe | 2.006 + 500 |
| Stoßfänger vorn | 1.478 + 936 |
| Stoßfänger hinten | 1.296 + 472 |
| ganze Karosserie | 19.606 |

Offen:

- Die Radlauflippe (6 mm) steckt nur im Spielnetz, nicht in den Vorlagen für 3D Builds.
- Türgriffe mit Griffmulden, Tankklappe, Scheiben, Leuchten, Grill, Einsätze in Lufteinlässen und Kiemen, Diffusor, Frontlippe, Schweller, Dachkantenspoiler, Reling und Spiegel fehlen.
- Kleine Fehler: Knick am Fuß der A-Säule, ungleich breite A-Säule, leicht stufige Spiegelung auf der Haube.
- Im Spiel noch nicht getestet; UVs, Material und jbeam fehlen.
