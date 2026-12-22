# Einzelne Karosserieteile

- `*.part.txt`, `main.asm.txt`: Vorlagen aus 3D Builds (Haube, Kotflügel rechts).
- `gen.py`: leitet die Kurven aus `../karosserie/flaeche.py` ab. Die umgelegte Kante (`fold`, `shell`) steht nur in den Vorlagen.
- `ordnen.py`: macht aus der exportierten Außenhaut ein geordnetes Netz (Reihen und Kanten entlang der Linien, Normalen aus der Vorlage).
- `hood_A.npz`, `fender_A.npz`: feines Netz, Punkte `t` in Metern und Normalen `n`.
- `ansicht.py`, `vergleich.png`: Bildvergleich der Detailstufen.

Arbeitsstand: `gen.py`, `ordnen.py` und `ansicht.py` enthalten noch Pfade des Arbeitsordners und brauchen den STL-Export aus 3D Builds.
Offen: Radlauflippe, Ausströmer, Spitze am Scheinwerfer, Spalt an der hinteren Haubenecke, Kantenumschlag im Spielnetz.
