# Navigace dronu v sadu

Semestrální projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída. Cílem je využít optický tok k odhadu lokální polohy a podle ní řídit meandrový průjezd bez GPS.

## Struktura projektu

- `dron_launch/test_sad.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `dron_launch/opticky_tok.py` obsahuje třídu `OptickyTok`. Z dvojic snímků odhaduje polohu a natočení pro navigaci.
- `tests/test_navigace.py` ověřuje sekvenci manévrů, reakci na snos a ztrátu měření.
- `tests/test_opticky_tok.py` ověřuje metrický posun, změnu výšky, otočku i ztrátu obrazových dat.

LiDAR řídí centrování a potvrzuje konec řádku. Od místa výjezdu se odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Každý krok vyhodnotí chybu x, y a yaw. Do další fáze lze přejít po potvrzení polohy a natočení v toleranci čerstvými měřeními. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru. Při ztrátě měření řadič vrací nulový požadavek a přechází do stavu poruchy.

`NavigaceSadu` zapouzdřuje stav automatu a průběh manévru. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` definují rozhraní řadiče. Vstupní yaw je spojitý v radiánech, takže například 179° → 181° představuje změnu o 2°.

## Spuštění testů

V kořeni projektu spusť s Pythonem 3.10 nebo novějším:

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

## Optický tok

Kamera míří kolmo k přibližně rovnému povrchu a je umístěná v ose otáčení dronu. Horní okraj rektifikovaného snímku míří dopředu, pravý doprava. `KalibraceKamery` uchovává ohniskové vzdálenosti a hlavní bod v pixelech pro rozlišení použitého snímku. Ke každému snímku patří změřená výška nad povrchem v metrech a čas v sekundách ve stejné soustavě jako LiDAR.

`OptickyTok.aktualizuj(obraz, vyska, cas)` přijímá šedotónový snímek `uint8`. První snímek zakládá lokální soustavu s nulovou polohou a natočením. U dalších snímků Lucasova–Kanadeova metoda sleduje body v obou směrech. Kalibrace a výška převádějí souřadnice každého bodu do roviny země. RANSAC z nich odhadne společný posun a rotaci. Inverze převádí zdánlivý pohyb země na pohyb kamery. Výsledkem je `Poloha` pro metodu `NavigaceSadu.krok`. [Dokumentace optického toku v OpenCV](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html)

Odhad kontroluje počet, podíl a rozložení bodů souhlasících s modelem a měřítko transformace. Při ztrátě souvislé sekvence vrací `None` a uloží důvod do `chyba`. Před další jízdou je potřeba založit nový počátek odhadu pomocí `reset()` a vytvořit nový řadič. Náklon kamery, nerovnosti povrchu a chyba výšky zkreslují měření. Integrovaná poloha může s časem driftovat.

## Připojení k ROS 2

ArduCopter v `GUIDED_NOGPS` přijímá cíle orientace. Pro stávající typ rychlostního povelu připadá v úvahu `GUIDED` s platnou lokální polohou z navigace bez GPS. Integrace ROS 2, funkce s letovou jednotkou a přesnost ve větru zůstávají k ověření. Viz [ArduPilot – Copter Commands in Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) a [Non-GPS Navigation](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html).
