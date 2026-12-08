# Navigace dronu v sadu

Semestrální práce z předmětu Objektově orientované programování na ČVUT FS.
Projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída
a rozšiřuje ho o odhad pohybu z kamery a řízení koncových manévrů podle polohy.
Součástí je simulace průletu ovocným sadem bez připojeného dronu.

## Hlavní funkce

- Meandrový průlet několika řadami sadu.
- Centrování mezi stromy pomocí bočních vzdáleností z 2D LiDARu.
- Odhad posunu a natočení z dvojic snímků kamery mířící k zemi.
- Převod obrazového posunu na metry pomocí kalibrace kamery a výšky nad zemí.
- Výjezd, přesun do sousední řady, otočka o 180° a nájezd řízené zpětnou vazbou o poloze.
- Kontrola kvality měření a nulový povel při ztrátě polohy během manévru.
- Nastavitelný počet řad, rozteč, rychlost a boční snos v simulaci.
- Grafické přehrání průletu a zobrazení chyby odhadu polohy.

## Struktura projektu

| Soubor | Obsah |
| --- | --- |
| `dron_launch/test_sad.py` | Hlavní řadič navigace, stavy a cíle manévrů |
| `dron_launch/opticky_tok.py` | Odhad lokální polohy a natočení z kamery |
| `dron_launch/lidar.py` | Výběr bočních vzdáleností ze skenu LiDARu |
| `dron_launch/simulace.py` | Model dronu, prostředí sadu a spuštění simulace |
| `dron_launch/vizualizace.py` | Zobrazení trajektorie a chyby odhadu |
| `dron_launch/ros_navigace.py` | Adaptér pro zprávy ROS 2 a diagnostický výstup |
| `tests/test_programu.py` | Pět základních testů pomocí `assert` |

## Použité technologie

- Python 3.10 nebo novější
- NumPy – práce s obrazovými a číselnými poli
- OpenCV – sledování bodů a odhad pohybu mezi snímky
- Matplotlib – zobrazení výsledků simulace
- ROS 2 – volitelné rozhraní pro příjem měření; offline simulace ho nevyžaduje

## Instalace

V terminálu otevři složku `navigace-sadu`, která obsahuje tento README,
a nainstaluj knihovny:

```sh
python -m pip install -r requirements.txt
```

## Spuštění simulace

Průlet třemi řadami s grafickým přehráním:

```sh
python -m dron_launch.simulace --graf
```

Vlastní nastavení a ukázka výpadku kamery:

```sh
python -m dron_launch.simulace --rady 4 --rozestup 3.5 --rychlost 0.7 --snos -0.02 --graf
python -m dron_launch.simulace --vypadek --graf
```

Bez přepínače `--graf` se výsledky vypíšou pouze do terminálu.

## Spuštění testů

```sh
python -m tests.test_programu
```

Pět testů ověřuje centrování LiDARem bez kamery, výjezd podle změřené polohy,
optický odhad posunu a úhlu včetně kvality, průlet třemi řadami a přerušení
při výpadku kamery. Test manévru kontroluje i zastavení při nenalezení další řady.
Nulový povel se kontroluje zvlášť pro `vx`, `vy` a `omega`.
Úspěšné dokončení vypíše `Všech 5 testů prošlo.`

## Objektový návrh

- **Zapouzdření:** `NavigaceSadu` spravuje stav automatu a cíle. Vstupy přijímá metodou `krok()` a stav zpřístupňuje metodou `get_stav()`.
- **Kompozice:** ROS uzel obsahuje řadič `NavigaceSadu` a odhad `OptickyTok`. Simulace propojuje stejné objekty s modelem dronu a sadu.
- **Dědičnost:** `UzelNavigaceSadu` dědí od třídy `Node` z ROS 2 a inicializuje ji přes `super()`.
- **Oddělení odpovědností:** řízení, odhad polohy, simulace a vykreslování mají vlastní třídy.

## Ukázka výsledku

![Průlet třemi řadami a chyba optického odhadu](docs/prulet.png)

## Stav projektu

Projekt je ověřený v offline simulaci se syntetickou kamerou a bočním snosem.
Mezi stromy se dron centruje pouze LiDARem; optická poloha řídí koncové manévry.
Rozteč řad se zadává parametrem. Při výpadku kamery během manévru řadič přejde
do poruchy a vrací nulový povel.
Stejně reaguje, pokud po nájezdu nenajde další řadu v časovém limitu.

Simulace nezahrnuje úplnou dynamiku letu ani poryvy větru. Spuštění ROS 2 uzlu
a let na skutečném dronu zůstávají k ověření. Výstup ROS adaptéru je diagnostický;
není dokončeným řízením letového kontroléru v režimu `GUIDED_NOGPS`.

## Další dokumentace

- [Fungování navigace, návrh tříd, parametry a připojení ROS 2](docs/fungovani.md)
- [Souvislost s výukou OOP a vysvětlení použitých principů](docs/vyuka.md)
