# Navigace dronu v sadu

Semestrální práce z OOP na ČVUT FS. Projekt navazuje na bakalářskou práci a upravuje řízení koncových manévrů podle zpětné vazby o poloze.

## Funkce programu

- Centrování mezi stromy podle bočních vzdáleností z 2D LiDARu.
- Odhad pohybu z kamery mířící k zemi.
- Výjezd, boční přesun, otočka o 180° a nájezd podle cílové polohy a směru.
- Kontrola navigace a nulový povel při poruše.
- ROS 2 rozhraní a volitelný rychlostní výstup pro ArduCopter v režimu GUIDED přes MAVROS.

Výjezd je ve výchozím nastavení 3 m, přesun do další řady 3 m a nájezd 3 m. Časový limit znamená poruchu, nikoli dosažení cíle.

## Struktura projektu

| Soubor | Obsah |
| --- | --- |
| `dron_launch/navigace.py` | Datové třídy, nastavení, stavový automat a řízení pohybu |
| `dron_launch/lidar.py` | Výběr bočních vzdáleností ze skenu |
| `dron_launch/opticky_tok.py` | Odhad polohy a natočení z obrazových bodů |
| `dron_launch/ros_navigace.py` | Příjem měření v ROS 2 a publikování povelů |
| `dron_launch/basic_tests.py` | Čtyři samostatné testovací funkce s `assert` |

## Technologie a instalace

Pro základní testy stačí Python 3.10 nebo novější. Zpracování obrazu používá
NumPy a OpenCV. ROS 2 a MAVROS jsou potřeba pouze pro propojení se senzory
a letovým kontrolérem.

Knihovny pro zpracování obrazu nainstaluj z kořene projektu:

```powershell
python -m pip install "numpy>=1.24,<3" "opencv-python-headless>=4.10,<5"
```

Pro spuštění základních testů tyto knihovny ani ROS instalovat nemusíš.

## Spuštění testů

Z kořene projektu spusť:

```powershell
python -m dron_launch.basic_tests
```

| Test | Co ověřuje |
| --- | --- |
| Centrování | Správný směr boční korekce podle LiDARu. |
| Výjezd | Přechod až po potvrzení 3 m, nikoli po uplynutí času. |
| Koncový manévr | Pořadí přesunu, otočky o 180° a nájezdu. |
| Výpadek kamery | Trvalou poruchu a nulové požadované rychlosti. |

Výsledek: Všechny 4 testy prošly.
Testy připravují vstupy, volají `krok()` a kontrolují centrování, výjezd,
pořadí koncových manévrů a poruchu při výpadku polohy z kamery.



## Objektový návrh

`NavigaceSadu` zapouzdřuje stav a cíle. `Poloha`, `BocniVzdalenosti` a `Povel`
předávají data. ROS uzel obsahuje vlastní navigaci a odhad: jde o kompozici.
`UzelNavigaceSadu(Node)` používá dědičnost a inicializaci předka přes `super()`.
`DiagnostickyVystup` a `GuidedVystup` dědí od `VystupPovelu`.
Oba přepisují `vytvor_zpravu(povel)`: první vytvoří `TwistStamped`, druhý
`PositionTarget`. Společná `odesli()` zavolá správnou implementaci podle objektu.
Stejný povel tedy přes společné rozhraní získá podobu potřebnou pro daný výstup.
Třídy jsou ve stejném modulu `ros_navigace.py`; rozhodování o povolení GUIDED
zůstává v uzlu.

## Stav projektu

Čtyři testy ověřují řadič na připravených polohách a vzdálenostech.
Optický tok zůstává v programu, ale bez reálné kalibrace a vhodných snímků není
jeho přesnost pro konkrétní kameru ověřená. Neproběhlo ověření souvislého letu.
Převod zpráv byl ověřen offline s náhradami ROS; celá ROS/MAVROS/SITL sestava a skutečný let ne.
Uzel sám neodjišťuje motory, nevzlétá ani nemění režim.
