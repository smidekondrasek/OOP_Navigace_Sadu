# Navigace dronu v sadu

Semestrální práce z OOP na ČVUT FS. Projekt navazuje na bakalářskou práci
Ondřeje Šmída a upravuje řízení koncových manévrů podle zpětné vazby o poloze.

## Funkce programu

- Centrování mezi stromy podle bočních vzdáleností z 2D LiDARu.
- Odhad pohybu z kamery mířící k zemi s využitím kalibrace a výšky nad zemí.
- Výjezd, boční přesun, otočka o 180° a nájezd podle cílové polohy a směru.
- Kontrola čerstvosti měření a nulový povel při poruše.
- ROS 2 rozhraní a volitelný rychlostní výstup pro ArduCopter v GUIDED přes MAVROS.

Výjezd je ve výchozím nastavení 3 m, přesun do další řady 3 m a nájezd 3 m.
Rozteč se zadává v nastavení. Časový limit znamená poruchu, nikoli dosažení cíle.

## Struktura projektu

| Soubor | Obsah |
| --- | --- |
| `dron_launch/navigace.py` | Datové třídy, nastavení, stavový automat a řízení pohybu |
| `dron_launch/lidar.py` | Výběr bočních vzdáleností ze skenu |
| `dron_launch/opticky_tok.py` | Odhad polohy a natočení z obrazových bodů |
| `dron_launch/ros_navigace.py` | Příjem měření v ROS 2 a publikování povelů |
| `dron_launch/basic_tests.py` | Čtyři samostatné testovací funkce s `assert` |

## Technologie a instalace

Python 3.10 nebo novější, NumPy a OpenCV; ROS 2 a MAVROS pro připojení k FC.
Z kořene projektu nainstaluj knihovny: `python -m pip install -r requirements.txt`.
Testy řadiče používají jen standardní Python a nevyžadují kameru ani ROS.

## Spuštění testů

V připraveném prostředí na tomto počítači spusť z kořene projektu:

```powershell
.\.venv\Scripts\python.exe -m dron_launch.basic_tests
```

S běžně dostupným Pythonem stačí `python -m dron_launch.basic_tests`.
Výsledek: `Všechny 4 testy prošly.` Nepoužívej `-O`, které vypíná `assert`.
Testy připravují vstupy, volají `krok()` a kontrolují centrování, výjezd,
pořadí koncových manévrů a poruchu při výpadku polohy z kamery.
Model letu, test obrazového odhadu a simulovaný průlet již součástí testů nejsou.

## Objektový návrh

`NavigaceSadu` zapouzdřuje stav a cíle. `Poloha`, `BocniVzdalenosti` a `Povel`
předávají data. ROS uzel obsahuje vlastní navigaci a odhad: jde o kompozici.
`UzelNavigaceSadu(Node)` používá dědičnost a inicializaci předka přes `super()`.
**Polymorfismus:** `DiagnostickyVystup` a `GuidedVystup` dědí od `VystupPovelu`.
Oba přepisují `vytvor_zpravu(povel)`: první vytvoří `TwistStamped`, druhý
`PositionTarget`. Společná `odesli()` zavolá správnou implementaci podle objektu.
Stejný povel tedy přes společné rozhraní získá podobu potřebnou pro daný výstup.
Třídy jsou ve stejném modulu `ros_navigace.py`; rozhodování o povolení GUIDED
zůstává v uzlu. Callbacky jsou obsluha událostí, nikoli automaticky přepsané metody.

## Stav projektu

Čtyři testy ověřují řadič na připravených polohách a vzdálenostech.
Optický tok zůstává v programu, ale bez reálné kalibrace a vhodných snímků není
jeho přesnost pro konkrétní kameru ověřená. Neproběhlo ověření souvislého letu.
Výstup GUIDED vyžaduje vlastní platný navigační odhad ve FC. Převod zpráv byl
ověřen offline s náhradami ROS; celá ROS/MAVROS/SITL sestava a skutečný let ne.
Uzel sám neodjišťuje motory, nevzlétá ani nemění režim.

[Technické podrobnosti a ROS 2](docs/fungovani.md) · [Vazba na výuku OOP](docs/vyuka.md)
