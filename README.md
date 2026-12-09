# Navigace dronu v sadu

Semestrální práce z předmětu Objektově orientované programování na ČVUT FS.
Projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída.
Koncové manévry doplňuje o odhad pohybu z kamery a řízení podle polohy.

## Co program dělá

- Mezi stromy se centruje pomocí bočních vzdáleností z 2D LiDARu.
- Při výjezdu, přesunu do další řady, otočce o 180° a nájezdu používá optický odhad polohy a úhlu.
- Posun obrazových bodů převádí na metry pomocí kalibrace kamery a výšky nad zemí.
- Do další fáze přejde po dosažení cíle v toleranci a potvrzení čerstvým měřením.
- Při ztrátě polohy během manévru nebo překročení limitu přejde do poruchy a vrací nulový povel.

Rozteč řad se zadává v nastavení. Kamera ji sama neměří. Časový limit slouží
k přerušení neúspěšného manévru, nikoli k potvrzení ujeté vzdálenosti.

## Struktura projektu

| Soubor | Obsah |
| --- | --- |
| `dron_launch/navigace.py` | Hlavní řadič, datové třídy, stavy a cíle manévrů |
| `dron_launch/opticky_tok.py` | Odhad lokální polohy a natočení z kamery |
| `dron_launch/lidar.py` | Výběr bočních vzdáleností ze skenu LiDARu |
| `dron_launch/ros_navigace.py` | ROS 2 adaptér, diagnostika a rychlostní povely pro GUIDED přes MAVROS |
| `dron_launch/basic_tests.py` | Pět funkcí s `assert` a pomocný model vytvářející testovací vstupy |

## Instalace a testy

Použij Python 3.10 nebo novější. V terminálu otevři složku `navigace-sadu`
obsahující tento README a spusť:

```sh
python -m pip install -r requirements.txt
python -m dron_launch.basic_tests
```

Krátké události a tabulka průběhu manévrů se vypisují automaticky. Pro samotný závěrečný výsledek použij `--tise`:

```sh
python -m dron_launch.basic_tests --tise
```

Potřebné knihovny jsou NumPy a OpenCV. Testy nevyžadují ROS 2 ani dron.
Spouštěj je bez přepínače `-O`, který vypíná kontroly `assert`.
Po úspěšném dokončení se vypíše `Všech 5 testů prošlo.`

| Test | Co kontroluje |
| --- | --- |
| Centrování | Správný směr korekce podle LiDARu, i bez kamery |
| Koncový manévr | Přechody podle polohy a úhlu, čekání na kameru a poruchu při chybějící další řadě |
| Optický tok | Posun, natočení a kvalitu odhadu ze syntetických snímků |
| Průlet třemi řadami | Dva úplné manévry a chybu odhadu při bočním snosu |
| Výpadek kamery | Přechod do poruchy a nulové `vx`, `vy`, `omega` |

Pomocný model má pevné tři koridory o délce 6 m a rozteči 3 m.
Ukládá jen změny stavů, konečnou polohu a hodnoty kontrolované testy.
Samostatná aplikace simulace ani grafické přehrávání nejsou součástí projektu.

## Objektový návrh

- **Zapouzdření:** `NavigaceSadu` spravuje stav a cíle. Měření přijímá přes `krok()` a stav zpřístupňuje přes `get_stav()`. `OptickyTok` uchovává obrazovou referenci a odhad.
- **Kompozice:** ROS uzel obsahuje vlastní řadič a optický odhad. Testy propojují stejné objekty s pomocným modelem.
- **Dědičnost:** `UzelNavigaceSadu` dědí od `Node` z ROS 2 a inicializuje předka přes `super()`.
- **Datové objekty:** `Poloha`, `BocniVzdalenosti` a `Povel` předávají data mezi částmi programu.

Tok dat při koncovém manévru je **snímek a výška → optický odhad → Poloha → řadič → Povel**.
Při centrování řadič používá LiDAR.

## ROS 2 a omezení ověření

ROS adaptér přijímá obraz, výšku a sken. Publikuje diagnostiku a po explicitním povolení také rychlostní povely pro ArduCopter v `GUIDED` přes MAVROS.
Jeho instalace a spuštění jsou popsané v [technické dokumentaci](docs/fungovani.md#připojení-k-ros-2).

Ověření proběhlo pouze pomocí pěti offline testů. Pomocný model nezahrnuje
letovou dynamiku, náklon ani poryvy větru. Optický odhad může driftovat.
Propojení pro `GUIDED` bylo ověřeno offline s náhradami ROS zpráv a publisherů.
Celý ROS/MAVROS proces, ArduPilot SITL ani skutečný let zde ověřené nejsou.
Režim `GUIDED_NOGPS` tento rychlostní výstup nepodporuje.

## Další dokumentace

- [Fungování navigace a připojení ROS 2](docs/fungovani.md)
- [Souvislost s výukou OOP](docs/vyuka.md)

## Výpis průběhu

Běžné spuštění ukáže krátké české události a tabulku pouze během výjezdu,
bočního přesunu, otočky a nájezdu. Mezi stromy se vypisují jen důležité události.
Nad tabulkou je cíl x, y a směr ve stejné lokální mapě jako odhad.
Sloupce obsahují čas od začátku scénáře, vzdálenost do cíle
a požadované rychlosti vx, vy a omega. Odhad polohy a chyba směru
jsou dostupné pouze v podrobném výpisu `--podrobne`. Průběh se obnovuje přibližně po sekundě modelového
času; test může běžet rychleji než skutečný čas.

`Zbývá` je přímá vzdálenost od odhadu kamery k cíli aktuální fáze, nikoli
přesné změření skutečné zbývající dráhy. Pomlčky `--` označují chybějící nebo
staré měření. Při poruše se zobrazí důvod a požadavek na zastavení.
Rychlosti jsou výslovně označené jako požadavek řadiče: kladné vx vpřed,
kladné vy doleva a kladná omega otáčí doleva. vx/vy jsou v m/s, omega v rad/s.
Cíl a chyba směru jsou pro čitelnost ve stupních. Nejde o naměřené rychlosti.
MAVROS dostává tyto požadované vx, vy, vz=0 a omega; cíl a odhad do této
rychlostní zprávy neposíláme. Převod os provede MAVROS podle popisu níže.

Test výpadku kamery musí záměrně skončit poruchou a nulovým povelem.
Až potom příkazy `assert` potvrdí, že reakce byla správná.

Podrobný výpis LiDARu, odhadnuté polohy a požadovaných rychlostí zapne
`--podrobne`; přepínač `--tise` vypíše pouze závěrečný výsledek pěti testů.
Starší `--vypis` nadále funguje jako běžný přehledný výpis.

V aktuálně připravené složce projektu na Windows použij:

```powershell
.\.venv\Scripts\python.exe -m dron_launch.basic_tests
.\.venv\Scripts\python.exe -m dron_launch.basic_tests --podrobne
.\.venv\Scripts\python.exe -m dron_launch.basic_tests --tise
```

Složka `.venv` obsahuje místní Python a knihovny, není součástí navigačního
algoritmu ani distribuovaného ZIPu. Na jiném počítači se musí prostředí připravit
znovu; po instalaci Pythonu a knihoven platí obecné příkazy uvedené výše.

ROS uzel používá stejnou tabulku přes logger. Parametr `podrobny_vypis:=true`
zapne podrobnou diagnostiku. `Povel předán MAVROSu` znamená publikování zprávy,
nikoli potvrzení vykonání ve FC. Perioda publikování zůstává 0,05 s; omezený
je pouze textový výpis. Metody `get_popis_stavu()`, `get_popis_cile()`, `get_radek_prubehu()` a
`get_popis_kroku()` vracejí text a nemění řízení ani jeho cíle.

## Výstup do flight kontroléru

Adaptér podporuje rychlostní povely pro ArduCopter v `GUIDED` přes MAVROS.
Zapíná je parametr `povolit_guided:=true`; výchozí režim je pouze diagnostický.
Používá `/mavros/setpoint_raw/local`, souřadnice těla dronu a nulovou svislou
rychlost. Vyžaduje připojený a odjištěný FC v GUIDED a čerstvou lokální polohu.
Program sám neodjišťuje motory, nevzlétá a nepřepíná letový režim.

FC potřebuje vlastní platný navigační odhad. Předávání naší optické odometrie
do EKF není součástí tohoto projektu. Převod zpráv a blokování při výpadcích
byly ověřeny offline; celá ROS/MAVROS/SITL sestava a skutečný let zatím ne.
Podmínky, maska zprávy, převod os a postup ověření jsou v
[technické dokumentaci](docs/fungovani.md#rychlostní-výstup-pro-guided).
