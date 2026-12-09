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
| `dron_launch/ros_navigace.py` | Volitelný ROS 2 adaptér a diagnostický výstup |
| `dron_launch/basic_tests.py` | Pět funkcí s `assert` a pomocný model vytvářející testovací vstupy |

## Instalace a testy

Použij Python 3.10 nebo novější. V terminálu otevři složku `navigace-sadu`
obsahující tento README a spusť:

```sh
python -m pip install -r requirements.txt
python -m dron_launch.basic_tests
```

Pro výpis povelů při testovacím průletu a výpadku kamery přidej `--vypis`:

```sh
python -m dron_launch.basic_tests --vypis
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

ROS adaptér přijímá obraz, výšku a sken a publikuje diagnostický povel.
Jeho instalace a spuštění jsou popsané v [technické dokumentaci](docs/fungovani.md#připojení-k-ros-2).

Ověření proběhlo pouze pomocí pěti offline testů. Pomocný model nezahrnuje
letovou dynamiku, náklon ani poryvy větru. Optický odhad může driftovat.
ROS uzel ani skutečný let nejsou ověřené; výstup adaptéru není dokončeným
řízením letového kontroléru v režimu `GUIDED_NOGPS`.

## Další dokumentace

- [Fungování navigace a připojení ROS 2](docs/fungovani.md)
- [Souvislost s výukou OOP](docs/vyuka.md)

## Výpis povelů

Výpis `MODEL` ukazuje povely v offline testu, přibližně po sekundě modelového
času a při změně stavu. Není to komunikace s ROS ani skutečným dronem.
Závěr průletu vypíše `DOKONCENO` a nulové rychlosti, výpadek kamery stav `PORUCHA`.

Spuštěný ROS uzel vypisuje `ROS diagnostika` po publikování zprávy,
přibližně jednou za sekundu a při změně stavu. Zprávy se dále publikují
každých 0,05 s; omezený je pouze výpis v terminálu.
`vx` je rychlost dopředu, `vy` doleva v m/s a `omega` rychlost otáčení v rad/s.
Topic je `/navigace_sadu/diagnosticky_povel`. Adaptér neposílá příkazy
letovému kontroléru. K tomu by byla nutná další integrace s platnou lokální
navigací a vhodným režimem FC; samotný výpis nepotvrzuje přijetí ani provedení povelu.
