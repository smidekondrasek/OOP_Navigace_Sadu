# Fungování navigace a technické podrobnosti

[Zpět na přehled projektu](../README.md)

Příkazy v tomto dokumentu se spouštějí z kořene repozitáře.

## Změny oproti bakalářské práci

| Oblast | Původní skript | Semestrální projekt |
| --- | --- | --- |
| Průlet mezi stromy | Boční korekce podle LiDARu | Stejný princip zapouzdřený v `NavigaceSadu`, funguje bez kamery |
| Koncové manévry | Rychlostní povel po dobu 3 sekund | Regulace vůči odhadnuté poloze a úhlu |
| Poloha a natočení | Bez obrazové zpětné vazby | Optický tok, kalibrace kamery a výška nad zemí |
| Členění | ROS uzel a navigace ve společném skriptu | Samostatný řadič, odhad, ROS adaptér a pomocná data pro testy |
| Ověření | Výpis vypočtených povelů | Automatické testy a opakovaný meandr se syntetickou kamerou |

Princip centrování a pořadí manévrů vycházejí z bakalářské práce.
Nová implementace doplňuje obrazovou zpětnou vazbu a lokální cíle,
kontrolu měření, testovatelný návrh tříd a pět testů s příkazy `assert`.
Sledování bodů Lucasovou–Kanadeovou metodou a robustní odhad transformace
provádí OpenCV. Vlastní kód zajišťuje volání algoritmů, kontrolu kvality,
metrický převod, skládání polohy a její využití v regulátoru.

## Struktura projektu

- `dron_launch/navigace.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `dron_launch/opticky_tok.py` obsahuje třídu `OptickyTok`. Z dvojic snímků odhaduje polohu a natočení pro navigaci.
- `dron_launch/ros_navigace.py` propojuje navigaci s obrazem, výškoměrem a LiDARem v ROS 2. Převod skenu je v `lidar.py`.
- `dron_launch/basic_tests.py` obsahuje pět testů s `assert` a pomocný model pro vytvoření jejich vstupů.

LiDAR řídí centrování mezi stromy a potvrzuje konec řádku. Ve stavu `CENTERING` řadič používá pouze boční vzdálenosti z LiDARu. Po potvrzení konce řádku čeká s nulovým povelem na čerstvou polohu z kamery. Od místa výjezdu odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Při těchto manévrech vyhodnocuje chybu x, y a yaw z optického toku. Do další fáze lze přejít po potvrzení cíle čerstvými měřeními. Po nájezdu se vrací k centrování LiDARem. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru.

Výpadek kamery při centrování umožňuje pokračovat podle LiDARu. Před výjezdem je nutná platná optická zpětná vazba. Ztráta polohy během manévru nebo výpadek LiDARu po zahájení navigace vede k nulovému povelu a poruše.

## Návrh tříd

```mermaid
classDiagram
    Node <|-- UzelNavigaceSadu
    UzelNavigaceSadu *-- NavigaceSadu
    UzelNavigaceSadu *-- OptickyTok
    OptickyTok *-- KalibraceKamery
    OptickyTok ..> Poloha
    NavigaceSadu ..> Poloha
    NavigaceSadu ..> BocniVzdalenosti
    NavigaceSadu ..> Povel
    Sad ..> BocniVzdalenosti
    ModelDronu ..> Povel
```

Plná šipka s trojúhelníkem znamená dědičnost. Kosočtverec označuje
objekty spravované uvnitř jiné instance. Přerušované šipky ukazují
datové typy používané v rozhraní.

V testovacím modelu funkce `simuluj` vytvoří `Sad`, `ModelDronu`,
`OptickyTok` a `NavigaceSadu`. Model vytvoří snímek a objekt sadu
vypočítá vzdálenosti paprsků od vegetace. Odhad vrátí `Poloha`.
Řadič vrátí `Povel`, podle kterého model změní svou polohu. Průběžný
výsledek se vyhodnotí vůči skutečné poloze modelu. Objekt `Vysledek`
uchová jen změny stavů, konečnou polohu, největší chyby a poslední povel.

- **Zapouzdření.** `NavigaceSadu` spravuje stav automatu, cíle a časové pojistky. Měření přijímá přes `krok` a stav zveřejňuje metodou `get_stav()`. `OptickyTok` spravuje referenční snímek, kvalitu a integrovanou polohu. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` nesou data mezi objekty. Yaw je spojitý v radiánech, takže 179° → 181° představuje změnu o 2°.
- **Kompozice.** `UzelNavigaceSadu` obsahuje vlastní instance `OptickyTok` a `NavigaceSadu`. Výsledný odhad předá řadiči jako `Poloha`. Stejnou dvojici používá offline simulace s objektem `ModelDronu`, který vytváří měření a reaguje na povely.
- **Dědičnost.** `UzelNavigaceSadu` dědí od `rclpy.node.Node`. Přes `super().__init__()` inicializuje uzel a zděděnými metodami registruje parametry, odběry, publikování a časovač.
- **Oddělení odpovědností.** `Sad` počítá průsečíky paprsků s vegetací. `ModelDronu` simuluje pohyb a obraz kamery. Řadič tak funguje stejně při testech, v simulaci i v ROS adaptéru.

Konstrukce instancí, metody a dědičnost odpovídají tématům cvičení. [Cvičení OOP na ČVUT](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/tree/master/resources/labs)

## Spuštění testů

```sh
python -m pip install -r requirements.txt
python -m dron_launch.basic_tests
```

Krátké události a tabulka průběhu manévrů se vypisují automaticky. Pro samotný závěrečný výsledek použij `--tise`:

```sh
python -m dron_launch.basic_tests --tise
```

Soubor `dron_launch/basic_tests.py` obsahuje přesně pět funkcí s `assert`.
Ověřují centrování bez kamery, koncový manévr podle změřené polohy,
optický odhad, průlet třemi koridory a výpadek kamery. Nulový povel
se kontroluje zvlášť pro `vx`, `vy` a `omega`. Testy spouštěj bez `-O`.

Ve stejném souboru je pod testy pomocný model, který připravuje vstupy pro tyto kontroly. Model má pevné
tři koridory o délce 6 m a rozteči 3 m, rychlost do 1 m/s a snos 0,03 m/s.
Funkce `simuluj()` vrátí údaje pro kontrolu průletu, `simuluj(vypadek=True)`
zatemní obraz při bočním přesunu. Nejde o samostatnou spouštěcí aplikaci.

První koridor model začíná uprostřed, další projíždí po celé délce.
Konec třetího koridoru pozná testovací model ze známé mapy; samotný řadič
počet řad ani mapu nezná. Stavové přechody stále závisejí na optickém odhadu.

Model vegetace tvoří souvislé úsečky. Kamera vidí statickou rovinnou texturu.
Rychlostní povel se provede okamžitě s přidaným konstantním snosem.
Model nezahrnuje dynamiku motorů, setrvačnost, náklon ani poryvy větru.
Testy tedy neprokazují přesnost nebo bezpečnost skutečného letu.

Po dokončení nájezdu se další detekce konce povolí až po opětovném
zachycení vegetace LiDARem. To zabraňuje spuštění další otočky ještě
před vstupem mezi stromy.
Pokud LiDAR po nájezdu řadu nenajde do `Nastaveni.limit_faze_s`, řadič
přejde do poruchy a vrací nulový povel. Limit tedy slouží také jako
pojistka proti pokračování do volného prostoru při chybně zadané rozteči
nebo chybějící další řadě. Uplynutí limitu nikdy nepotvrzuje dosažení cíle.

## Optický tok

Kamera míří kolmo k přibližně rovnému povrchu a je umístěná v ose otáčení dronu. Horní okraj rektifikovaného snímku míří dopředu, pravý doprava. `KalibraceKamery` uchovává ohniskové vzdálenosti a hlavní bod v pixelech pro rozlišení použitého snímku. Ke každému snímku patří změřená výška nad povrchem v metrech a čas v sekundách ve stejné soustavě jako LiDAR.

`OptickyTok.aktualizuj(obraz, vyska, cas)` přijímá šedotónový snímek `uint8`. První snímek zakládá lokální soustavu s nulovou polohou a natočením. U dalších snímků Lucasova–Kanadeova metoda sleduje body v obou směrech. Kalibrace a výška převádějí souřadnice každého bodu do roviny země. RANSAC z nich odhadne společný posun a rotaci. Inverze převádí zdánlivý pohyb země na pohyb kamery. Výsledkem je `Poloha` pro metodu `NavigaceSadu.krok`. [Dokumentace optického toku v OpenCV](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html)

Odhad kontroluje počet, podíl a rozložení bodů souhlasících s modelem a měřítko transformace. Při ztrátě souvislé sekvence vrací `None`; důvod je dostupný metodou `get_chyba()`, kvalita metodou `get_kvalita()`. Uzel ROS 2 může odhad počítat na pozadí, aby byl připravený na výjezd. Během centrování chyba kamery resetuje odhad pro další manévr. Při manévru vyvolá poruchu, po které je potřeba nový řadič i odhad. Náklon kamery, nerovnosti povrchu a chyba výšky zkreslují měření. Integrovaná poloha může s časem driftovat.

## Připojení k ROS 2

Pro ROS 2 Humble na Ubuntu nainstaluj balíky `ros-humble-mavros`,
`ros-humble-mavros-msgs`, `ros-humble-cv-bridge`,
`ros-humble-message-filters`, `python3-opencv` a `python3-numpy`. Použij systémový
Python ROS 2. Hodnoty parametrů níže patří syntetické kameře, pro vlastní snímky dosaď její kalibraci.

```sh
source /opt/ros/humble/setup.bash
python3 -m dron_launch.ros_navigace --ros-args \
  -p fx:=250.0 -p fy:=255.0 -p cx:=128.0 -p cy:=96.0
```

| Téma | Zpráva | Význam |
| --- | --- | --- |
| `/kamera_dolu/image_rect` | `sensor_msgs/Image` | Rektifikovaný obraz kamery směrem k zemi |
| `/vyska_nad_zemi` | `sensor_msgs/Range` | Výška nad zemí v metrech |
| `/scan` | `sensor_msgs/LaserScan` | Planární sken s údaji o úhlovém kroku |
| `/navigace_sadu/diagnosticky_povel` | `geometry_msgs/TwistStamped` | x dopředu, y doleva, kladné yaw doleva |
| `/navigace_sadu/stav` | `std_msgs/String` | Stav automatu |

Uzel páruje obraz a výšku s rozdílem časových značek do 50 ms. Všechna měření musejí používat stejný čas jako uzel. Při přehrávání záznamu s publikovaným `/clock` použij `-p use_sim_time:=true`. LiDAR má ve výchozím nastavení osu x shodnou s osou x dronu. Pro jinou montáž nastav `natoceni_lidaru_deg`, kladně doleva. Dosah LiDARu musí přesahovat práh pro detekci konce řádku 3 m.

Výchozí spuštění poskytuje diagnostiku. Volitelný výstup pro `GUIDED` je popsán níže. `GUIDED_NOGPS` přijímá povely orientace, proto do něj tento adaptér rychlosti neposílá. Ověření proběhlo offline na Windows s náhradami ROS zpráv. Celý ROS/MAVROS proces, ArduPilot SITL a skutečný let zůstávají k ověření. [ArduPilot – Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) · [Navigace bez GPS](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html)

Nulový povel testy ověřují třemi přímými kontrolami:

```python
assert povel.vx == 0
assert povel.vy == 0
assert povel.omega == 0
```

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

## Rychlostní výstup pro GUIDED

Tok povelů je `NavigaceSadu → PositionTarget → MAVROS → MAVLink → ArduCopter`.
Výchozí `povolit_guided=false` ponechá pouze diagnostiku. Pro výstup do MAVROSu
se uzel spustí s parametrem:

```sh
python3 -m dron_launch.ros_navigace --ros-args \
  -p fx:=250.0 -p fy:=255.0 -p cx:=128.0 -p cy:=96.0 \
  -p povolit_guided:=true
```

Čísla jsou kalibrace testovací kamery; u vlastní kamery použij její kalibraci.
MAVROS musí být zvlášť spuštěný a připojený k FC nebo SITL. Pluginy `sys_status`,
`local_position` a `setpoint_raw` musí být povolené. Pro standardní namespace
adaptér používá:

| Směr | Topic | Typ |
| --- | --- | --- |
| Z FC | `/mavros/state` | `mavros_msgs/State` |
| Z FC | `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` |
| Do MAVROSu | `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` |

Při jiné jmenné oblasti použij ROS remapování těchto tří témat. Na stejný
setpoint topic nemá současně posílat povely jiný řadič.

Před řízením musí pilot zajistit vzlet do pracovní výšky a režim `GUIDED`.
Uzel sám nemění režim, neodjišťuje motory a nevzlétá. Vyžaduje `connected`,
`armed`, přesný režim `GUIDED`, stav FC přijatý nejvýše před 2,5 s a konečnou
lokální polohu se značkou ne starší než 0,5 s. Časy musejí být synchronizované;
v SITL s `/clock` používej odpovídající `use_sim_time` u všech uzlů.
Lokální polohu je vhodné streamovat alespoň 10 Hz. Toto je kontrola dostupnosti
a čerstvosti, nikoli úplná diagnostika zdraví EKF.

FC musí mít funkční odhad polohy a rychlosti, například z GPS nebo správně
nakonfigurované externí navigace. Tento projekt neposílá optickou odometrii
do EKF FC. Objekt `Poloha` z kamery zde slouží řadiči koncových manévrů;
lokální poloha z MAVROSu se kontroluje zvlášť jako podmínka provozu FC.
Samotná přítomnost kamery tedy nezaručuje použitelnost GUIDED bez GPS.

Zpráva používá `FRAME_BODY_NED=8`, `type_mask=1479` (poloha, zrychlení a
absolutní yaw ignorovány). Aktivní jsou `velocity.x/y/z` a `yaw_rate`.
`velocity.z=0` žádá nulovou svislou rychlost. Výstup se obnovuje po 0,05 s.
Na ROS straně se předávají osy FLU: x dopředu, y doleva, z nahoru a kladná
úhlová rychlost doleva. MAVROS je převádí na MAVLink FRD/NED, takže se v
Pythonu `vy` ani `omega` neobracejí podruhé. `header.frame_id` tento převod
neřídí; rozhoduje `coordinate_frame`.

Před připravením FC automat stojí. Při ztrátě podmínek po zahájení řízení
přejde do trvalé poruchy. Jestliže FC zůstává dostupný a v GUIDED, posílá
nulové rychlosti. Po přepnutí pilotem do jiného režimu, zajištění motorů
pilotem nebo ztrátě spojení setpointy neposílá. Obnovení telemetrie poruchu
neodblokuje; nové zahájení vyžaduje nový uzel. Ukončení procesu nebo úplná
ztráta spojení vyžaduje správně nastavené failsafe FC; nulový povel sám
nezaručuje držení polohy při poruše navigačního odhadu.

První ověření celé sestavy patří do ArduPilot SITL: ověřit směr všech os,
obě otočky, přijímané setpointy a reakci na ztrátu měření nebo změnu režimu.
Zde proběhlo pouze offline ověření převodu a rozhodovací logiky; nelze je
vydávat za ověřený skutečný let.

[Podporované povely ArduPilot](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) ·
[Zpracování PositionTarget v MAVROS](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/setpoint_raw.cpp) ·
[Odhad bez GPS](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html)
