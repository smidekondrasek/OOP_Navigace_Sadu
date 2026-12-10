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
| Ověření | Výpis vypočtených povelů | Čtyři testy řadiče s připravenými polohami a vzdálenostmi |

Princip centrování a pořadí manévrů vycházejí z bakalářské práce.
Nová implementace doplňuje obrazovou zpětnou vazbu a lokální cíle,
kontrolu měření, testovatelný návrh tříd a čtyři testy s příkazy `assert`.
Sledování bodů Lucasovou–Kanadeovou metodou a robustní odhad transformace
provádí OpenCV. Vlastní kód zajišťuje volání algoritmů, kontrolu kvality,
metrický převod, skládání polohy a její využití v regulátoru.

## Struktura projektu

- `dron_launch/navigace.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `dron_launch/opticky_tok.py` obsahuje třídu `OptickyTok`. Z dvojic snímků odhaduje polohu a natočení pro navigaci.
- `dron_launch/ros_navigace.py` propojuje navigaci s obrazem, výškoměrem a LiDARem v ROS 2. Převod skenu je v `lidar.py`.
- `dron_launch/basic_tests.py` obsahuje čtyři testy s `assert` a přímo připravenými vstupy.

LiDAR řídí centrování mezi stromy a potvrzuje konec řádku. Ve stavu `CENTERING` řadič používá pouze boční vzdálenosti z LiDARu. Po potvrzení konce řádku čeká s nulovým povelem na čerstvou polohu z kamery. Od místa výjezdu odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Při těchto manévrech vyhodnocuje chybu x, y a yaw z optického toku. Do další fáze lze přejít po potvrzení cíle čerstvými měřeními. Po nájezdu se vrací k centrování LiDARem. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru.

Výpadek kamery při centrování umožňuje pokračovat podle LiDARu. Před výjezdem je nutná platná optická zpětná vazba. Ztráta polohy během manévru nebo výpadek LiDARu po zahájení navigace vede k nulovému povelu a poruše.

## Návrh tříd

```mermaid
classDiagram
    Node <|-- UzelNavigaceSadu
    VystupPovelu <|-- DiagnostickyVystup
    VystupPovelu <|-- GuidedVystup
    UzelNavigaceSadu *-- DiagnostickyVystup
    UzelNavigaceSadu *-- GuidedVystup
    UzelNavigaceSadu *-- NavigaceSadu
    UzelNavigaceSadu *-- OptickyTok
    OptickyTok *-- KalibraceKamery
    OptickyTok ..> Poloha
    NavigaceSadu ..> Poloha
    NavigaceSadu ..> BocniVzdalenosti
    NavigaceSadu ..> Povel
```

Plná šipka s trojúhelníkem znamená dědičnost. Kosočtverec označuje
objekty spravované uvnitř jiné instance. Přerušované šipky ukazují
datové typy používané v rozhraní.

Testy vytvoří `NavigaceSadu` a předají jí připravené objekty
`BocniVzdalenosti` a `Poloha`. Kontrolují vrácený `Povel` a stav přes `assert`.
Nejde o snímky kamery ani o simulaci pohybu dronu.

- **Zapouzdření.** `NavigaceSadu` spravuje stav automatu, cíle a časové pojistky. Měření přijímá přes `krok` a stav zveřejňuje metodou `get_stav()`. `OptickyTok` spravuje referenční snímek, kvalitu a integrovanou polohu. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` nesou data mezi objekty. Yaw je spojitý v radiánech, takže 179° → 181° představuje změnu o 2°.
- **Kompozice.** `UzelNavigaceSadu` obsahuje vlastní instance `OptickyTok` a `NavigaceSadu`. Výsledný odhad předá řadiči jako `Poloha`.
- **Dědičnost.** `UzelNavigaceSadu` dědí od `rclpy.node.Node`. Přes `super().__init__()` inicializuje uzel a zděděnými metodami registruje parametry, odběry, publikování a časovač.
- **Oddělení odpovědností.** Řadič počítá povely, odhad zpracovává obraz a ROS adaptér převádí zprávy. Testy se obejdou bez ROS i bez modelu letu.
- **Polymorfismus.** `VystupPovelu.odesli()` zavolá `self.vytvor_zpravu(povel)`. `DiagnostickyVystup` tuto metodu přepisuje pro `TwistStamped`, `GuidedVystup` pro `PositionTarget`. Výběr implementace závisí na konkrétním objektu. Rodič společně zajišťuje časovou značku, rámec a publikování; pokus použít základní třídu bez implementace zprávy skončí `NotImplementedError`. Nejde o zapnutí podpory jiného letového režimu: kontrola GUIDED zůstává stejná.

Konstrukce instancí, metody a dědičnost odpovídají tématům cvičení. [Cvičení OOP na ČVUT](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/tree/master/resources/labs)

## Spuštění testů

```sh
python -m pip install -r requirements.txt
python -m dron_launch.basic_tests
```

Soubor `dron_launch/basic_tests.py` obsahuje čtyři samostatné funkce s `assert`:
centrování podle LiDARu, výjezd podle polohy, pořadí koncových manévrů a výpadek
odhadu během manévru. Test výjezdu potvrzuje, že ani po třech sekundách se dvěma
ujetými metry není třímetrový výjezd dokončený. Nulový povel se kontroluje zvlášť
pro `vx`, `vy` a `omega`. Testy spouštěj bez `-O`.

Testy nepoužívají model letu ani obrazová data. Neověřují přesnost optického
toku, souvislý průlet, vítr ani skutečný pohyb dronu. Pro ověření kamery je
potřeba její kalibrace, odpovídající snímky a vhodně stanovené tolerance.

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

## Výstup testů a diagnostika ROS

Testy po úspěchu vypíšou `Všechny 4 testy prošly.` Při chybě `assert` se běh
zastaví s `AssertionError`. Model letu a volby `--tise`, `--podrobne` ani
simulovaná tabulka již nejsou součástí testů.

ROS uzel má nadále svou vlastní diagnostiku stavů a požadovaných rychlostí.
Parametr `podrobny_vypis:=true` rozšíří údaje o LiDAR a odhad polohy.
`Povel předán MAVROSu` znamená publikování, nikoli potvrzení vykonání ve FC.
Publikování se obnovuje po 0,05 s; textový výpis je méně častý.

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
