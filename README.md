# Navigace dronu v sadu

Semestrální projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída. Cílem je využít optický tok k odhadu lokální polohy a podle ní řídit meandrový průjezd bez GPS.

## Struktura projektu

- `dron_launch/test_sad.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `dron_launch/opticky_tok.py` obsahuje třídu `OptickyTok`. Z dvojic snímků odhaduje polohu a natočení pro navigaci.
- `dron_launch/ros_navigace.py` propojuje navigaci s obrazem, výškoměrem a LiDARem v ROS 2. Převod skenu je v `lidar.py`.
- `dron_launch/simulace.py` spouští meandr bez dronu na syntetických snímcích.
- `tests/` ověřuje regulaci, optický odhad, převod skenu a celý průjezd.

LiDAR řídí centrování mezi stromy a potvrzuje konec řádku. Ve stavu `CENTERING` řadič používá pouze boční vzdálenosti z LiDARu. Po potvrzení konce řádku čeká s nulovým povelem na čerstvou polohu z kamery. Od místa výjezdu odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Při těchto manévrech vyhodnocuje chybu x, y a yaw z optického toku. Do další fáze lze přejít po potvrzení cíle čerstvými měřeními. Po nájezdu se vrací k centrování LiDARem. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru.

Výpadek kamery při centrování umožňuje pokračovat podle LiDARu. Před výjezdem je nutná platná optická zpětná vazba. Ztráta polohy během manévru nebo výpadek LiDARu po zahájení navigace vede k nulovému povelu a poruše.

## Návrh tříd

- **Zapouzdření.** `NavigaceSadu` spravuje stav automatu, cíle a časové pojistky. Měření přijímá přes `krok` a stav zveřejňuje přes vlastnost `stav`. `OptickyTok` spravuje referenční snímek, kvalitu a integrovanou polohu. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` nesou data mezi objekty. Yaw je spojitý v radiánech, takže 179° → 181° představuje změnu o 2°.
- **Kompozice.** `UzelNavigaceSadu` obsahuje vlastní instance `OptickyTok` a `NavigaceSadu`. Výsledný odhad předá řadiči jako `Poloha`. Stejnou dvojici používá offline simulace s objektem `ModelDronu`, který vytváří měření a reaguje na povely.
- **Dědičnost.** `UzelNavigaceSadu` dědí od `rclpy.node.Node`. Přes `super().__init__()` inicializuje uzel a zděděnými metodami registruje parametry, odběry, publikování a časovač.

Konstrukce instancí, metody a dědičnost odpovídají tématům cvičení. [Cvičení OOP na ČVUT](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/tree/master/resources/labs)

## Spuštění testů

V kořeni projektu spusť s Pythonem 3.10 nebo novějším:

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m dron_launch.simulace
python -m dron_launch.simulace --vypadek
```

První simulace vypíše přechody mezi všemi stavy včetně návratu k centrování. Model má konstantní boční snos 0,03 m/s. Druhá simulace zatemní kameru po výjezdu a ověří poruchu s nulovým výstupem. Obraz i pohyb jsou syntetické. Chyba odhadu ve výpisu je rozdíl proti skutečné poloze modelu v tomto scénáři.

## Optický tok

Kamera míří kolmo k přibližně rovnému povrchu a je umístěná v ose otáčení dronu. Horní okraj rektifikovaného snímku míří dopředu, pravý doprava. `KalibraceKamery` uchovává ohniskové vzdálenosti a hlavní bod v pixelech pro rozlišení použitého snímku. Ke každému snímku patří změřená výška nad povrchem v metrech a čas v sekundách ve stejné soustavě jako LiDAR.

`OptickyTok.aktualizuj(obraz, vyska, cas)` přijímá šedotónový snímek `uint8`. První snímek zakládá lokální soustavu s nulovou polohou a natočením. U dalších snímků Lucasova–Kanadeova metoda sleduje body v obou směrech. Kalibrace a výška převádějí souřadnice každého bodu do roviny země. RANSAC z nich odhadne společný posun a rotaci. Inverze převádí zdánlivý pohyb země na pohyb kamery. Výsledkem je `Poloha` pro metodu `NavigaceSadu.krok`. [Dokumentace optického toku v OpenCV](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html)

Odhad kontroluje počet, podíl a rozložení bodů souhlasících s modelem a měřítko transformace. Při ztrátě souvislé sekvence vrací `None` a uloží důvod do `chyba`. Uzel ROS 2 může odhad počítat na pozadí, aby byl připravený na výjezd. Během centrování chyba kamery resetuje odhad pro další manévr. Při manévru vyvolá poruchu, po které je potřeba nový řadič i odhad. Náklon kamery, nerovnosti povrchu a chyba výšky zkreslují měření. Integrovaná poloha může s časem driftovat.

## Připojení k ROS 2

Pro ROS 2 Humble na Ubuntu nainstaluj balíky `ros-humble-cv-bridge`,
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

Výstup uzlu je určený pro diagnostiku a simulaci. ArduCopter přijímá v `GUIDED_NOGPS` cíle orientace. Pro rychlostní povely by byla potřeba samostatná integrace s `GUIDED` a platnou lokální navigací. Ověření proběhlo offline na Windows. Spuštění samotného ROS 2 uzlu, letový kontrolér a přesnost v reálném sadu zůstávají k ověření. [ArduPilot – Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) · [Navigace bez GPS](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html)
