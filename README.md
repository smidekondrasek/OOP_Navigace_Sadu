# Navigace dronu v sadu

Semestrální projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída. Cílem je využít optický tok k odhadu lokální polohy a podle ní řídit meandrový průjezd bez GPS.

![Průlet třemi řadami se skutečnou a odhadnutou trajektorií](docs/prulet.png)

## Spuštění ukázky

Z kořene repozitáře spusť v terminálu následující příkazy. Nejprve se
vypočítá záznam průletu třemi řadami, potom se otevře jeho grafické přehrání.

```sh
python -m pip install -r requirements.txt
python -m dron_launch.simulace --graf
```

Okno ukazuje pásy vegetace se stromy, skutečnou a opticky odhadnutou
trajektorii, směr dronu, stav automatu a chybu odhadu v čase. Přehrání
vypočteného záznamu umožňuje ukázku bez závislosti na rychlosti zpracování
snímků. Bez přepínače `--graf` se výsledek vypíše v terminálu.

```sh
python -m dron_launch.simulace --rady 4 --rozestup 3.5 --rychlost 0.7 --snos -0.02 --graf
python -m dron_launch.simulace --vypadek --graf
python -m dron_launch.simulace --obrazek docs/prulet.png
```

| Parametr | Výchozí hodnota | Význam |
| --- | --- | --- |
| `--rady` | 3 | Počet projížděných koridorů mezi pásy vegetace, alespoň 2 |
| `--delka` | 6 | Délka pásů vegetace v metrech |
| `--rozestup` | 3 | Vzdálenost sousedních pásů v metrech |
| `--rychlost` | 1 | Maximální požadovaná rychlost v m/s |
| `--snos` | 0.03 | Konstantní porucha rychlosti ve směru y mapy v m/s |

První řadu dron začíná uprostřed. Další projíždí po celé délce střídavě
oběma směry. Simulace skončí po průletu poslední zadané řady a vrátí
nulový povel. Tuto podmínku vyhodnocuje simulátor podle známé mapy.
Samotný navigační řadič počet řad ani mapu sadu nezná.

## Změny oproti bakalářské práci

| Oblast | Původní skript | Semestrální projekt |
| --- | --- | --- |
| Průlet mezi stromy | Boční korekce podle LiDARu | Stejný princip zapouzdřený v `NavigaceSadu`, funguje bez kamery |
| Koncové manévry | Rychlostní povel po dobu 3 sekund | Regulace vůči odhadnuté poloze a úhlu |
| Poloha a natočení | Bez obrazové zpětné vazby | Optický tok, kalibrace kamery a výška nad zemí |
| Členění | ROS uzel a navigace ve společném skriptu | Samostatný řadič, odhad, ROS adaptér, simulace a vizualizace |
| Ověření | Výpis vypočtených povelů | Automatické testy a opakovaný meandr se syntetickou kamerou |

Princip centrování a pořadí manévrů vycházejí z bakalářské práce.
Nová implementace doplňuje obrazovou zpětnou vazbu a lokální cíle,
kontrolu měření, testovatelný návrh tříd a samostatnou demonstraci.
Sledování bodů Lucasovou–Kanadeovou metodou a robustní odhad transformace
provádí OpenCV. Vlastní kód zajišťuje volání algoritmů, kontrolu kvality,
metrický převod, skládání polohy a její využití v regulátoru.

## Struktura projektu

- `dron_launch/test_sad.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `dron_launch/opticky_tok.py` obsahuje třídu `OptickyTok`. Z dvojic snímků odhaduje polohu a natočení pro navigaci.
- `dron_launch/ros_navigace.py` propojuje navigaci s obrazem, výškoměrem a LiDARem v ROS 2. Převod skenu je v `lidar.py`.
- `dron_launch/simulace.py` spouští meandr bez dronu na syntetických snímcích.
- `dron_launch/vizualizace.py` přehrává záznam a ukládá graf.
- `tests/test_programu.py` obsahuje pět základních testů.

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
    Vysledek *-- Vzorek
    VizualizaceSadu --> Vysledek
    VizualizaceSadu --> Sad
```

Plná šipka s trojúhelníkem znamená dědičnost. Kosočtverec označuje
objekty spravované uvnitř jiné instance. Přerušované šipky ukazují
datové typy používané v rozhraní.

V simulaci funkce `simuluj` vytvoří `Sad`, `ModelDronu`,
`OptickyTok` a `NavigaceSadu`. Model vytvoří snímek a objekt sadu
vypočítá vzdálenosti paprsků od vegetace. Odhad vrátí `Poloha`.
Řadič vrátí `Povel`, podle kterého model změní svou polohu. Každý
krok se uloží jako `Vzorek` do objektu `Vysledek`.
`VizualizaceSadu` potom tento záznam přehraje nebo uloží do obrázku.

- **Zapouzdření.** `NavigaceSadu` spravuje stav automatu, cíle a časové pojistky. Měření přijímá přes `krok` a stav zveřejňuje přes vlastnost `stav`. `OptickyTok` spravuje referenční snímek, kvalitu a integrovanou polohu. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` nesou data mezi objekty. Yaw je spojitý v radiánech, takže 179° → 181° představuje změnu o 2°.
- **Kompozice.** `UzelNavigaceSadu` obsahuje vlastní instance `OptickyTok` a `NavigaceSadu`. Výsledný odhad předá řadiči jako `Poloha`. Stejnou dvojici používá offline simulace s objektem `ModelDronu`, který vytváří měření a reaguje na povely.
- **Dědičnost.** `UzelNavigaceSadu` dědí od `rclpy.node.Node`. Přes `super().__init__()` inicializuje uzel a zděděnými metodami registruje parametry, odběry, publikování a časovač.
- **Oddělení odpovědností.** `Sad` počítá průsečíky paprsků s vegetací. `ModelDronu` simuluje pohyb a obraz kamery. `VizualizaceSadu` zobrazuje hotový záznam. Řadič tak funguje stejně při testech, v simulaci i v ROS adaptéru.

Konstrukce instancí, metody a dědičnost odpovídají tématům cvičení. [Cvičení OOP na ČVUT](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/tree/master/resources/labs)

## Spuštění testů

V kořeni projektu spusť s Pythonem 3.10 nebo novějším:

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m dron_launch.simulace
python -m dron_launch.simulace --vypadek
```

První simulace projede tři koridory včetně dvou otoček. Druhá simulace zatemní kameru při bočním přesunu a ověří poruchu s nulovým výstupem. Obraz i pohyb jsou syntetické. Chyba odhadu ve výpisu je rozdíl proti skutečné poloze modelu v tomto scénáři.

Pět základních testů ověřuje centrování LiDARem bez kamery, výjezd podle
změřené vzdálenosti, optický odhad posunu a úhlu, průlet třemi řadami
a přerušení manévru při výpadku kamery. Mezní vstupy a další kombinace
parametrů nejsou touto zjednodušenou sadou plně pokryté.

Model vegetace tvoří souvislé úsečky, na kterých se měří průsečíky
bočních paprsků. Stromy v grafu ilustrují jejich polohu. Kamera vidí
statickou texturu roviny opakovanou na hranicích podkladového obrazu.
Model pohybu provádí rychlostní povel okamžitě s přidaným konstantním
snosem. Nezahrnuje dynamiku motorů, setrvačnost, náklon ani poryvy větru.

Po dokončení nájezdu se další detekce konce povolí až po opětovném
zachycení vegetace LiDARem. To zabraňuje spuštění další otočky ještě
před vstupem mezi stromy.

## Použité principy a datové typy

- **Třída a objekt.** `NavigaceSadu` definuje data a metody navigace.
  `nav = NavigaceSadu()` vytvoří konkrétní objekt s vlastním stavem.
- **Inicializace a self.** `__init__` nastaví novou instanci.
  `self._stav` patří danému objektu. `self` umožňuje metodám
  pracovat s jeho daty. U datových tříd s `@dataclass` se
  `__init__` vygeneruje z deklarovaných položek.
- **List a float.** `vzorky = []` vytvoří seznam pro více položek
  přidávaných metodou `append`. `snos = 0.03` je jedno
  desetinné číslo typu `float`. Python nemá samostatný běžný typ
  nazvaný `double`. Jeho `float` používá obvykle dvojitou přesnost.
- **For a while.** `for` prochází zadanou posloupnost, například
  časové kroky vytvořené pomocí `range`. `while` opakuje tělo,
  dokud platí podmínka. Při jeho použití se musí zajistit změna
  podmínky nebo ukončení přes `break`.
- **Test a assert.** Test připraví vstup, spustí metodu a porovná
  výsledek s očekáváním. `assert` při nepravdivé podmínce vyvolá
  `AssertionError`. Testy zde používají `unittest` a metody jako
  `self.assertEqual` nebo `self.assertAlmostEqual`, která umožní
  zvolit toleranci pro desetinné výpočty.
- **Princip regulace.** LiDAR centruje mezi stromy. Při koncovém
  manévru řadič od cíle odečte odhadnutou polohu a podle chyby určí
  omezenou rychlost. Časový limit při nedosažení cíle vyvolá poruchu.
- **Pixely a metry.** Převod vyžaduje kalibraci a výšku nad zemí.
  Stejný posun v pixelech odpovídá ve větší výšce větší vzdálenosti.
  Přesnost omezuje mimo jiné odchylka výšky a náklon kamery.
- **Vazba algoritmů na navigaci.** Metoda `_rid_manevr` počítá povel
  podle chyby polohy. `OptickyTok` kontroluje kvalitu sledovaných bodů
  a převádí výsledek OpenCV na odhad pohybu. Test výpadku kamery
  ověřuje reakci řadiče při ztrátě tohoto odhadu.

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
