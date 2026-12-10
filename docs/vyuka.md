# Souvislost projektu s výukou OOP

[Zpět na přehled projektu](../README.md)

Přehled vychází z devíti souborů ve složce `resources/labs` a devíti
dostupných přednášek odkazovaných v [osnově předmětu](https://github.com/CVUT-FS-12110/Object-Oriented-Programming).
Obsah desáté přednášky o webových aplikacích je za přihlášením ČVUT
a při této kontrole nebyl dostupný. Přehled proto nepopisuje její obsah.

| Cvičení | Souvislost s projektem |
| --- | --- |
| [00 Git](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/00_git_intro_course.md) | Repozitář, historie skutečných úprav, `status`, `add`, `commit`, `log` |
| [01 Základy Pythonu](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/01_python_basics_1.ipynb) | Čísla, podmínky, cykly, výpis stavu a výpočty chyb |
| [02 Základy Pythonu](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/02_python_basics_2.ipynb) | Funkce, výchozí argumenty, seznam přechodů, n-tice cílů a slovník `_cile` |
| [03 Základy OOP](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/03_oop_basics.ipynb) | `class`, `__init__`, `self`, atributy, metody, konvence `_` pro vnitřní stav |
| [04 Dědičnost a polymorfismus](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/04_inheritance_and_polymorphism.ipynb) | `UzelNavigaceSadu(Node)` a inicializace předka přes `super()`; ROS pracuje s objektem jako s uzlem |
| [05 KOS](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/05_kos_exercise.py) | Spolupráce objektů, složení objektu z dalších objektů, výjimka při neplatném nastavení |
| [06 Spojové seznamy](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/06_linked_lists.ipynb) | Práce s objekty; vlastní spojový seznam navigace nepotřebuje |
| [07 Stromy](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/07_trees.ipynb) | Strom není pro tento řadič potřebný; cíle jsou přímo dostupné podle stavu |
| [08 Řazení](https://github.com/CVUT-FS-12110/Object-Oriented-Programming/blob/master/resources/labs/08_sorting.ipynb) | Záznam vzniká v časovém pořadí, vlastní třídicí algoritmus nemá v tomto programu účel |

Z přednášek mají přímou vazbu:

- [Software development](https://docs.google.com/presentation/d/1GbgtoUasbwxbKbCBeAK0LG2_1uu_Y7Xc9J545p8syMc/edit): testování, dokumentace a refaktoring při zachování chování.
- [Introduction to programming](https://docs.google.com/presentation/d/1JvvZC-awfW6uUZlAtMpAhQ2U8BAkj-A6SiWle6IR7i8/edit) a [Data types](https://docs.google.com/presentation/d/1tFJJUPlPjoSu4i8PURy-muBK70KVOzNyMFHb58Ie5Z4/edit): podmínky, cykly, funkce, čísla a kolekce.
- [OOP Basics 1](https://docs.google.com/presentation/d/1WMB-rcb0Ta2bZhS0l9fCEpTPyS4ugA4I1n6cx8uJa_U/edit): konstruktor a metody pro čtení vnitřních atributů. [OOP Basics 2](https://docs.google.com/presentation/d/1DY3P_WagRGoeYuipROGfslwT316EO7SDath0sJGeHjI/edit): dědičnost a rozhraní.
- [Abstract data types](https://docs.google.com/presentation/d/1pyvAeszWhdZ2M4HU8yQp2tEXN9UgqRemxOEV3NE1mSI/edit) a [Sorting](https://docs.google.com/presentation/d/1FfrAufnvsCPfCsEr9tBf8gpsOMsd9hNQpUA626dBUG8/edit): volba datové struktury podle účelu a složitost algoritmů. Program nepotřebuje implementovat všechny probírané struktury.
- [Design Pattern 1](https://docs.google.com/presentation/d/1j35kPTphEDw0zgIjwmap5T4f0GAyvIgw-QTSmjqLN2M/edit), snímky 48–55: adaptér. `UzelNavigaceSadu` převádí zprávy ROS na rozhraní řadiče a odhadu.
- [Design Pattern 2](https://docs.google.com/presentation/d/1tdeaS_fMJf0uNqxZAp1GSDvEgQIP4b3ygXPNSfU-U1Y/edit), snímky 46–54: Observer a publish/subscribe. Publikování a odběr zpráv zde poskytuje knihovna ROS 2.

Datové třídy jsou ve výuce zmíněné, typové anotace a dekorátory se
také objevují. Pro čitelnost tento projekt používá ručně napsané
konstruktory, běžné metody `get_stav()`, `get_chyba()` a `get_kvalita()`
a pojmenované řetězcové konstanty `Stav`. Není potřeba učit se pro
jeho vysvětlení `dataclass`, `__post_init__`, `Enum` ani `@property`.
`@staticmethod` u sledování bodů pouze označuje metodu, která nepotřebuje `self`;
statické metody jsou přímo ve cvičení 03.

Datové objekty se po vytvoření používají jako hodnoty: nový odhad znamená
novou instanci `Poloha`, nový povel novou instanci `Povel`. Python jejich
změnu technicky nezakazuje. Nastavení a kalibraci za běhu neměň;
kontrola parametrů probíhá při konstrukci. Výchozí nastavení se vytváří
pro každou navigaci zvlášť, aby se nesdílelo mezi instancemi.

OpenCV, NumPy, geometrie optického toku a rozhraní ROS jsou rozšíření
z tématu bakalářské práce. U obhajoby je potřeba rozumět jejich vstupům,
výstupům a použití: které body se sledují, jak výška a kalibrace převádějí
pixely na metry a proč se chybný odhad odmítne. Není nutné přepisovat
vnitřní algoritmy knihoven. V NumPy znamená `@` násobení matic,
`[:, :2]` výběr sloupců a logická maska výběr spolehlivých bodů.
Seznam výše vymezuje vazbu projektu na kurz; rozsah otázek vyučujícího
může zahrnovat i další probíranou látku.

## Použité principy a datové typy

- **Třída a objekt.** `NavigaceSadu` definuje data a metody navigace.
  `nav = NavigaceSadu()` vytvoří konkrétní objekt s vlastním stavem.
- **Inicializace a self.** `__init__` nastaví novou instanci.
  `self._stav` patří danému objektu. `self` umožňuje metodám
  pracovat s jeho daty. Každá datová třída má zde ručně napsaný
  konstruktor, například `Poloha.__init__(self, x, y, yaw, cas)`.
- **List a float.** `stavy = []` vytvoří seznam pro více položek
  přidávaných metodou `append`. `snos = 0.03` je jedno
  desetinné číslo typu `float`. Python nemá samostatný běžný typ
  nazvaný `double`. Jeho `float` používá obvykle dvojitou přesnost.
- **Porovnání.** `Stav.CENTERING` je pojmenovaný řetězec uložený jako
  atribut třídy. Stavy se porovnávají pomocí `==`. Zápis `is None`
  ověřuje chybějící hodnotu. Nulový povel se v testech ověřuje třemi
  samostatnými příkazy `assert` pro `vx`, `vy` a `omega`.
- **For a while.** `for` prochází zadanou posloupnost, například
  časové kroky vytvořené pomocí `range`. `while` opakuje tělo,
  dokud platí podmínka. Při jeho použití se musí zajistit změna
  podmínky nebo ukončení přes `break`.
- **Test a assert.** Test připraví vstup, spustí metodu a porovná
  výsledek s očekáváním. `assert` při nepravdivé podmínce vyvolá
  `AssertionError`. Testy jsou samostatné funkce s příkazem `assert`.
  Desetinné výpočty se porovnávají s tolerancí, například
  `assert abs(poloha.x - 0.06) <= 0.008`.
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

## Polymorfní výstup povelů

V `ros_navigace.py` je rodič `VystupPovelu` a potomci `DiagnostickyVystup`
a `GuidedVystup`. Potomci přes `super()` připraví publisher a přepíšou
`vytvor_zpravu(povel)`. Rodičovská `odesli()` volá tuto metodu přes `self`,
takže se použije implementace konkrétního potomka. Diagnostika vytváří
`TwistStamped`, GUIDED vytváří `PositionTarget`. Tím jsou přímo v projektu
ukázané dědičnost, přepsání metody a polymorfismus. Není použit `ABC` ani dekorátor.
