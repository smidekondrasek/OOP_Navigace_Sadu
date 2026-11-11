# Navigace dronu v sadu

Semestrální projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída. Cílem je využít optický tok k odhadu lokální polohy a podle ní řídit meandrový průjezd bez GPS.

## Etapa 1 · regulace a stavový automat

- `dron_launch/test_sad.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `tests/test_navigace.py` ověřuje sekvenci manévrů, reakci na snos a ztrátu měření.

LiDAR řídí centrování a potvrzuje konec řádku. Od místa výjezdu se odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Každý krok vyhodnotí chybu x, y a yaw. Do další fáze lze přejít po potvrzení polohy a natočení v toleranci čerstvými měřeními. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru. Při ztrátě měření řadič vrací nulový požadavek a přechází do stavu poruchy.

`NavigaceSadu` zapouzdřuje stav automatu a průběh manévru. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` definují rozhraní řadiče. Vstupní yaw je spojitý v radiánech, takže například 179° → 181° představuje změnu o 2°.

## Spuštění testů

Stačí Python 3.10 nebo novější. V kořeni projektu spusť:

```sh
python -m unittest discover -s tests -v
```

## Navazující etapy

1. Optický tok z dvojic snímků z kamery mířící k zemi a převod z pixelů pomocí kalibrace kamery a změřené výšky.
2. Adaptér ROS 2 a zkouška v simulaci. ArduCopter v `GUIDED_NOGPS` přijímá cíle orientace. Pro stávající typ rychlostního povelu připadá v úvahu `GUIDED` s platnou lokální polohou z navigace bez GPS. Viz [ArduPilot – Copter Commands in Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) a [Non-GPS Navigation](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html).

První etapa se spouští pomocí testů se zadanými měřeními polohy. Skutečné přesnosti ve větru a funkce s letovou jednotkou zůstávají k ověření.
