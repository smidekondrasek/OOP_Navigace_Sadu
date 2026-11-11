# Navigace dronu v sadu

Semestrální projekt navazuje na navigační skript z bakalářské práce Ondřeje Šmída. Cílem je využít optický tok k odhadu lokální polohy a podle ní řídit meandrový průjezd bez GPS.

## Struktura projektu

- `dron_launch/test_sad.py` obsahuje třídu `NavigaceSadu`. Vstupem jsou boční vzdálenosti a lokální poloha. Výstupem je požadavek na rychlost v osách dronu.
- `tests/test_navigace.py` ověřuje sekvenci manévrů, reakci na snos a ztrátu měření.

LiDAR řídí centrování a potvrzuje konec řádku. Od místa výjezdu se odvodí cíle pro výjezd, boční přesun, otočku a nájezd. Každý krok vyhodnotí chybu x, y a yaw. Do další fáze lze přejít po potvrzení polohy a natočení v toleranci čerstvými měřeními. Čas slouží k potvrzení detekce a jako limit pro přerušení manévru. Při ztrátě měření řadič vrací nulový požadavek a přechází do stavu poruchy.

`NavigaceSadu` zapouzdřuje stav automatu a průběh manévru. Třídy `Poloha`, `BocniVzdalenosti`, `Povel` a `Nastaveni` definují rozhraní řadiče. Vstupní yaw je spojitý v radiánech, takže například 179° → 181° představuje změnu o 2°.

## Spuštění testů

Stačí Python 3.10 nebo novější. V kořeni projektu spusť:

```sh
python -m unittest discover -s tests -v
```

## Optický tok a připojení k ROS 2

Pro odhad polohy z optického toku je potřeba kamera mířící k zemi, kalibrace kamery a měření výšky nad povrchem. Aktuální testy dodávají odhad polohy přímo řadiči.

ArduCopter v `GUIDED_NOGPS` přijímá cíle orientace. Pro stávající typ rychlostního povelu připadá v úvahu `GUIDED` s platnou lokální polohou z navigace bez GPS. Integrace ROS 2, funkce s letovou jednotkou a přesnost ve větru zůstávají k ověření. Viz [ArduPilot – Copter Commands in Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) a [Non-GPS Navigation](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html).
