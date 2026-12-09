# Offline ukázka navigace se syntetickými snímky a bočním snosem.
#
# Model pohybu provádí povely řadiče v diskrétních krocích. Poloha
# modelu určuje obraz statické země. Řadič dostává pouze optický odhad
# a syntetické boční vzdálenosti. Při výpadku obrazu se měření přeruší.
# Funkce simuluj vytváří spolupracující objekty a výsledky ukládá do
# objektů Vzorek a Vysledek, které následně čte vizualizace.
#

import argparse
import math

import cv2
import numpy as np

from .opticky_tok import KalibraceKamery, OptickyTok
from .test_sad import BocniVzdalenosti, NavigaceSadu, Poloha, Povel, Stav
from .test_sad import Nastaveni


class ParametrySimulace:
    def __init__(self, pocet_rad=3, delka_rady=6.0, rozestup=3.0, rychlost=1.0, snos=0.03):
        self.pocet_rad = pocet_rad
        self.delka_rady = delka_rady
        self.rozestup = rozestup
        self.rychlost = rychlost
        self.snos = snos
        if type(self.pocet_rad) is not int or self.pocet_rad < 2:
            raise ValueError("Počet projížděných řad musí být celé číslo alespoň 2.")
        for hodnota in (self.delka_rady, self.rozestup, self.rychlost):
            if not math.isfinite(hodnota) or hodnota <= 0:
                raise ValueError("Rozměry a rychlost musejí být konečné a kladné.")
        if not math.isfinite(self.snos):
            raise ValueError("Snos musí být konečný.")


class Sad:
    # Koridory mezi rovnoběžnými pásy vegetace s konečnou délkou.

    def __init__(self, parametry):
        self.parametry = parametry
        hranice = []
        for i in range(parametry.pocet_rad + 1):
            hranice.append((0.5 - i) * parametry.rozestup)
        self.hranice = tuple(hranice)

    def lidar(self, poloha):
        def paprsek(uhel):
            dx, dy = math.cos(uhel), math.sin(uhel)
            if abs(dy) < 1e-8:
                return math.inf
            vzdalenosti = []
            for y in self.hranice:
                t = (y - poloha.y) / dy
                if t > 0 and abs(poloha.x + t * dx) <= self.parametry.delka_rady / 2:
                    vzdalenosti.append(t)
            return min(vzdalenosti, default=math.inf)

        return BocniVzdalenosti(
            paprsek(poloha.yaw + math.pi / 2),
            paprsek(poloha.yaw - math.pi / 2), poloha.cas,
        )


class ModelDronu:
    vyska = 2.0

    def __init__(self, snos=0.03):
        self.kalibrace = KalibraceKamery(250.0, 255.0, 128.0, 96.0)
        self._x = self._y = self._yaw = 0.0
        self._snos = snos
        rng = np.random.default_rng(22)
        textura = rng.integers(0, 256, (1400, 1400), dtype=np.uint8)
        self._zeme = cv2.GaussianBlur(textura, (5, 5), 0.9)
        u, v = np.meshgrid(np.arange(256, dtype=np.float32),
                           np.arange(192, dtype=np.float32))
        k = self.kalibrace
        self._dopredu = -(v - k.cy) * self.vyska / k.fy
        self._doleva = -(u - k.cx) * self.vyska / k.fx

    def poloha(self, cas):
        return Poloha(self._x, self._y, self._yaw, cas)

    def posun(self, povel, dt):  # Model provede povel po časový krok dt.
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        self._x += dt * (c * povel.vx - s * povel.vy)
        self._y += dt * (s * povel.vx + c * povel.vy + self._snos)
        self._yaw += dt * povel.omega

    def snimek(self):  # Vytvoří obraz země pro současnou polohu.
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        u = 700 - 115 * (self._y + s * self._dopredu + c * self._doleva)
        v = 1070 - 115 * (self._x + c * self._dopredu - s * self._doleva)
        return cv2.remap(self._zeme, u, v, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)


class Vzorek:
    def __init__(self, skutecna, odhad, stav):
        self.skutecna = skutecna
        self.odhad = odhad
        self.stav = stav


class Vysledek:
    def __init__(
        self, prechody, posledni_povel, duvod_poruchy,
        chyba_polohy_m, chyba_yaw_deg, vzorky, dokonceno,
    ):
        self.prechody = prechody
        self.posledni_povel = posledni_povel
        self.duvod_poruchy = duvod_poruchy
        self.chyba_polohy_m = chyba_polohy_m
        self.chyba_yaw_deg = chyba_yaw_deg
        self.vzorky = vzorky
        self.dokonceno = dokonceno


def simuluj(vypadek=False, parametry=None):
    if parametry is None:
        parametry = ParametrySimulace()
    sad = Sad(parametry)
    dron = ModelDronu(parametry.snos)
    nav = NavigaceSadu(Nastaveni(
        presun_m=parametry.rozestup, odstup_steny_m=parametry.rozestup / 2,
        sirka_konce_m=parametry.rozestup, vmax=parametry.rychlost,
        limit_faze_s=30.0 + 2 * max(3.0, parametry.rozestup) / parametry.rychlost,
    ))
    odhad = OptickyTok(dron.kalibrace)
    prechody = [(nav.get_stav(), dron.poloha(0.0))]
    max_poloha = max_yaw = 0.0
    vzorky = []
    dokoncene_presuny = 0
    dokonceno = False
    # Limit umožňuje i pomalejší zadaný let a ustálení po každém přesunu.
    limit_s = parametry.pocet_rad * (60 + (parametry.delka_rady + 15 + parametry.rozestup) / parametry.rychlost)
    for krok in range(math.ceil(limit_s * 10)):
        cas = krok / 10
        skutecna = dron.poloha(cas)
        obraz = dron.snimek()
        if vypadek and nav.get_stav() == Stav.SHIFT_SIDE:
            obraz.fill(0)
        poloha = odhad.aktualizuj(obraz, dron.vyska, cas)
        if poloha is not None:
            max_poloha = max(max_poloha, math.hypot(poloha.x - skutecna.x, poloha.y - skutecna.y))
            max_yaw = max(max_yaw, abs(math.degrees(poloha.yaw - skutecna.yaw)))
        povel = nav.krok(cas, sad.lidar(skutecna), poloha)
        vzorky.append(Vzorek(skutecna, poloha, nav.get_stav()))
        if nav.get_stav() != prechody[-1][0]:
            prechody.append((nav.get_stav(), skutecna))
            if nav.get_stav() == Stav.CENTERING:
                dokoncene_presuny += 1
            if nav.get_stav() == Stav.PORUCHA:
                break
        smer = (-1) ** dokoncene_presuny
        if (nav.get_stav() == Stav.CENTERING and dokoncene_presuny == parametry.pocet_rad - 1
                and smer * skutecna.x >= parametry.delka_rady / 2):
            dokonceno = True
            povel = Povel()
            break
        dron.posun(povel, 0.1)
    duvod = nav.get_duvod_poruchy()
    if not dokonceno and duvod is None:
        duvod = "Simulace nedokončila průlet v časovém limitu."
    return Vysledek(
        tuple(prechody), povel, duvod, max_poloha, max_yaw, tuple(vzorky), dokonceno,
    )


def main():
    parser = argparse.ArgumentParser(description="Offline simulace navigace dronu v sadu.")
    parser.add_argument("--vypadek", action="store_true", help="Zatemní kameru při bočním přesunu.")
    parser.add_argument("--rady", type=int, default=3, help="Počet projížděných řad (výchozí 3).")
    parser.add_argument("--delka", type=float, default=6.0, help="Délka řad v metrech.")
    parser.add_argument("--rozestup", type=float, default=3.0, help="Rozestup řad v metrech.")
    parser.add_argument("--rychlost", type=float, default=1.0, help="Maximální rychlost v m/s.")
    parser.add_argument("--snos", type=float, default=0.03, help="Boční snos ve směru y mapy v m/s.")
    parser.add_argument("--graf", action="store_true", help="Přehraje záznam v grafickém okně.")
    parser.add_argument("--obrazek", help="Uloží výsledný graf do PNG.")
    args = parser.parse_args()
    try:
        parametry = ParametrySimulace(args.rady, args.delka, args.rozestup, args.rychlost, args.snos)
    except ValueError as chyba:
        parser.error(str(chyba))
    vysledek = simuluj(args.vypadek, parametry)
    for stav, poloha in vysledek.prechody:
        print(f"{poloha.cas:5.1f} s  {stav:14} "
              f"x={poloha.x:5.2f} m  y={poloha.y:5.2f} m  yaw={math.degrees(poloha.yaw):6.1f}°")
    print(f"Největší chyba odhadu: {vysledek.chyba_polohy_m:.3f} m, "
          f"{vysledek.chyba_yaw_deg:.2f}°")
    if vysledek.duvod_poruchy:
        print(vysledek.duvod_poruchy)
    if args.graf or args.obrazek:
        from .vizualizace import VizualizaceSadu
        graf = VizualizaceSadu(sad=Sad(parametry), vysledek=vysledek)
        if args.obrazek:
            graf.uloz(args.obrazek)
        if args.graf:
            graf.prehraj()
    if args.vypadek:
        return int(vysledek.prechody[-1][0] != Stav.PORUCHA)
    return int(not vysledek.dokonceno)


if __name__ == "__main__":
    raise SystemExit(main())
