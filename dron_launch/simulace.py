"""Offline ukázka navigace se syntetickými snímky a bočním snosem.

Model pohybu provádí povely řadiče v diskrétních krocích. Poloha
modelu určuje obraz statické země. Řadič dostává pouze optický odhad
a syntetické boční vzdálenosti. Při výpadku obrazu se měření přeruší.
"""

import argparse
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .opticky_tok import KalibraceKamery, OptickyTok
from .test_sad import BocniVzdalenosti, NavigaceSadu, Poloha, Povel, Stav


class ModelDronu:
    vyska = 2.0
    kalibrace = KalibraceKamery(250.0, 255.0, 128.0, 96.0)

    def __init__(self):
        self._x = self._y = self._yaw = 0.0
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

    def posun(self, povel, dt):
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        self._x += dt * (c * povel.vx - s * povel.vy)
        self._y += dt * (s * povel.vx + c * povel.vy + 0.03)
        self._yaw += dt * povel.omega

    def snimek(self):
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        u = 700 - 115 * (self._y + s * self._dopredu + c * self._doleva)
        v = 1070 - 115 * (self._x + c * self._dopredu - s * self._doleva)
        return cv2.remap(self._zeme, u, v, interpolation=cv2.INTER_LINEAR)

    def lidar(self, cas):
        # Na začátku sledujeme řádek. Za jeho koncem jsou obě strany volné.
        if self._x < 0.6:
            return BocniVzdalenosti(1.5 - self._y, 1.5 + self._y, cas)
        return BocniVzdalenosti(math.inf, math.inf, cas)


@dataclass(frozen=True)
class Vysledek:
    prechody: tuple[tuple[Stav, Poloha], ...]
    posledni_povel: Povel
    duvod_poruchy: str | None
    chyba_polohy_m: float
    chyba_yaw_deg: float


def simuluj(vypadek: bool = False) -> Vysledek:
    dron = ModelDronu()
    nav = NavigaceSadu()
    odhad = OptickyTok(dron.kalibrace)
    prechody = [(nav.stav, dron.poloha(0.0))]
    max_poloha = max_yaw = 0.0
    for krok in range(451):
        cas = krok / 10
        skutecna = dron.poloha(cas)
        obraz = dron.snimek()
        if vypadek and nav.stav is Stav.SHIFT_SIDE:
            obraz.fill(0)
        poloha = odhad.aktualizuj(obraz, dron.vyska, cas)
        if poloha is not None:
            max_poloha = max(max_poloha, math.hypot(poloha.x - skutecna.x, poloha.y - skutecna.y))
            max_yaw = max(max_yaw, abs(math.degrees(poloha.yaw - skutecna.yaw)))
        povel = nav.krok(cas, dron.lidar(cas), poloha)
        if nav.stav is not prechody[-1][0]:
            prechody.append((nav.stav, skutecna))
            if nav.stav in (Stav.CENTERING, Stav.PORUCHA):
                break
        dron.posun(povel, 0.1)
    return Vysledek(
        tuple(prechody), povel, odhad.chyba or nav.duvod_poruchy, max_poloha, max_yaw,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vypadek", action="store_true", help="Zatemní kameru při bočním přesunu.")
    args = parser.parse_args()
    vysledek = simuluj(args.vypadek)
    for stav, poloha in vysledek.prechody:
        print(f"{poloha.cas:5.1f} s  {stav.name:14} "
              f"x={poloha.x:5.2f} m  y={poloha.y:5.2f} m  yaw={math.degrees(poloha.yaw):6.1f}°")
    print(f"Největší chyba odhadu: {vysledek.chyba_polohy_m:.3f} m, "
          f"{vysledek.chyba_yaw_deg:.2f}°")
    if vysledek.duvod_poruchy:
        print(vysledek.duvod_poruchy)
    ocekavany_stav = Stav.PORUCHA if args.vypadek else Stav.CENTERING
    return int(len(vysledek.prechody) <= 1 or vysledek.prechody[-1][0] is not ocekavany_stav)


if __name__ == "__main__":
    raise SystemExit(main())
