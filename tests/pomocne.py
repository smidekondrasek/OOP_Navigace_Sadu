# Pomocná data pro pět testů; nepřipojuje se ke skutečnému dronu.
# Model vytváří syntetické snímky země a boční vzdálenosti LiDARu.
# Řadič dostává optický odhad, skutečná poloha slouží jen k hodnocení.
# Pevný scénář ověřuje dva přesuny mezi třemi řadami a výpadek kamery.

import math

import cv2
import numpy as np

from dron_launch.opticky_tok import KalibraceKamery, OptickyTok
from dron_launch.navigace import (
    BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Povel, Stav,
)


class Sad:
    # Koridory mezi rovnoběžnými pásy vegetace s konečnou délkou.

    def __init__(self):
        hranice = []
        for i in range(4):
            hranice.append((0.5 - i) * 3.0)
        self.hranice = tuple(hranice)

    def lidar(self, poloha):
        def paprsek(uhel):
            dx, dy = math.cos(uhel), math.sin(uhel)
            if abs(dy) < 1e-8:
                return math.inf
            vzdalenosti = []
            for y in self.hranice:
                t = (y - poloha.y) / dy
                if t > 0 and abs(poloha.x + t * dx) <= 3.0:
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


class Vysledek:
    # Pouze údaje kontrolované příkazy assert, bez záznamu pro graf.

    def __init__(self, prechody, posledni_povel, duvod_poruchy,
                 chyba_polohy_m, chyba_yaw_deg, konec, dokonceno):
        self.prechody = prechody
        self.posledni_povel = posledni_povel
        self.duvod_poruchy = duvod_poruchy
        self.chyba_polohy_m = chyba_polohy_m
        self.chyba_yaw_deg = chyba_yaw_deg
        self.konec = konec
        self.dokonceno = dokonceno


def simuluj(vypadek=False):
    # Pevný testovací sad: tři koridory, délka 6 m, rozteč 3 m.
    sad = Sad()
    dron = ModelDronu()
    nav = NavigaceSadu(Nastaveni(vmax=1.0, limit_faze_s=36.0))
    odhad = OptickyTok(dron.kalibrace)
    prechody = [(nav.get_stav(), dron.poloha(0.0))]
    max_poloha = max_yaw = 0.0
    dokoncene_presuny = 0
    dokonceno = False
    # Nejvýše 243 s; dosažení limitu znamená neúspěch testu.
    for krok in range(2430):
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
        if nav.get_stav() != prechody[-1][0]:
            prechody.append((nav.get_stav(), skutecna))
            if nav.get_stav() == Stav.CENTERING:
                dokoncene_presuny += 1
            if nav.get_stav() == Stav.PORUCHA:
                break
        smer = (-1) ** dokoncene_presuny
        if (nav.get_stav() == Stav.CENTERING and dokoncene_presuny == 2
                and smer * skutecna.x >= 3.0):
            dokonceno = True
            povel = Povel()
            break
        dron.posun(povel, 0.1)
    duvod = nav.get_duvod_poruchy()
    if not dokonceno and duvod is None:
        duvod = "Simulace nedokončila průlet v časovém limitu."
    return Vysledek(
        prechody, povel, duvod, max_poloha, max_yaw, skutecna, dokonceno,
    )

