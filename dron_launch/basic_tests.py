# Pět testů s assert a model vstupů; výchozí český výpis vypne --tise.
# Model vytváří syntetické snímky země a boční vzdálenosti LiDARu.
# Řadič dostává optický odhad, skutečná poloha slouží jen k hodnocení.
# Pevný scénář ověřuje dva přesuny mezi třemi řadami a výpadek kamery.

import math
import sys

import cv2
import numpy as np

from .opticky_tok import KalibraceKamery, OptickyTok
from .navigace import (
    BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Povel, Stav,
)


# Testy: vstupy, volání a kontrola výsledků pomocí assert.

def test_centrovani_podle_lidaru_bez_kamery():
    nav = NavigaceSadu()
    povel = nav.krok(0.0, BocniVzdalenosti(1.8, 1.2, 0.0), None)
    assert povel.vx > 0.0
    assert povel.vy > 0.0

    # Při chybějících stromech sleduje vzdálenost od zbývající stěny.
    povel = nav.krok(0.1, BocniVzdalenosti(math.inf, 1.8, 0.1), None)
    assert povel.vy < 0.0
    povel = nav.krok(0.2, BocniVzdalenosti(1.8, math.inf, 0.2), None)
    assert povel.vy > 0.0
    assert nav.get_stav() == Stav.CENTERING


def test_manevr_podle_polohy_a_chybejici_radek():
    nav = NavigaceSadu(Nastaveni(potvrzeni_konce_s=0.25, potvrzeni_cile_s=0.25))
    for cas in (0.0, 0.125, 0.25, 0.375):
        povel = nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None)
    assert povel.vx == 0
    assert povel.vy == 0
    assert povel.omega == 0
    assert nav.get_stav() == Stav.CENTERING

    # Kamera je připravená, lze založit cíl výjezdu.
    cas = 0.5
    nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(0, 0, 0, cas))
    assert nav.get_stav() == Stav.EXIT_FORWARD

    # Ani po čtyřech sekundách se dvěma ujetými metry výjezd neskončí.
    for _ in range(32):
        cas += 0.125
        povel = nav.krok(
            cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(2, 0, 0, cas),
        )
    assert nav.get_stav() == Stav.EXIT_FORWARD
    assert povel.vx > 0.0

    for _ in range(3):
        cas += 0.125
        nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(3, 0, 0, cas))
    assert nav.get_stav() == Stav.SHIFT_SIDE

    # Změřený boční přesun, půlotáčka a nájezd dokončí celý manévr.
    for x, y, yaw in ((3, -3, 0), (3, -3, math.pi), (0, -3, math.pi)):
        for _ in range(3):
            cas += 0.125
            nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(x, y, yaw, cas))
    assert nav.get_stav() == Stav.CENTERING

    # Pokud se za nájezdem neobjeví stromy, nesmí pokračovat neomezeně.
    for _ in range(119):
        cas += 0.125
        povel = nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None)
    assert nav.get_stav() == Stav.CENTERING
    assert povel.vx > 0.0
    for _ in range(2):
        cas += 0.125
        povel = nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None)
    assert nav.get_stav() == Stav.PORUCHA
    assert povel.vx == 0
    assert povel.vy == 0
    assert povel.omega == 0
    assert 'řádek' in nav.get_duvod_poruchy()


def test_opticky_odhad_posunu_a_natoceni():
    dron = ModelDronu(snos=0.0)
    odhad = OptickyTok(dron.kalibrace)
    assert odhad.aktualizuj(dron.snimek(), dron.vyska, 0.0) is None

    dron.posun(Povel(vx=0.6, vy=-0.3), 0.1)
    poloha = odhad.aktualizuj(dron.snimek(), dron.vyska, 0.1)
    assert poloha is not None, odhad.get_chyba()
    assert abs(poloha.x - 0.06) <= 0.008
    assert abs(poloha.y + 0.03) <= 0.008
    kvalita = odhad.get_kvalita()
    assert kvalita.souhlasne_body >= 12
    assert kvalita.rmse_px <= 2.0

    dron.posun(Povel(omega=0.4), 0.1)
    poloha = odhad.aktualizuj(dron.snimek(), dron.vyska, 0.2)
    assert poloha is not None, odhad.get_chyba()
    assert abs(poloha.yaw - 0.04) <= math.radians(0.5)


def test_prulet_tremi_radami(vypis=False, podrobne=False):
    vysledek = simuluj(vypis=vypis, podrobne=podrobne)
    stavy = []
    for stav, poloha in vysledek.prechody:
        stavy.append(stav)
    manevr = [
        Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180,
        Stav.ENTER_FORWARD, Stav.CENTERING,
    ]
    assert stavy == [Stav.CENTERING] + manevr * 2
    assert vysledek.dokonceno, vysledek.duvod_poruchy
    assert vysledek.duvod_poruchy is None

    # Druhý výjezd nastane po průletu celé prostřední řady.
    assert vysledek.prechody[6][1].x < -3.0
    konec = vysledek.konec
    assert konec.x >= 3.0
    assert abs(konec.y + 6.0) <= 0.25
    assert vysledek.chyba_polohy_m < 0.4
    assert vysledek.chyba_yaw_deg < 3.0
    assert vysledek.posledni_povel.vx == 0
    assert vysledek.posledni_povel.vy == 0
    assert vysledek.posledni_povel.omega == 0
    if vypis:
        print("Test průletu třemi řadami: PROŠEL.")


def test_vypadek_kamery_pri_manevru(vypis=False, podrobne=False):
    vysledek = simuluj(vypadek=True, vypis=vypis, podrobne=podrobne)
    assert vysledek.prechody[-2][0] == Stav.SHIFT_SIDE
    assert vysledek.prechody[-1][0] == Stav.PORUCHA
    assert not vysledek.dokonceno
    assert vysledek.posledni_povel.vx == 0
    assert vysledek.posledni_povel.vy == 0
    assert vysledek.posledni_povel.omega == 0
    assert 'polohy' in vysledek.duvod_poruchy
    if vypis:
        print("Test výpadku kamery: PROŠEL (očekávaná porucha a nulový povel).")


# Pomocný model: vytváří snímky a provádí povely pouze pro testy.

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


def simuluj(vypadek=False, vypis=False, podrobne=False):
    # Pevný testovací sad: tři koridory, délka 6 m, rozteč 3 m.
    sad = Sad()
    dron = ModelDronu()
    nav = NavigaceSadu(Nastaveni(vmax=1.0, limit_faze_s=36.0))
    odhad = OptickyTok(dron.kalibrace)
    prechody = [(nav.get_stav(), dron.poloha(0.0))]
    max_poloha = max_yaw = 0.0
    dokoncene_presuny = 0
    dokonceno = False
    posledni_popis = None
    if vypis:
        print("\nTEST: výpadek kamery během manévru" if vypadek else "\nTEST: průlet třemi řadami")
        print("MODEL: syntetické vstupy, povely se do ROS ani FC neposílají.")
        print("Rychlosti v tabulce jsou POŽADOVANÉ: +vx vpřed, +vy vlevo, +ω otáčení vlevo.")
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
        lidar = sad.lidar(skutecna)
        povel = nav.krok(cas, lidar, poloha)
        # Offline výpis ukazuje požadavek řadiče, žádná zpráva se do ROS neposílá.
        popis = nav.get_popis_stavu()
        if vypis:
            if popis != posledni_popis:
                print(f"\n{cas:5.1f} s: {popis}")
                if nav.probiha_manevr() and not podrobne:
                    print(nav.get_popis_cile())
                    print(nav.HLAVICKA_PRUBEHU)
                    print("-" * len(nav.HLAVICKA_PRUBEHU))
            if krok % 10 == 0 or popis != posledni_popis:
                if podrobne:
                    print(nav.get_popis_kroku(cas, lidar, poloha, povel))
                else:
                    radek = nav.get_radek_prubehu(cas, poloha, povel)
                    if radek is not None:
                        print(radek)
        posledni_popis = popis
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
            if vypis:
                print(f"\n{cas:5.1f} s: Průlet třemi řadami dokončen podle mapy modelu.")
                print("Požadovaný pohyb zastaven.")
                if podrobne:
                    print(nav.get_popis_kroku(cas, lidar, poloha, povel))
            break
        dron.posun(povel, 0.1)
    duvod = nav.get_duvod_poruchy()
    if not dokonceno and duvod is None:
        duvod = "Simulace nedokončila průlet v časovém limitu."
    return Vysledek(
        prechody, povel, duvod, max_poloha, max_yaw, skutecna, dokonceno,
    )


if __name__ == "__main__":
    vypis = "--tise" not in sys.argv
    podrobne = "--podrobne" in sys.argv
    test_centrovani_podle_lidaru_bez_kamery()
    if vypis:
        print("Test 1/5: centrování LiDARem bez kamery PROŠEL.")
    test_manevr_podle_polohy_a_chybejici_radek()
    if vypis:
        print("Test 2/5: koncový manévr podle polohy a chybějící řada PROŠEL.")
    test_opticky_odhad_posunu_a_natoceni()
    if vypis:
        print("Test 3/5: optický odhad posunu a natočení PROŠEL.")
    test_prulet_tremi_radami(vypis=vypis, podrobne=podrobne)
    test_vypadek_kamery_pri_manevru(vypis=vypis, podrobne=podrobne)
    print("Všech 5 testů prošlo.")
