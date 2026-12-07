"""Pět základních testů navigace, optického odhadu a simulace."""

import math
import unittest

from dron_launch.opticky_tok import OptickyTok
from dron_launch.simulace import ModelDronu, simuluj
from dron_launch.test_sad import (
    BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Povel, Stav,
)


class TestProgramu(unittest.TestCase):
    def test_centrovani_podle_lidaru_bez_kamery(self):
        nav = NavigaceSadu()
        povel = nav.krok(0.0, BocniVzdalenosti(1.8, 1.2, 0.0), None)
        self.assertGreater(povel.vx, 0.0)
        self.assertGreater(povel.vy, 0.0)

        # Při chybějících stromech sleduje vzdálenost od zbývající stěny.
        povel = nav.krok(0.1, BocniVzdalenosti(math.inf, 1.8, 0.1), None)
        self.assertLess(povel.vy, 0.0)
        povel = nav.krok(0.2, BocniVzdalenosti(1.8, math.inf, 0.2), None)
        self.assertGreater(povel.vy, 0.0)
        self.assertIs(nav.stav, Stav.CENTERING)

    def test_vyjezd_ceka_na_polohu_a_mereny_cil(self):
        nav = NavigaceSadu(Nastaveni(potvrzeni_konce_s=0.25, potvrzeni_cile_s=0.25))
        for cas in (0.0, 0.125, 0.25, 0.375):
            povel = nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None)
        self.assertEqual(povel, Povel())
        self.assertIs(nav.stav, Stav.CENTERING)

        # Kamera je připravená, lze založit cíl výjezdu.
        cas = 0.5
        nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(0, 0, 0, cas))
        self.assertIs(nav.stav, Stav.EXIT_FORWARD)

        # Ani po čtyřech sekundách se dvěma ujetými metry výjezd neskončí.
        for _ in range(32):
            cas += 0.125
            povel = nav.krok(
                cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(2, 0, 0, cas),
            )
        self.assertIs(nav.stav, Stav.EXIT_FORWARD)
        self.assertGreater(povel.vx, 0.0)

        for _ in range(3):
            cas += 0.125
            nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), Poloha(3, 0, 0, cas))
        self.assertIs(nav.stav, Stav.SHIFT_SIDE)

    def test_opticky_odhad_posunu_a_natoceni(self):
        dron = ModelDronu(snos=0.0)
        odhad = OptickyTok(dron.kalibrace)
        self.assertIsNone(odhad.aktualizuj(dron.snimek(), dron.vyska, 0.0))

        dron.posun(Povel(vx=0.6, vy=-0.3), 0.1)
        poloha = odhad.aktualizuj(dron.snimek(), dron.vyska, 0.1)
        self.assertIsNotNone(poloha, odhad.chyba)
        self.assertAlmostEqual(poloha.x, 0.06, delta=0.008)
        self.assertAlmostEqual(poloha.y, -0.03, delta=0.008)

        dron.posun(Povel(omega=0.4), 0.1)
        poloha = odhad.aktualizuj(dron.snimek(), dron.vyska, 0.2)
        self.assertIsNotNone(poloha, odhad.chyba)
        self.assertAlmostEqual(poloha.yaw, 0.04, delta=math.radians(0.5))

    def test_prulet_tremi_radami(self):
        vysledek = simuluj()
        stavy = []
        for stav, poloha in vysledek.prechody:
            stavy.append(stav)
        manevr = [
            Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180,
            Stav.ENTER_FORWARD, Stav.CENTERING,
        ]
        self.assertEqual(stavy, [Stav.CENTERING] + manevr * 2)
        self.assertTrue(vysledek.dokonceno, vysledek.duvod_poruchy)
        self.assertIsNone(vysledek.duvod_poruchy)

        # Druhý výjezd nastane po průletu celé prostřední řady.
        self.assertLess(vysledek.prechody[6][1].x, -3.0)
        konec = vysledek.vzorky[-1].skutecna
        self.assertGreaterEqual(konec.x, 3.0)
        self.assertAlmostEqual(konec.y, -6.0, delta=0.25)
        self.assertLess(vysledek.chyba_polohy_m, 0.4)
        self.assertLess(vysledek.chyba_yaw_deg, 3.0)
        self.assertEqual(vysledek.posledni_povel, Povel())

    def test_vypadek_kamery_pri_manevru(self):
        vysledek = simuluj(vypadek=True)
        self.assertIs(vysledek.prechody[-2][0], Stav.SHIFT_SIDE)
        self.assertIs(vysledek.prechody[-1][0], Stav.PORUCHA)
        self.assertFalse(vysledek.dokonceno)
        self.assertEqual(vysledek.posledni_povel, Povel())
        self.assertIn("polohy", vysledek.duvod_poruchy)


if __name__ == "__main__":
    unittest.main()
