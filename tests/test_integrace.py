import math
import unittest

from dron_launch.lidar import bocni_vzdalenosti
from dron_launch.simulace import simuluj
from dron_launch.test_sad import Povel, Stav


class TestIntegrace(unittest.TestCase):
    def test_prujezd_s_optickym_tokem_a_snosem(self):
        vysledek = simuluj()
        self.assertEqual(
            [stav for stav, _ in vysledek.prechody],
            [Stav.CENTERING, Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180,
             Stav.ENTER_FORWARD, Stav.CENTERING],
        )
        zacatek = vysledek.prechody[1][1]
        konec = vysledek.prechody[-1][1]
        self.assertAlmostEqual(konec.x, zacatek.x, delta=0.2)
        self.assertAlmostEqual(konec.y - zacatek.y, -3.0, delta=0.2)
        self.assertAlmostEqual(konec.yaw - zacatek.yaw, math.pi, delta=math.radians(6))
        self.assertLess(vysledek.chyba_polohy_m, 0.10)
        self.assertLess(vysledek.chyba_yaw_deg, 2.0)
        self.assertIsNone(vysledek.duvod_poruchy)

    def test_zatemneni_kamery_zastavi_manevr(self):
        vysledek = simuluj(vypadek=True)
        self.assertIs(vysledek.prechody[-2][0], Stav.SHIFT_SIDE)
        self.assertIs(vysledek.prechody[-1][0], Stav.PORUCHA)
        self.assertEqual(vysledek.posledni_povel, Povel())
        self.assertIn("málo bodů", vysledek.duvod_poruchy)

    def test_uhel_lidaru_podle_metadat(self):
        rozsahy = [1.0] * 720
        rozsahy[510] = 2.0
        rozsahy[150] = math.inf
        vzdalenosti = bocni_vzdalenosti(
            rozsahy, -math.pi, math.tau / 720, 0.1, 12.0, 3.0, math.pi / 12,
        )
        self.assertEqual((vzdalenosti.vlevo, vzdalenosti.vpravo, vzdalenosti.cas),
                         (2.0, 12.0, 3.0))

    def test_neplatny_a_chybejici_paprsek(self):
        vzdalenosti = bocni_vzdalenosti([1.0, 1.0, math.nan], 0.0, math.pi / 4, 0.1, 12.0, 0.0)
        self.assertTrue(math.isnan(vzdalenosti.vlevo))
        self.assertTrue(math.isnan(vzdalenosti.vpravo))
