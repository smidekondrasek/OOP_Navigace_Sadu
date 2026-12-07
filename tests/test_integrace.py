import math
import unittest

from dron_launch.lidar import bocni_vzdalenosti
from dron_launch.simulace import ParametrySimulace, Sad, simuluj
from dron_launch.test_sad import Poloha, Povel, Stav


class TestIntegrace(unittest.TestCase):
    def test_prujezd_s_optickym_tokem_a_snosem(self):
        vysledek = simuluj()
        self.assertEqual(
            [stav for stav, _ in vysledek.prechody],
            [Stav.CENTERING] + [Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180,
                               Stav.ENTER_FORWARD, Stav.CENTERING] * 2,
        )
        zacatek = vysledek.prechody[1][1]
        konec = vysledek.prechody[5][1]
        self.assertAlmostEqual(konec.x, zacatek.x, delta=0.2)
        self.assertAlmostEqual(konec.y - zacatek.y, -3.0, delta=0.2)
        self.assertAlmostEqual(konec.yaw - zacatek.yaw, math.pi, delta=math.radians(6))
        # Limity platí pro celou sekvenci včetně driftu dvou otoček.
        self.assertLess(vysledek.chyba_polohy_m, 0.4)
        self.assertLess(vysledek.chyba_yaw_deg, 3.0)
        self.assertIsNone(vysledek.duvod_poruchy)
        self.assertTrue(vysledek.dokonceno)
        konec = vysledek.vzorky[-1].skutecna
        self.assertGreaterEqual(konec.x, 3.0)
        self.assertAlmostEqual(konec.y, -6.0, delta=0.25)
        # Druhý výjezd je na opačném konci sadu po průletu celé řady.
        self.assertLess(vysledek.prechody[6][1].x, -3.0)

    def test_jine_rozmery_rychlost_a_opacny_snos(self):
        parametry = ParametrySimulace(pocet_rad=4, rozestup=3.5, rychlost=0.7, snos=-0.02)
        vysledek = simuluj(parametry=parametry)
        self.assertTrue(vysledek.dokonceno, vysledek.duvod_poruchy)
        self.assertEqual(sum(s is Stav.TURN_180 for s, _ in vysledek.prechody), 3)
        konec = vysledek.vzorky[-1].skutecna
        self.assertLessEqual(konec.x, -parametry.delka_rady / 2)
        self.assertAlmostEqual(konec.y, -3 * parametry.rozestup, delta=0.35)
        self.assertEqual(vysledek.posledni_povel, Povel())

    def test_lidar_sadu_respektuje_otoceni_a_konec(self):
        sad = Sad(ParametrySimulace())
        dopredu = sad.lidar(Poloha(0, 0.2, 0, 0))
        dozadu = sad.lidar(Poloha(0, 0.2, math.pi, 0))
        self.assertAlmostEqual(dopredu.vlevo, 1.3)
        self.assertAlmostEqual(dozadu.vpravo, 1.3)
        venku = sad.lidar(Poloha(4, 0.2, 0, 0))
        self.assertEqual((venku.vlevo, venku.vpravo), (math.inf, math.inf))

    def test_neplatne_parametry(self):
        for hodnoty in (dict(pocet_rad=1), dict(rychlost=0), dict(snos=math.nan)):
            with self.subTest(hodnoty=hodnoty), self.assertRaises(ValueError):
                ParametrySimulace(**hodnoty)

    def test_zatemneni_kamery_zastavi_manevr(self):
        vysledek = simuluj(vypadek=True)
        self.assertIs(vysledek.prechody[-2][0], Stav.SHIFT_SIDE)
        self.assertIs(vysledek.prechody[-1][0], Stav.PORUCHA)
        self.assertEqual(vysledek.posledni_povel, Povel())
        self.assertIn("polohy", vysledek.duvod_poruchy)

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
