import math
import unittest

from dron_launch.test_sad import BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Povel, Stav


class TestNavigace(unittest.TestCase):
    def setUp(self):
        self.nav = NavigaceSadu(Nastaveni(potvrzeni_konce_s=0.25, potvrzeni_cile_s=0.25))
        self.cas = 0.0

    def krok(self, x=0.0, y=0.0, yaw=0.0, vlevo=math.inf, vpravo=math.inf):
        self.cas += 0.125
        return self.nav.krok(
            self.cas,
            BocniVzdalenosti(vlevo, vpravo, self.cas),
            Poloha(x, y, yaw, self.cas),
        )

    def opakuj_polohu(self, x=0.0, y=0.0, yaw=0.0):
        for _ in range(3):
            self.krok(x, y, yaw)

    def test_centrovani_a_chybejici_stromy(self):
        self.assertGreater(self.krok(vlevo=1.8, vpravo=1.2).vy, 0.0)
        self.assertLess(self.krok(vlevo=math.inf, vpravo=1.8).vy, 0.0)
        self.assertGreater(self.krok(vlevo=1.8, vpravo=math.inf).vy, 0.0)

    def test_centrovani_vyuziva_jen_lidar(self):
        for cas, poloha in (
            (0.0, None),
            (0.1, Poloha(999.0, -999.0, math.pi, -5.0)),
            (0.2, Poloha(math.nan, math.nan, math.nan, 0.2)),
            (0.3, None),
        ):
            povel = self.nav.krok(cas, BocniVzdalenosti(1.8, 1.2, cas), poloha)
            self.assertEqual(povel, Povel(vx=1.0, vy=0.30000000000000004))
            self.assertIs(self.nav.stav, Stav.CENTERING)

    def test_pred_vyjezdem_ceka_na_kameru(self):
        for cas in (0.0, 0.125, 0.25, 0.375):
            povel = self.nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None)
        self.assertEqual(povel, Povel())
        self.assertIs(self.nav.stav, Stav.CENTERING)
        self.assertIsNone(self.nav.duvod_poruchy)
        self.cas = 0.375
        self.krok()
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)
        cas = self.cas + 0.125
        self.assertEqual(self.nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None), Povel())
        self.assertIs(self.nav.stav, Stav.PORUCHA)

    def test_kratke_volno_nespusti_manevr(self):
        self.krok()
        self.krok()
        self.krok(vlevo=2.0)
        self.krok()
        self.krok()
        self.assertIs(self.nav.stav, Stav.CENTERING)
        self.krok()
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)

    def test_samotny_cas_neukonci_vyjezd(self):
        self.opakuj_polohu()
        for _ in range(32):
            povel = self.krok(x=2.0)
        self.assertGreater(povel.vx, 0.0)
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)

    def test_meandr_podle_polohy_a_spojiteho_yaw(self):
        # Začátek je natočený o 90°. Při otočce překročíme hranici +pi.
        yaw = math.pi / 2
        self.opakuj_polohu(yaw=yaw)
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)
        self.opakuj_polohu(0.0, 3.0, yaw)
        self.assertIs(self.nav.stav, Stav.SHIFT_SIDE)
        self.assertLess(self.krok(0.0, 3.0, yaw).vy, 0.0)
        self.opakuj_polohu(3.0, 3.0, yaw)
        self.assertIs(self.nav.stav, Stav.TURN_180)
        self.assertGreater(self.krok(3.0, 3.0, math.pi).omega, 0.0)
        self.opakuj_polohu(3.0, 3.0, yaw + math.pi)
        self.assertIs(self.nav.stav, Stav.ENTER_FORWARD)
        self.assertGreater(self.krok(3.0, 3.0, yaw + math.pi).vx, 0.0)
        self.opakuj_polohu(3.0, 0.0, yaw + math.pi)
        self.assertIs(self.nav.stav, Stav.CENTERING)
        cas = self.cas + 0.0625
        self.assertGreater(
            self.nav.krok(cas, BocniVzdalenosti(math.inf, math.inf, cas), None).vx, 0.0,
        )
        for _ in range(5):
            self.krok(3.0, 0.0, yaw + math.pi)
        self.assertIs(self.nav.stav, Stav.CENTERING)
        self.krok(3.0, 0.0, yaw + math.pi, vlevo=1.5, vpravo=1.5)
        self.opakuj_polohu(3.0, 0.0, yaw + math.pi)
        self.opakuj_polohu(3.0, -3.0, yaw + math.pi)
        self.assertIs(self.nav.stav, Stav.SHIFT_SIDE)
        self.assertGreater(self.krok(3.0, -3.0, yaw + math.pi).vy, 0.0)

    def test_korekce_prekmitu_a_bocniho_snosu(self):
        self.opakuj_polohu()
        povel = self.krok(x=3.4, y=0.5)
        self.assertLess(povel.vx, 0.0)
        self.assertLess(povel.vy, 0.0)
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)

    def test_opakovane_cteni_stejne_polohy_nepotvrdi_cil(self):
        self.opakuj_polohu()
        poloha = Poloha(3.0, 0.0, 0.0, self.cas + 0.125)
        for _ in range(3):
            self.cas += 0.125
            scan = BocniVzdalenosti(math.inf, math.inf, self.cas)
            self.assertEqual(self.nav.krok(self.cas, scan, poloha), Povel())
        self.assertIs(self.nav.stav, Stav.EXIT_FORWARD)

    def test_ztrata_polohy_zablokuje_manevr(self):
        self.assertEqual(self.nav.krok(0.0, None, None), Povel())
        self.opakuj_polohu()
        self.cas += 0.5
        scan = BocniVzdalenosti(math.inf, math.inf, self.cas)
        stara_poloha = Poloha(0, 0, 0, self.cas - 0.5)
        self.assertEqual(self.nav.krok(self.cas, scan, stara_poloha), Povel())
        self.assertIs(self.nav.stav, Stav.PORUCHA)
        self.assertEqual(self.krok(), Povel())

    def test_neplatny_lidar_neni_volny_prostor(self):
        self.krok(vlevo=1.5, vpravo=1.5)
        self.assertEqual(self.krok(vlevo=math.nan), Povel())
        self.assertIs(self.nav.stav, Stav.PORUCHA)

    def test_timeout_je_porucha(self):
        self.opakuj_polohu()
        for _ in range(120):
            povel = self.krok()
        self.assertEqual(povel, Povel())
        self.assertIs(self.nav.stav, Stav.PORUCHA)
        self.assertIn("EXIT_FORWARD", self.nav.duvod_poruchy)


if __name__ == "__main__":
    unittest.main()
