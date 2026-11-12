import math
import unittest

import cv2
import numpy as np

from dron_launch.opticky_tok import KalibraceKamery, OptickyTok
from dron_launch.test_sad import BocniVzdalenosti, NavigaceSadu, Povel


class TestOptickyTok(unittest.TestCase):
    def setUp(self):
        self.kalibrace = KalibraceKamery(300.0, 315.0, 160.0, 120.0)
        self.tok = OptickyTok(self.kalibrace)
        nahoda = np.random.default_rng(22)
        textura = nahoda.integers(0, 256, size=(600, 600), dtype=np.uint8)
        self.zeme = cv2.GaussianBlur(textura, (5, 5), 0.9)

    def snimek(self, x=0.0, y=0.0, yaw=0.0, vyska=2.0):
        # Inverzní promítnutí pixelů na jednu neměnnou texturovanou zem.
        # Mapa textury má osu sloupců doprava a osu řádků dozadu.
        u, v = np.meshgrid(np.arange(320), np.arange(240))
        k = self.kalibrace
        dopredu = -(v - k.cy) * vyska / k.fy
        doleva = -(u - k.cx) * vyska / k.fx
        c, s = math.cos(yaw), math.sin(yaw)
        mapa_u = 300 - 150 * (y + s * dopredu + c * doleva)
        mapa_v = 300 - 150 * (x + c * dopredu - s * doleva)
        return cv2.remap(self.zeme, mapa_u.astype(np.float32), mapa_v.astype(np.float32),
                         interpolation=cv2.INTER_LINEAR)

    def test_prevod_pixelu_na_metry_a_smer(self):
        self.assertIsNone(self.tok.aktualizuj(self.snimek(), 2.0, 0.0))
        poloha = self.tok.aktualizuj(self.snimek(x=0.09, y=-0.05), 2.0, 0.1)
        self.assertIsNotNone(poloha, self.tok.chyba)
        self.assertAlmostEqual(poloha.x, 0.09, delta=0.008)
        self.assertAlmostEqual(poloha.y, -0.05, delta=0.008)
        self.assertAlmostEqual(poloha.yaw, 0.0, delta=math.radians(0.5))
        self.assertEqual(poloha.cas, 0.1)
        self.assertGreaterEqual(self.tok.kvalita.souhlasne_body, 12)

    def test_zmena_vysky_nevytvori_posun(self):
        self.tok.aktualizuj(self.snimek(), 2.0, 0.0)
        poloha = self.tok.aktualizuj(self.snimek(vyska=2.08), 2.08, 0.1)
        self.assertIsNotNone(poloha, self.tok.chyba)
        self.assertAlmostEqual(poloha.x, 0.0, delta=0.008)
        self.assertAlmostEqual(poloha.y, 0.0, delta=0.008)

    def test_otocka_se_scita_pres_hranici_pi(self):
        self.tok.aktualizuj(self.snimek(), 2.0, 0.0)
        for krok in range(1, 47):
            yaw = math.radians(4 * krok)
            poloha = self.tok.aktualizuj(self.snimek(yaw=yaw), 2.0, krok * 0.1)
            self.assertIsNotNone(poloha, self.tok.chyba)
        self.assertAlmostEqual(poloha.yaw, math.radians(184), delta=math.radians(1.5))
        self.assertAlmostEqual(poloha.x, 0.0, delta=0.025)
        self.assertAlmostEqual(poloha.y, 0.0, delta=0.025)

        # Po otočce je další dopředný krok v původní mapě záporný.
        x, y = 0.09 * math.cos(yaw), 0.09 * math.sin(yaw)
        posun = self.tok.aktualizuj(self.snimek(x=x, y=y, yaw=yaw), 2.0, 4.7)
        self.assertIsNotNone(posun, self.tok.chyba)
        self.assertAlmostEqual(posun.x - poloha.x, x, delta=0.008)
        self.assertAlmostEqual(posun.y - poloha.y, y, delta=0.008)

    def test_vypadek_textury_odmitne_pokracovani(self):
        snimek = self.snimek()
        self.tok.aktualizuj(snimek, 2.0, 0.0)
        self.assertIsNotNone(self.tok.aktualizuj(snimek, 2.0, 0.1))
        self.assertIsNone(self.tok.aktualizuj(np.zeros_like(snimek), 2.0, 0.2))
        self.assertIsNotNone(self.tok.chyba)
        self.assertIsNone(self.tok.aktualizuj(snimek, 2.0, 0.3))
        self.tok.reset()
        self.assertIsNone(self.tok.aktualizuj(snimek, 2.0, 0.4))
        self.assertIsNotNone(self.tok.aktualizuj(snimek, 2.0, 0.5))

    def test_odmitne_mezeru_v_datech(self):
        snimek = self.snimek()
        self.tok.aktualizuj(snimek, 2.0, 0.0)
        self.assertIsNone(self.tok.aktualizuj(snimek, 2.0, 0.3))
        self.assertIn("Nespojitá", self.tok.chyba)

    def test_poloha_z_kamery_je_vstupem_navigace(self):
        snimek = self.snimek()
        nav = NavigaceSadu()
        prvni = self.tok.aktualizuj(snimek, 2.0, 0.0)
        self.assertEqual(nav.krok(0.0, BocniVzdalenosti(1.5, 1.5, 0.0), prvni), Povel())
        poloha = self.tok.aktualizuj(self.snimek(x=0.05), 2.0, 0.1)
        self.assertGreater(nav.krok(0.1, BocniVzdalenosti(1.5, 1.5, 0.1), poloha).vx, 0.0)
        vadna = self.tok.aktualizuj(np.zeros_like(snimek), 2.0, 0.2)
        self.assertEqual(nav.krok(0.2, BocniVzdalenosti(1.5, 1.5, 0.2), vadna), Povel())
        self.assertIsNotNone(nav.duvod_poruchy)
