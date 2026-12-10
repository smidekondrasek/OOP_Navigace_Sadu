# Odhad lokální polohy z optického toku kamery mířící kolmo k zemi.
#
# Vstupem jsou po sobě jdoucí rektifikované šedotónové snímky, kalibrace
# kamery a výška nad zemí v okamžiku pořízení každého snímku. Body
# sledujeme metodou Lucas–Kanade. Robustní odhad z jejich pohybu oddělí
# posun a natočení, které se skládají do lokální polohy pro NavigaceSadu.
# Horní okraj obrazu směřuje dopředu a pravý okraj doprava.
# Kalibrace, kvalita a snímek jsou objekty s explicitním konstruktorem.
# Metody get_kvalita() a get_chyba() zpřístupňují diagnostiku odhadu.
#

import math

import cv2
import numpy as np

from .navigace import Poloha


class KalibraceKamery:
    # Ohniskové vzdálenosti a hlavní bod rektifikovaného snímku v pixelech.

    def __init__(self, fx, fy, cx, cy):
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        for hodnota in (self.fx, self.fy, self.cx, self.cy):
            if not math.isfinite(hodnota):
                raise ValueError("Kalibrace musí být konečná.")
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("Ohniskové vzdálenosti musejí být kladné.")

    def body_na_zemi(self, pixely, vyska):  # Kalibrace a výška převádějí pixely na metry.
        hlavni_bod = (self.cx, self.cy)
        metry_na_pixel = (vyska / self.fx, vyska / self.fy)
        body_od_stredu = pixely - hlavni_bod
        return body_od_stredu * metry_na_pixel


class KvalitaToku:
    def __init__(self, sledovane_body, souhlasne_body, rmse_px, meritko):
        self.sledovane_body = sledovane_body
        self.souhlasne_body = souhlasne_body
        self.rmse_px = rmse_px
        self.meritko = meritko


class _Snimek:
    def __init__(self, obraz, body, vyska, cas):
        self.obraz = obraz
        self.body = body
        self.vyska = vyska
        self.cas = cas


class OptickyTok:
    # Skládá přírůstky polohy a spojitého yaw od prvního snímku.

    _MIN_BODU = 12
    _MIN_PODIL = 0.65
    _CHYBA_PX = 2.0
    _ODCHYLKA_MERITKA = 0.10

    def __init__(self, kalibrace, max_interval_s=0.25):
        if not math.isfinite(max_interval_s) or max_interval_s <= 0:
            raise ValueError("Maximální interval snímků musí být konečný a kladný.")
        self._kalibrace = kalibrace
        self._max_interval_s = max_interval_s
        self.reset()

    def get_kvalita(self):  # Zpřístupní poslední kontrolu kvality.
        return self._kvalita

    def get_chyba(self):  # Zpřístupní důvod odmítnutého odhadu.
        return self._chyba

    def reset(self):
        # Smaže referenci a zavede nový počátek lokální soustavy.
        self._predchozi = None
        self._poloha = None
        self._kvalita = None
        self._chyba = None

    def aktualizuj(self, obraz, vyska, cas):
        # Vrátí čerstvou polohu, případně None při čekání nebo ztrátě toku.
        predchozi = self._predchozi
        if predchozi is not None and self._chyba is not None:
            return None

        # 1. Ověření vstupů a návaznosti snímků.
        self._kvalita = None
        platny_obraz = (
            obraz.ndim == 2 and obraz.dtype == np.uint8
            and min(obraz.shape) >= 32
        )
        if not platny_obraz:
            return self._odmitni("Neplatný snímek, výška nebo čas.")
        if not math.isfinite(vyska) or vyska <= 0:
            return self._odmitni("Neplatný snímek, výška nebo čas.")
        if not math.isfinite(cas):
            return self._odmitni("Neplatný snímek, výška nebo čas.")
        if predchozi is not None:
            if obraz.shape != predchozi.obraz.shape:
                return self._odmitni("Nespojitá sekvence snímků.")
            interval = cas - predchozi.cas
            if not 0 < interval <= self._max_interval_s:
                return self._odmitni("Nespojitá sekvence snímků.")

        # 2. Nalezení bodů a jejich sledování mezi snímky.
        obraz = obraz.copy()
        body = cv2.goodFeaturesToTrack(
            obraz, maxCorners=200, qualityLevel=0.015, minDistance=8,
        )
        if body is None or len(body) < self._MIN_BODU:
            return self._odmitni("Příliš málo bodů v obraze.")
        aktualni = _Snimek(obraz, body, vyska, cas)
        if predchozi is None:
            self._predchozi = aktualni
            self._poloha = Poloha(0.0, 0.0, 0.0, cas)
            self._chyba = None
            return None

        puvodni, nove = self._sleduj_body(predchozi, aktualni)
        if len(puvodni) < self._MIN_BODU:
            return self._odmitni("Příliš málo spolehlivě sledovaných bodů.")

        # 3. Odhad společného pohybu bodů a kontrola jeho kvality.
        transformace = self._odhadni_transformaci(
            puvodni, nove, predchozi.vyska, vyska, obraz.shape,
        )
        if transformace is None:
            return None

        # 4. Převod pohybu obrazu na novou polohu dronu.
        self._poloha = self._vypocitej_polohu(transformace, cas)
        self._predchozi = aktualni
        return self._poloha

    def _odhadni_transformaci(self, puvodni, nove, stara_vyska, vyska, tvar):
        # Vrátí transformaci, nebo uloží důvod odmítnutí a vrátí None.
        puvodni_m = self._kalibrace.body_na_zemi(puvodni, stara_vyska)
        nove_m = self._kalibrace.body_na_zemi(nove, vyska)
        vetsi_ohnisko = max(self._kalibrace.fx, self._kalibrace.fy)
        prah_m = self._CHYBA_PX * vyska / vetsi_ohnisko
        transformace, maska = cv2.estimateAffinePartial2D(
            puvodni_m, nove_m, method=cv2.RANSAC, ransacReprojThreshold=prah_m,
        )
        if transformace is None or maska is None:
            return self._odmitni("Pohyb mezi snímky se nepodařilo odhadnout.")
        if not np.isfinite(transformace).all():
            return self._odmitni("Pohyb mezi snímky se nepodařilo odhadnout.")

        souhlasne = maska.ravel().astype(bool)
        pocet = int(souhlasne.sum())
        if pocet < self._MIN_BODU:
            return self._odmitni("Příliš málo bodů souhlasí s odhadem pohybu.")
        podil = pocet / len(puvodni)
        if podil < self._MIN_PODIL:
            return self._odmitni("Příliš málo bodů souhlasí s odhadem pohybu.")
        vyska_px, sirka_px = tvar
        rozpeti_bodu = np.ptp(puvodni[souhlasne], axis=0)
        minimalni_rozpeti = 0.25 * np.array([sirka_px, vyska_px])
        if np.any(rozpeti_bodu < minimalni_rozpeti):
            return self._odmitni("Sledované body pokrývají příliš malou část obrazu.")

        linearni = transformace[:, :2]
        posun = transformace[:, 2]
        meritko = math.hypot(linearni[0, 0], linearni[1, 0])
        predpovezene_body = puvodni_m[souhlasne] @ linearni.T + posun
        zbytky_m = predpovezene_body - nove_m[souhlasne]
        ohniska = np.array([self._kalibrace.fx, self._kalibrace.fy])
        zbytky_px = zbytky_m * ohniska / vyska
        chyby_ctverec = zbytky_px ** 2
        soucet_chyb = np.sum(chyby_ctverec, axis=1)
        prumer_chyb = np.mean(soucet_chyb)
        rmse_px = float(np.sqrt(prumer_chyb))
        self._kvalita = KvalitaToku(len(puvodni), pocet, rmse_px, meritko)
        odchylka_meritka = abs(meritko - 1)
        if odchylka_meritka > self._ODCHYLKA_MERITKA or rmse_px > self._CHYBA_PX:
            return self._odmitni(
                "Pohyb neodpovídá rovině země nebo změřené výšce."
            )
        return transformace

    def _vypocitej_polohu(self, transformace, cas):
        # Transformace popisuje pohyb země v obraze. Inverzí získáme
        # posun kamery ve starých osách obrazu. Osy dronu jsou (-v, -u).
        linearni = transformace[:, :2]
        posun = transformace[:, 2]
        posun_kamery = np.linalg.solve(linearni, -posun)
        du = float(posun_kamery[0])
        dv = float(posun_kamery[1])
        dx = -dv
        dy = -du
        dyaw = math.atan2(linearni[1, 0], linearni[0, 0])
        poloha = self._poloha
        c = math.cos(poloha.yaw)
        s = math.sin(poloha.yaw)
        x = poloha.x + c * dx - s * dy
        y = poloha.y + s * dx + c * dy
        yaw = poloha.yaw + dyaw
        return Poloha(x, y, yaw, cas)

    def _odmitni(self, duvod):
        self._chyba = duvod
        return None

    @staticmethod
    def _sleduj_body(predchozi, aktualni):  # Sleduje stejné body vpřed a zpět.
        nove, stav, _ = cv2.calcOpticalFlowPyrLK(
            predchozi.obraz, aktualni.obraz, predchozi.body, None,
        )
        if nove is None or stav is None:
            prazdne = np.empty((0, 2))
            return prazdne, prazdne
        uspesne = stav.ravel().astype(bool)
        konecne = np.isfinite(nove).all(axis=(1, 2))
        platne = uspesne & konecne
        puvodni = predchozi.body[platne]
        nove = nove[platne]
        if not len(nove):
            return puvodni.reshape(-1, 2), nove.reshape(-1, 2)

        # Ověříme, že při sledování zpět dostaneme původní souřadnice.
        zpet, stav_zpet, _ = cv2.calcOpticalFlowPyrLK(
            aktualni.obraz, predchozi.obraz, nove, None,
        )
        if zpet is None or stav_zpet is None:
            return puvodni[:0].reshape(-1, 2), nove[:0].reshape(-1, 2)
        rozdily = (zpet - puvodni).reshape(-1, 2)
        chyba = np.linalg.norm(rozdily, axis=1)
        uspesne = stav_zpet.ravel().astype(bool)
        mala_chyba = chyba <= 1.0
        platne = uspesne & mala_chyba
        return puvodni[platne, 0], nove[platne, 0]
