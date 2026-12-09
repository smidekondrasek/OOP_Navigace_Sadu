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
        if not all(math.isfinite(v) for v in (self.fx, self.fy, self.cx, self.cy)):
            raise ValueError("Kalibrace musí být konečná.")
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("Ohniskové vzdálenosti musejí být kladné.")

    def body_na_zemi(self, pixely, vyska):  # Kalibrace a výška převádějí pixely na metry.
        return (pixely - (self.cx, self.cy)) * (vyska / self.fx, vyska / self.fy)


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

        self._kvalita = None
        if (
            obraz.ndim != 2 or obraz.dtype != np.uint8 or min(obraz.shape) < 32
            or not math.isfinite(vyska) or vyska <= 0 or not math.isfinite(cas)
        ):
            return self._odmitni("Neplatný snímek, výška nebo čas.")
        if predchozi is not None and (
            obraz.shape != predchozi.obraz.shape
            or not 0 < cas - predchozi.cas <= self._max_interval_s
        ):
            return self._odmitni("Nespojitá sekvence snímků.")

        obraz = obraz.copy()
        body = cv2.goodFeaturesToTrack(obraz, maxCorners=200, qualityLevel=0.015, minDistance=8)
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

        puvodni_m = self._kalibrace.body_na_zemi(puvodni, predchozi.vyska)
        nove_m = self._kalibrace.body_na_zemi(nove, vyska)
        prah_m = self._CHYBA_PX * vyska / max(self._kalibrace.fx, self._kalibrace.fy)
        transformace, maska = cv2.estimateAffinePartial2D(
            puvodni_m, nove_m, method=cv2.RANSAC, ransacReprojThreshold=prah_m,
        )
        if transformace is None or maska is None or not np.isfinite(transformace).all():
            return self._odmitni("Pohyb mezi snímky se nepodařilo odhadnout.")

        souhlasne = maska.ravel().astype(bool)
        pocet = int(souhlasne.sum())
        if pocet < self._MIN_BODU or pocet / len(puvodni) < self._MIN_PODIL:
            return self._odmitni("Příliš málo bodů souhlasí s odhadem pohybu.")
        vyska_px, sirka_px = obraz.shape
        if np.any(np.ptp(puvodni[souhlasne], axis=0) < 0.25 * np.array([sirka_px, vyska_px])):
            return self._odmitni("Sledované body pokrývají příliš malou část obrazu.")

        linearni = transformace[:, :2]
        posun = transformace[:, 2]
        meritko = math.hypot(*linearni[:, 0])
        zbytky_m = puvodni_m[souhlasne] @ linearni.T + posun - nove_m[souhlasne]
        zbytky_px = zbytky_m * np.array([self._kalibrace.fx, self._kalibrace.fy]) / vyska
        rmse_px = float(np.sqrt(np.mean(np.sum(zbytky_px ** 2, axis=1))))
        self._kvalita = KvalitaToku(len(puvodni), pocet, rmse_px, meritko)
        if abs(meritko - 1) > self._ODCHYLKA_MERITKA or rmse_px > self._CHYBA_PX:
            return self._odmitni("Pohyb neodpovídá rovině země nebo změřené výšce.")

        # Transformace popisuje pohyb země v obraze. Inverzí získáme
        # posun kamery ve starých osách obrazu. Osy dronu jsou (-v, -u).
        posun_kamery = np.linalg.solve(linearni, -posun)
        du = float(posun_kamery[0])
        dv = float(posun_kamery[1])
        dx, dy = -dv, -du
        dyaw = math.atan2(linearni[1, 0], linearni[0, 0])
        poloha = self._poloha
        c, s = math.cos(poloha.yaw), math.sin(poloha.yaw)
        self._poloha = Poloha(
            poloha.x + c * dx - s * dy,
            poloha.y + s * dx + c * dy,
            poloha.yaw + dyaw,
            cas,
        )
        self._predchozi = aktualni
        return self._poloha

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
        platne = stav.ravel().astype(bool) & np.isfinite(nove).all(axis=(1, 2))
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
        chyba = np.linalg.norm((zpet - puvodni).reshape(-1, 2), axis=1)
        platne = stav_zpet.ravel().astype(bool) & (chyba <= 1.0)
        return puvodni[platne, 0], nove[platne, 0]
