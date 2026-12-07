"""Grafické přehrání vypočteného průletu sadem a export výsledku.

Vizualizace čte záznam simulace. Zobrazuje pásy vegetace, trajektorie,
směr dronu a chybu odhadu v čase. Stejná data se používají při
přehrávání v okně i při uložení výsledného obrázku.
"""

import math

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

from .test_sad import Stav


class VizualizaceSadu:
    def __init__(self, sad, vysledek):
        self._vysledek = vysledek
        self._vzorky = vysledek.vzorky
        self._animace = None
        self._fig, (self._mapa, self._chyby) = plt.subplots(
            1, 2, figsize=(13, 6), gridspec_kw={"width_ratios": [1.7, 1]}, layout="constrained",
        )
        p = sad.parametry
        self._fig.suptitle("Navigace dronu v sadu", fontsize=17)
        for y in sad.hranice:
            self._mapa.plot([-p.delka_rady / 2, p.delka_rady / 2], [y, y],
                            color="#75a866", linewidth=10, solid_capstyle="round", alpha=0.6)
            stromy_x = np.linspace(-p.delka_rady / 2, p.delka_rady / 2,
                                  max(2, math.ceil(p.delka_rady) + 1))
            self._mapa.scatter(stromy_x, [y] * len(stromy_x), color="#326e3b", s=32)
        self._skutecna, = self._mapa.plot([], [], color="#1266a4", label="Skutečná poloha")
        self._odhad, = self._mapa.plot([], [], "--", color="#e18421", label="Optický odhad")
        self._dron, = self._mapa.plot([], [], "o", color="#172c3c", markersize=7)
        self._smer, = self._mapa.plot([], [], color="#172c3c", linewidth=2)
        self._mapa.set(xlabel="x [m]", ylabel="y [m]", aspect="equal")
        self._x = []
        self._y = []
        self._odhad_x = []
        self._odhad_y = []
        self._casy = []
        self._chyba_m = []
        for vzorek in self._vzorky:
            skutecna = vzorek.skutecna
            self._x.append(skutecna.x)
            self._y.append(skutecna.y)
            self._casy.append(skutecna.cas)
            if vzorek.odhad is None:
                self._odhad_x.append(math.nan)
                self._odhad_y.append(math.nan)
                self._chyba_m.append(math.nan)
            else:
                self._odhad_x.append(vzorek.odhad.x)
                self._odhad_y.append(vzorek.odhad.y)
                chyba = math.hypot(skutecna.x - vzorek.odhad.x, skutecna.y - vzorek.odhad.y)
                self._chyba_m.append(chyba)
        self._mapa.set_xlim(min(min(self._x), -p.delka_rady / 2) - 1,
                            max(max(self._x), p.delka_rady / 2) + 1)
        self._mapa.set_ylim(min(sad.hranice) - 1, max(sad.hranice) + 1)
        self._mapa.legend(loc="upper right")
        self._mapa.grid(alpha=0.15)
        self._cara_chyby, = self._chyby.plot([], [], color="#a43737", label="Chyba polohy")
        self._chyby.set(xlabel="Čas [s]", ylabel="Chyba odhadu [m]",
                        xlim=(0, max(1, self._casy[-1])),
                        ylim=(0, max(0.1, vysledek.chyba_polohy_m * 1.2)))
        self._chyby.grid(alpha=0.2)
        self._chyby.legend(loc="upper left")
        self._aktualizuj(len(self._vzorky) - 1)

    def _aktualizuj(self, index):
        vzorek = self._vzorky[index]
        self._skutecna.set_data(self._x[:index + 1], self._y[:index + 1])
        self._odhad.set_data(self._odhad_x[:index + 1], self._odhad_y[:index + 1])
        p = vzorek.skutecna
        self._dron.set_data([p.x], [p.y])
        self._smer.set_data([p.x, p.x + 0.6 * math.cos(p.yaw)],
                            [p.y, p.y + 0.6 * math.sin(p.yaw)])
        self._cara_chyby.set_data(self._casy[:index + 1], self._chyba_m[:index + 1])
        zdroj = "centrování LiDARem"
        if vzorek.stav is not Stav.CENTERING:
            zdroj = "optická zpětná vazba"
        if vzorek.stav is Stav.PORUCHA:
            zdroj = "nulový povel"
        if index == len(self._vzorky) - 1 and self._vysledek.dokonceno:
            zdroj = "průlet dokončen"
        self._mapa.set_title(f"{p.cas:.1f} s · {vzorek.stav.name}\n{zdroj}", fontsize=11)

    def uloz(self, cesta):
        self._aktualizuj(len(self._vzorky) - 1)
        self._fig.savefig(cesta, dpi=150)

    def prehraj(self):
        snimky = list(range(0, len(self._vzorky), 2))
        if snimky[-1] != len(self._vzorky) - 1:
            snimky.append(len(self._vzorky) - 1)
        self._animace = FuncAnimation(
            self._fig, self._aktualizuj, frames=snimky,
            interval=50, repeat=False, cache_frame_data=False,
        )
        plt.show()
