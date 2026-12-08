"""Pět základních testů navigace, optického odhadu a simulace."""

import math

from dron_launch.opticky_tok import OptickyTok
from dron_launch.simulace import ModelDronu, simuluj
from dron_launch.test_sad import (
    BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Povel, Stav,
)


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


def test_prulet_tremi_radami():
    vysledek = simuluj()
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
    konec = vysledek.vzorky[-1].skutecna
    assert konec.x >= 3.0
    assert abs(konec.y + 6.0) <= 0.25
    assert vysledek.chyba_polohy_m < 0.4
    assert vysledek.chyba_yaw_deg < 3.0
    assert vysledek.posledni_povel.vx == 0
    assert vysledek.posledni_povel.vy == 0
    assert vysledek.posledni_povel.omega == 0


def test_vypadek_kamery_pri_manevru():
    vysledek = simuluj(vypadek=True)
    assert vysledek.prechody[-2][0] == Stav.SHIFT_SIDE
    assert vysledek.prechody[-1][0] == Stav.PORUCHA
    assert not vysledek.dokonceno
    assert vysledek.posledni_povel.vx == 0
    assert vysledek.posledni_povel.vy == 0
    assert vysledek.posledni_povel.omega == 0
    assert 'polohy' in vysledek.duvod_poruchy


if __name__ == "__main__":
    test_centrovani_podle_lidaru_bez_kamery()
    test_manevr_podle_polohy_a_chybejici_radek()
    test_opticky_odhad_posunu_a_natoceni()
    test_prulet_tremi_radami()
    test_vypadek_kamery_pri_manevru()
    print("Všech 5 testů prošlo.")
