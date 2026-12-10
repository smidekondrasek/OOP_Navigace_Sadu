# Základní testy řadiče: připravené vstupy, volání metody a kontroly assert.
# Testy nepoužívají model letu, snímky kamery, ROS ani letový kontrolér.

import math

from .navigace import BocniVzdalenosti, Nastaveni, NavigaceSadu, Poloha, Stav


# Dron je blíž pravé straně, proto musí korigovat polohu doleva.
def test_centrovani():
    nav = NavigaceSadu()
    povel = nav.krok(0.0, BocniVzdalenosti(1.8, 1.2, 0.0), None)
    assert povel.vx > 0
    assert povel.vy > 0

    povel = nav.krok(0.125, BocniVzdalenosti(1.2, 1.8, 0.125), None)
    assert povel.vy < 0
    assert nav.get_stav() == Stav.CENTERING


# Ve dvou metrech musí pokračovat, i když už uplynuly původní tři sekundy.
def test_vyjezdu():
    nastaveni = Nastaveni(potvrzeni_konce_s=0.125, potvrzeni_cile_s=0.125)
    nav = NavigaceSadu(nastaveni)
    for cas in [0.0, 0.125]:
        lidar = BocniVzdalenosti(math.inf, math.inf, cas)
        poloha = Poloha(0, 0, 0, cas)
        nav.krok(cas, lidar, poloha)
    assert nav.get_stav() == Stav.EXIT_FORWARD

    cas = 0.125
    for _ in range(24):
        cas += 0.125
        lidar = BocniVzdalenosti(math.inf, math.inf, cas)
        poloha = Poloha(2, 0, 0, cas)
        povel = nav.krok(cas, lidar, poloha)
    assert nav.get_stav() == Stav.EXIT_FORWARD
    assert povel.vx > 0

    for _ in range(2):
        cas += 0.125
        lidar = BocniVzdalenosti(math.inf, math.inf, cas)
        poloha = Poloha(3, 0, 0, cas)
        nav.krok(cas, lidar, poloha)
    assert nav.get_stav() == Stav.SHIFT_SIDE


# Připravené polohy potvrzují výjezd, přesun, půlotáčku a nájezd.
def test_koncoveho_manevru():
    nastaveni = Nastaveni(potvrzeni_konce_s=0.125, potvrzeni_cile_s=0.125)
    nav = NavigaceSadu(nastaveni)
    for cas in [0.0, 0.125]:
        lidar = BocniVzdalenosti(math.inf, math.inf, cas)
        poloha = Poloha(0, 0, 0, cas)
        nav.krok(cas, lidar, poloha)

    cas = 0.125
    cile = [
        (3, 0, 0, Stav.SHIFT_SIDE),
        (3, -3, 0, Stav.TURN_180),
        (3, -3, math.pi, Stav.ENTER_FORWARD),
        (0, -3, math.pi, Stav.CENTERING),
    ]
    for x, y, yaw, dalsi_stav in cile:
        for _ in range(2):
            cas += 0.125
            lidar = BocniVzdalenosti(math.inf, math.inf, cas)
            poloha = Poloha(x, y, yaw, cas)
            povel = nav.krok(cas, lidar, poloha)
        assert nav.get_stav() == dalsi_stav
        assert povel.vx == 0
        assert povel.vy == 0
        assert povel.omega == 0


# Chybějící odhad při manévru vyvolá poruchu a nulový povel.
def test_vypadku_kamery():
    nav = NavigaceSadu(Nastaveni(potvrzeni_konce_s=0.125))
    for cas in [0.0, 0.125]:
        lidar = BocniVzdalenosti(math.inf, math.inf, cas)
        poloha = Poloha(0, 0, 0, cas)
        nav.krok(cas, lidar, poloha)
    assert nav.get_stav() == Stav.EXIT_FORWARD

    povel = nav.krok(0.25, BocniVzdalenosti(math.inf, math.inf, 0.25), None)
    assert nav.get_stav() == Stav.PORUCHA
    assert povel.vx == 0
    assert povel.vy == 0
    assert povel.omega == 0

    # Obnovení měření samo neodblokuje poruchu.
    lidar = BocniVzdalenosti(math.inf, math.inf, 0.375)
    poloha = Poloha(1, 0, 0, 0.375)
    povel = nav.krok(0.375, lidar, poloha)
    assert nav.get_stav() == Stav.PORUCHA
    assert povel.vx == 0
    assert povel.vy == 0
    assert povel.omega == 0


if __name__ == "__main__":
    test_centrovani()
    test_vyjezdu()
    test_koncoveho_manevru()
    test_vypadku_kamery()
    print("Všechny 4 testy prošly.")
