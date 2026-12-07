"""Řízení meandrového průjezdu dronu ovocným sadem.

NavigaceSadu.krok přijímá boční vzdálenosti z LiDARu, odhad lokální
polohy (x, y, yaw) a aktuální čas. Vrací požadovanou dopřednou, boční
a úhlovou rychlost v souřadném systému dronu.
Polohu ve skutečném toku dat poskytuje OptickyTok. Uzel ROS 2
i offline simulace používají stejný řadič.

V řádku se dron centruje pouze podle LiDARu a polohu z kamery ignoruje.
Po potvrzení konce řádku automat naplánuje výjezd, boční přesun, otočku o 180°
a nájezd do sousedního řádku. Do dalšího stavu přejde, až čerstvá
měření potvrdí polohu a natočení v toleranci. Před výjezdem čeká na
platnou polohu. Při ztrátě polohy během manévru, ztrátě LiDARu nebo
překročení časového limitu vrátí nulový povel a zablokuje další pohyb.
"""

from dataclasses import dataclass
from enum import Enum, auto
import math


class Stav(Enum):
    CENTERING = auto()
    EXIT_FORWARD = auto()
    SHIFT_SIDE = auto()
    TURN_180 = auto()
    ENTER_FORWARD = auto()
    PORUCHA = auto()


@dataclass(frozen=True)
class Poloha:
    """Lokální x, y v metrech a spojitý yaw v radiánech, kladně doleva."""

    x: float
    y: float
    yaw: float
    cas: float


@dataclass(frozen=True)
class BocniVzdalenosti:
    """Vzdálenosti v metrech; +inf znamená platný paprsek bez odrazu."""

    vlevo: float
    vpravo: float
    cas: float


@dataclass(frozen=True)
class Povel:
    """Rychlosti v osách dronu (x dopředu, y doleva), yaw v rad/s."""

    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0


@dataclass(frozen=True)
class Nastaveni:
    vyjezd_m: float = 3.0
    presun_m: float = 3.0
    najezd_m: float = 3.0
    tolerance_m: float = 0.15
    tolerance_yaw: float = math.radians(5.0)
    vmax: float = 1.0
    omega_max: float = 1.0
    limit_mereni_s: float = 0.4
    limit_faze_s: float = 15.0
    potvrzeni_konce_s: float = 2.0
    potvrzeni_cile_s: float = 0.2
    sirka_konce_m: float = 3.0
    odstup_steny_m: float = 1.5

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError("Všechny parametry musejí být konečné a kladné.")
        if self.tolerance_m >= min(self.vyjezd_m, self.presun_m, self.najezd_m):
            raise ValueError("Tolerance musí být menší než délka každého přesunu.")
        if self.tolerance_yaw >= math.pi:
            raise ValueError("Úhlová tolerance musí být menší než půlotáčka.")


class NavigaceSadu:
    """Jeden krok regulace. Časy měření a volání musejí mít stejný počátek."""

    def __init__(self, nastaveni: Nastaveni = Nastaveni()):
        self._nastaveni = nastaveni
        self._stav = Stav.CENTERING
        self._duvod_poruchy = None
        self._start_volna = None
        self._posledni_scan = None
        self._posledni_cas = None
        self._posledni_poloha = None
        self._v_toleranci_od = None
        self._zacatek_faze = 0.0
        self._dalsi_strana = -1
        self._cile = {}
        self._ceka_na_radek = False

    @property
    def stav(self) -> Stav:
        return self._stav

    @property
    def duvod_poruchy(self) -> str | None:
        return self._duvod_poruchy

    @property
    def probiha_manevr(self) -> bool:
        return self._stav in (
            Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180, Stav.ENTER_FORWARD,
        )

    def prerus(self, duvod: str) -> Povel:
        """Zablokuje další pohyb. Opětovný start vyžaduje novou instanci."""
        self._stav = Stav.PORUCHA
        self._duvod_poruchy = duvod
        return Povel()

    def krok(
        self, cas: float, lidar: BocniVzdalenosti | None, poloha: Poloha | None
    ) -> Povel:
        if self._stav is Stav.PORUCHA:
            return Povel()
        if not math.isfinite(cas) or (
            self._posledni_cas is not None and cas < self._posledni_cas
        ):
            return self.prerus("Neplatný nebo vrácený čas.")
        self._posledni_cas = cas

        if not self._platny_lidar(cas, lidar):
            if self._posledni_scan is not None:
                return self.prerus("Výpadek nebo neplatné měření LiDARu.")
            return Povel()

        if self._posledni_scan is not None and (
            not 0 <= lidar.cas - self._posledni_scan <= self._nastaveni.limit_mereni_s
        ):
            return self.prerus("Nespojitá časová řada měření.")
        self._posledni_scan = lidar.cas
        if self._stav is Stav.CENTERING:
            return self._centruj(cas, lidar, poloha)
        if not self._platna_poloha(cas, poloha):
            return self.prerus("Výpadek nebo neplatné měření polohy při manévru.")
        if not 0 <= poloha.cas - self._posledni_poloha <= self._nastaveni.limit_mereni_s:
            return self.prerus("Nespojitá časová řada polohy při manévru.")
        self._posledni_poloha = poloha.cas
        if cas - self._zacatek_faze >= self._nastaveni.limit_faze_s:
            return self.prerus(f"Nedosažen cíl {self._stav.name} v časovém limitu.")
        return self._rid_manevr(cas, poloha)

    def _platny_lidar(self, cas, lidar):
        return (
            lidar is not None
            and 0 <= cas - lidar.cas <= self._nastaveni.limit_mereni_s
            and lidar.vlevo > 0
            and lidar.vpravo > 0
        )

    def _platna_poloha(self, cas, poloha):
        return (
            poloha is not None
            and 0 <= cas - poloha.cas <= self._nastaveni.limit_mereni_s
            and all(math.isfinite(v) for v in (poloha.x, poloha.y, poloha.yaw))
        )

    def _centruj(self, cas, lidar, poloha):
        vlevo_volno = lidar.vlevo > self._nastaveni.sirka_konce_m
        vpravo_volno = lidar.vpravo > self._nastaveni.sirka_konce_m
        if vlevo_volno and vpravo_volno:
            if self._ceka_na_radek:
                # Po otočce může být nájezdový cíl ještě před prvními
                # stromy. Další konec hledáme až po zachycení řady.
                return Povel(vx=self._nastaveni.vmax)
            if self._start_volna is None:
                self._start_volna = lidar.cas
            if lidar.cas - self._start_volna >= self._nastaveni.potvrzeni_konce_s:
                # Na hraně řádku čekáme na optickou zpětnou vazbu.
                if self._platna_poloha(cas, poloha):
                    self._posledni_poloha = poloha.cas
                    self._naplanuj_manevr(cas, poloha)
                return Povel()
            chyba = 0.0
        else:
            self._ceka_na_radek = False
            self._start_volna = None
            if vlevo_volno:
                chyba = self._nastaveni.odstup_steny_m - lidar.vpravo
            elif vpravo_volno:
                chyba = lidar.vlevo - self._nastaveni.odstup_steny_m
            else:
                chyba = lidar.vlevo - lidar.vpravo
        vy = max(-self._nastaveni.vmax, min(self._nastaveni.vmax, 0.5 * chyba))
        return Povel(vx=self._nastaveni.vmax, vy=vy)

    def _naplanuj_manevr(self, cas, poloha):
        # Všechny cíle odvodíme z jedné polohy. Chyba při dojezdu do
        # mezicíle se tak nepřenese do souřadnic dalšího cíle.
        c, s = math.cos(poloha.yaw), math.sin(poloha.yaw)
        vyjezd_x = poloha.x + c * self._nastaveni.vyjezd_m
        vyjezd_y = poloha.y + s * self._nastaveni.vyjezd_m
        bok = self._dalsi_strana * self._nastaveni.presun_m
        presun_x, presun_y = vyjezd_x - s * bok, vyjezd_y + c * bok
        otoceny_yaw = poloha.yaw + math.pi
        self._cile = {
            Stav.EXIT_FORWARD: (vyjezd_x, vyjezd_y, poloha.yaw, Stav.SHIFT_SIDE),
            Stav.SHIFT_SIDE: (presun_x, presun_y, poloha.yaw, Stav.TURN_180),
            Stav.TURN_180: (presun_x, presun_y, otoceny_yaw, Stav.ENTER_FORWARD),
            Stav.ENTER_FORWARD: (
                presun_x - c * self._nastaveni.najezd_m,
                presun_y - s * self._nastaveni.najezd_m,
                otoceny_yaw,
                Stav.CENTERING,
            ),
        }
        self._prejdi(Stav.EXIT_FORWARD, cas)

    def _prejdi(self, stav, cas):
        self._stav = stav
        self._zacatek_faze = cas
        self._v_toleranci_od = None
        if stav is Stav.CENTERING:
            self._ceka_na_radek = True
            self._start_volna = None
            self._dalsi_strana *= -1

    def _rid_manevr(self, cas, poloha):
        x, y, yaw, dalsi = self._cile[self._stav]
        dx, dy = x - poloha.x, y - poloha.y
        dyaw = yaw - poloha.yaw
        vzdalenost = math.hypot(dx, dy)
        if vzdalenost <= self._nastaveni.tolerance_m and abs(dyaw) <= self._nastaveni.tolerance_yaw:
            if self._v_toleranci_od is None:
                self._v_toleranci_od = poloha.cas
            if poloha.cas - self._v_toleranci_od >= self._nastaveni.potvrzeni_cile_s:
                self._prejdi(dalsi, cas)
            return Povel()

        self._v_toleranci_od = None
        # Chybu polohy v lokální mapě převedeme do aktuálních os dronu.
        c, s = math.cos(poloha.yaw), math.sin(poloha.yaw)
        meritko = self._nastaveni.vmax / max(self._nastaveni.vmax, vzdalenost)
        omega = max(-self._nastaveni.omega_max, min(self._nastaveni.omega_max, dyaw))
        return Povel(meritko * (c * dx + s * dy), meritko * (-s * dx + c * dy), omega)
