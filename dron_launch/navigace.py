# Řízení meandrového průjezdu dronu ovocným sadem.
#
# NavigaceSadu.krok přijímá boční vzdálenosti z LiDARu, odhad lokální
# polohy (x, y, yaw) a aktuální čas. Vrací požadovanou dopřednou, boční
# a úhlovou rychlost v souřadném systému dronu.
# Polohu ve skutečném toku dat poskytuje OptickyTok. Uzel ROS 2
# i testy s připravenými vstupy používají stejný řadič.
# Datové objekty mají vlastní konstruktor __init__. Stav automatu zůstává
# uvnitř řadiče; get_stav() jej čte, get_popis_stavu/kroku vracejí text.
#
# V řádku se dron centruje pouze podle LiDARu a polohu z kamery ignoruje.
# Po potvrzení konce řádku automat naplánuje výjezd, boční přesun, otočku o 180°
# a nájezd do sousedního řádku. Do dalšího stavu přejde, až čerstvá
# měření potvrdí polohu a natočení v toleranci. Před výjezdem čeká na
# platnou polohu. Při ztrátě polohy během manévru, ztrátě LiDARu nebo
# překročení časového limitu vrátí nulový povel a zablokuje další pohyb.
# Stejná pojistka platí při nenalezení další řady LiDARem po nájezdu.
#

import math


class Stav:
    # Pojmenované řetězcové konstanty pro stavy navigace.

    CENTERING = "CENTERING"
    EXIT_FORWARD = "EXIT_FORWARD"
    SHIFT_SIDE = "SHIFT_SIDE"
    TURN_180 = "TURN_180"
    ENTER_FORWARD = "ENTER_FORWARD"
    PORUCHA = "PORUCHA"


class Poloha:
    # Lokální x, y v metrech a spojitý yaw v radiánech, kladně doleva.

    def __init__(self, x, y, yaw, cas):  # Nastaví údaje jedné konkrétní polohy.
        self.x = x  # Argument x uloží do atributu této instance.
        self.y = y
        self.yaw = yaw
        self.cas = cas


class BocniVzdalenosti:
    # Vzdálenosti v metrech; +inf znamená platný paprsek bez odrazu.

    def __init__(self, vlevo, vpravo, cas):
        self.vlevo = vlevo
        self.vpravo = vpravo
        self.cas = cas


class Povel:
    # Rychlosti v osách dronu (x dopředu, y doleva), yaw v rad/s.

    def __init__(self, vx=0.0, vy=0.0, omega=0.0):  # Výchozí povel má všechny rychlosti nulové.
        self.vx = vx  # Rychlost dopředu v m/s.
        self.vy = vy  # Rychlost doleva v m/s.
        self.omega = omega  # Úhlová rychlost v rad/s.


class Nastaveni:
    # Parametry v metrech, radiánech a sekundách; po vytvoření se nemění.

    def __init__(
        self, vyjezd_m=3.0, presun_m=3.0, najezd_m=3.0, tolerance_m=0.15,
        tolerance_yaw=math.radians(5.0), vmax=1.0, omega_max=1.0,
        limit_mereni_s=0.4, limit_faze_s=15.0, potvrzeni_konce_s=2.0,
        potvrzeni_cile_s=0.2, sirka_konce_m=3.0, odstup_steny_m=1.5,
    ):
        self.vyjezd_m = vyjezd_m
        self.presun_m = presun_m
        self.najezd_m = najezd_m
        self.tolerance_m = tolerance_m
        self.tolerance_yaw = tolerance_yaw
        self.vmax = vmax
        self.omega_max = omega_max
        self.limit_mereni_s = limit_mereni_s
        self.limit_faze_s = limit_faze_s
        self.potvrzeni_konce_s = potvrzeni_konce_s
        self.potvrzeni_cile_s = potvrzeni_cile_s
        self.sirka_konce_m = sirka_konce_m
        self.odstup_steny_m = odstup_steny_m
        for hodnota in (
            vyjezd_m, presun_m, najezd_m, tolerance_m, tolerance_yaw,
            vmax, omega_max, limit_mereni_s, limit_faze_s,
            potvrzeni_konce_s, potvrzeni_cile_s, sirka_konce_m, odstup_steny_m,
        ):
            if not math.isfinite(hodnota) or hodnota <= 0:
                raise ValueError("Všechny parametry musejí být konečné a kladné.")
        if self.tolerance_m >= min(self.vyjezd_m, self.presun_m, self.najezd_m):
            raise ValueError("Tolerance musí být menší než délka každého přesunu.")
        if self.tolerance_yaw >= math.pi:
            raise ValueError("Úhlová tolerance musí být menší než půlotáčka.")


class NavigaceSadu:
    # Jeden krok regulace. Časy měření a volání musejí mít stejný počátek.

    def __init__(self, nastaveni=None):
        if nastaveni is None:
            nastaveni = Nastaveni()
        self._nastaveni = nastaveni
        self._stav = Stav.CENTERING
        self._duvod_poruchy = None
        self._start_volna = None
        self._posledni_scan = None
        self._posledni_cas = None
        self._posledni_poloha = None
        self._v_toleranci_od = None
        self._zacatek_faze = 0.0
        self._smer_presunu = -1  # -1 doprava, +1 doleva v osách dronu.
        self._cile = {}
        self._ceka_na_radek = False

    def get_stav(self):  # Zvenku umožní přečíst aktuální fázi.
        return self._stav

    def get_duvod_poruchy(self):  # Vrátí důvod přerušení nebo None.
        return self._duvod_poruchy

    def probiha_manevr(self):  # Určí, zda je nutná poloha z kamery.
        return self._stav in (
            Stav.EXIT_FORWARD, Stav.SHIFT_SIDE, Stav.TURN_180, Stav.ENTER_FORWARD,
        )

    def prerus(self, duvod):
        # Zablokuje další pohyb. Opětovný start vyžaduje novou instanci.
        self._stav = Stav.PORUCHA
        self._duvod_poruchy = duvod
        return Povel()

    def krok(self, cas, lidar, poloha):  # Jeden krok řízení vrátí nový Povel.
        # 1. Porucha zůstává zablokovaná i po obnovení měření.
        if self._stav == Stav.PORUCHA:
            return Povel()

        # 2. Čas musí být konečný a nesmí se vracet.
        if not math.isfinite(cas):
            return self.prerus("Neplatný nebo vrácený čas.")
        if self._posledni_cas is not None:
            if cas < self._posledni_cas:
                return self.prerus("Neplatný nebo vrácený čas.")
        self._posledni_cas = cas

        # 3. LiDAR potřebujeme při každém kroku řízení.
        if not self._platny_lidar(cas, lidar):
            if self._posledni_scan is not None:
                return self.prerus("Výpadek nebo neplatné měření LiDARu.")
            return Povel()

        if self._posledni_scan is not None:
            interval = lidar.cas - self._posledni_scan
            if not 0 <= interval <= self._nastaveni.limit_mereni_s:
                return self.prerus("Nespojitá časová řada měření.")
        self._posledni_scan = lidar.cas

        # 4. Mezi stromy použijeme centrování podle LiDARu.
        if self._stav == Stav.CENTERING:
            return self._centruj(cas, lidar, poloha)

        # 5. Koncový manévr navíc vyžaduje polohu z kamery.
        if not self._platna_poloha(cas, poloha):
            return self.prerus(
                "Výpadek nebo neplatné měření polohy při manévru."
            )
        interval = poloha.cas - self._posledni_poloha
        if not 0 <= interval <= self._nastaveni.limit_mereni_s:
            return self.prerus("Nespojitá časová řada polohy při manévru.")
        self._posledni_poloha = poloha.cas

        # 6. Limit přeruší neúspěšný manévr; nepotvrzuje dosažení cíle.
        doba_faze = cas - self._zacatek_faze
        if doba_faze >= self._nastaveni.limit_faze_s:
            return self.prerus(f"Nedosažen cíl {self._stav} v časovém limitu.")
        return self._rid_manevr(cas, poloha)

    def _platny_lidar(self, cas, lidar):  # Ověří čerstvost a boční vzdálenosti.
        if lidar is None:
            return False
        stari = cas - lidar.cas
        if not 0 <= stari <= self._nastaveni.limit_mereni_s:
            return False
        if not lidar.vlevo > 0:
            return False
        if not lidar.vpravo > 0:
            return False
        return True

    def _platna_poloha(self, cas, poloha):  # Ověří čerstvost a konečné souřadnice.
        if poloha is None:
            return False
        stari = cas - poloha.cas
        if not 0 <= stari <= self._nastaveni.limit_mereni_s:
            return False
        if not math.isfinite(poloha.x):
            return False
        if not math.isfinite(poloha.y):
            return False
        if not math.isfinite(poloha.yaw):
            return False
        return True

    def _centruj(self, cas, lidar, poloha):  # Mezi stromy koriguje polohu LiDARem.
        vlevo_volno = lidar.vlevo > self._nastaveni.sirka_konce_m
        vpravo_volno = lidar.vpravo > self._nastaveni.sirka_konce_m
        if vlevo_volno and vpravo_volno:
            if self._ceka_na_radek:
                # Po otočce může být nájezdový cíl ještě před prvními
                # stromy. Další konec hledáme až po zachycení řady.
                # Pokud řadu nenajdeme, neletíme dál bez omezení.
                if cas - self._zacatek_faze >= self._nastaveni.limit_faze_s:
                    return self.prerus(
                        "LiDAR po nájezdu nenalezl další řádek "
                        "v časovém limitu."
                    )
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
        vy = 0.5 * chyba
        vy = min(self._nastaveni.vmax, vy)
        vy = max(-self._nastaveni.vmax, vy)
        return Povel(vx=self._nastaveni.vmax, vy=vy)

    def _naplanuj_manevr(self, cas, poloha):  # Odvodí cíle z jedné výchozí polohy.
        # Všechny cíle odvodíme z jedné polohy. Chyba při dojezdu do
        # mezicíle se tak nepřenese do souřadnic dalšího cíle.
        c = math.cos(poloha.yaw)
        s = math.sin(poloha.yaw)
        vyjezd_x = poloha.x + c * self._nastaveni.vyjezd_m
        vyjezd_y = poloha.y + s * self._nastaveni.vyjezd_m
        bok = self._smer_presunu * self._nastaveni.presun_m
        presun_x = vyjezd_x - s * bok
        presun_y = vyjezd_y + c * bok
        otoceny_yaw = poloha.yaw + math.pi
        najezd_x = presun_x - c * self._nastaveni.najezd_m
        najezd_y = presun_y - s * self._nastaveni.najezd_m
        self._cile = {
            Stav.EXIT_FORWARD: (vyjezd_x, vyjezd_y, poloha.yaw, Stav.SHIFT_SIDE),
            Stav.SHIFT_SIDE: (presun_x, presun_y, poloha.yaw, Stav.TURN_180),
            Stav.TURN_180: (presun_x, presun_y, otoceny_yaw, Stav.ENTER_FORWARD),
            Stav.ENTER_FORWARD: (najezd_x, najezd_y, otoceny_yaw, Stav.CENTERING),
        }
        self._prejdi(Stav.EXIT_FORWARD, cas)

    def _prejdi(self, stav, cas):  # Změní fázi a obnoví její časové údaje.
        self._stav = stav
        self._zacatek_faze = cas
        self._v_toleranci_od = None
        if stav == Stav.CENTERING:
            self._ceka_na_radek = True
            self._start_volna = None
            self._smer_presunu *= -1

    def _rid_manevr(self, cas, poloha):  # Řídí rychlosti podle chyby cíle.
        x, y, yaw, dalsi = self._cile[self._stav]
        dx = x - poloha.x
        dy = y - poloha.y
        dyaw = yaw - poloha.yaw
        vzdalenost = math.hypot(dx, dy)
        poloha_dosazena = vzdalenost <= self._nastaveni.tolerance_m
        smer_dosazen = abs(dyaw) <= self._nastaveni.tolerance_yaw
        if poloha_dosazena and smer_dosazen:
            if self._v_toleranci_od is None:
                self._v_toleranci_od = poloha.cas
            if poloha.cas - self._v_toleranci_od >= self._nastaveni.potvrzeni_cile_s:
                self._prejdi(dalsi, cas)
            return Povel()

        self._v_toleranci_od = None
        # Chybu polohy v lokální mapě převedeme do aktuálních os dronu.
        c = math.cos(poloha.yaw)
        s = math.sin(poloha.yaw)
        chyba_dopredu = c * dx + s * dy
        chyba_doleva = -s * dx + c * dy

        delitel = max(self._nastaveni.vmax, vzdalenost)
        meritko = self._nastaveni.vmax / delitel
        vx = meritko * chyba_dopredu
        vy = meritko * chyba_doleva

        omega = min(self._nastaveni.omega_max, dyaw)
        omega = max(-self._nastaveni.omega_max, omega)
        return Povel(vx, vy, omega)

    def get_popis_stavu(self):  # Text pro člověka; stav ani povely nemění.
        if self._stav == Stav.PORUCHA:
            return (
                f"PORUCHA: {self._duvod_poruchy} "
                "Požadované rychlosti jsou nulové."
            )
        if self._stav == Stav.CENTERING:
            if self._posledni_scan is None:
                return "Čekám na platný sken LiDARu."
            if self._ceka_na_radek:
                return (
                    "Cíl nájezdu potvrzen, "
                    "čekám na zachycení další řady LiDARem."
                )
            if self._start_volna is not None:
                if self._posledni_scan - self._start_volna >= self._nastaveni.potvrzeni_konce_s:
                    return (
                        "Konec řady potvrzen, "
                        "čekám na platný odhad polohy z kamery."
                    )
                return "Ověřuji konec řady pomocí LiDARu."
            return "Průlet řadou, centrování podle LiDARu."
        popisy = {
            Stav.EXIT_FORWARD: "Konec řady potvrzen, zahajuji výjezd.",
            Stav.SHIFT_SIDE: (
                "Cíl výjezdu potvrzen, "
                "zahajuji přesun do sousední řady."
            ),
            Stav.TURN_180: "Cíl bočního přesunu potvrzen, zahajuji otočku o 180°.",
            Stav.ENTER_FORWARD: "Cíl otočky potvrzen, najíždím do další řady.",
        }
        return popisy[self._stav]

    HLAVICKA_PRUBEHU = "Čas [s] | Zbývá [m] | vx [m/s] | vy [m/s] | ω [rad/s]"

    def get_popis_cile(self):
        # Cíl i odhad kamery používají stejnou lokální mapu.
        if not self.probiha_manevr():
            return None
        x, y, yaw, dalsi = self._cile[self._stav]
        smer = math.degrees(yaw)
        return f"Cíl v mapě: x={x:.2f} m, y={y:.2f} m, směr={smer:.1f}°"

    def get_radek_prubehu(self, cas, poloha, povel):
        # Rychlosti jsou požadavek řadiče, nikoli měření skutečného letu.
        if not self.probiha_manevr():
            return None
        mereni = "       --"
        if self._platna_poloha(cas, poloha):
            x, y, yaw, dalsi = self._cile[self._stav]
            vzdalenost = math.hypot(x - poloha.x, y - poloha.y)
            mereni = f"{vzdalenost:9.2f}"
        cas_text = f"{cas:7.1f}"
        vx_text = f"{povel.vx:+8.2f}"
        vy_text = f"{povel.vy:+8.2f}"
        omega_text = f"{povel.omega:+9.2f}"
        return f"{cas_text} | {mereni} | {vx_text} | {vy_text} | {omega_text}"

    def get_popis_kroku(self, cas, lidar, poloha, povel):
        # Sestaví výpis z názvu stavu, měření a požadovaného pohybu.
        nazvy = {
            Stav.CENTERING: "Průlet řadou", Stav.EXIT_FORWARD: "Výjezd",
            Stav.SHIFT_SIDE: "Boční přesun", Stav.TURN_180: "Otočka",
            Stav.ENTER_FORWARD: "Nájezd", Stav.PORUCHA: "Porucha",
        }
        mereni = self._popis_mereni(cas, lidar, poloha)
        pohyb = self._popis_pohybu(povel)
        return f"{cas:5.1f} s | {nazvy[self._stav]} | {mereni} | {pohyb}"

    def _popis_mereni(self, cas, lidar, poloha):
        # Zbývající vzdálenost je vzdálenost od odhadu k cíli.
        mereni = "Zbývající vzdálenost neurčena."
        if self.probiha_manevr():
            if self._platna_poloha(cas, poloha):
                x, y, yaw, dalsi = self._cile[self._stav]
                vzdalenost = math.hypot(x - poloha.x, y - poloha.y)
                chyba_uhlu = math.degrees(yaw - poloha.yaw)
                if abs(chyba_uhlu) < 0.05:
                    chyba_uhlu = 0.0  # Pouze zaokrouhlení výpisu, regulace se nemění.
                odhad = f"odhad=({poloha.x:.2f}, {poloha.y:.2f}) m"
                cil = f"do cíle={vzdalenost:.2f} m"
                smer = f"chyba směru={chyba_uhlu:+.1f}°"
                mereni = f"{odhad} | {cil} | {smer}"
            else:
                mereni = (
                    "Odhad polohy není platný, "
                    "vzdálenost do cíle nelze určit."
                )
        elif self._stav == Stav.CENTERING:
            if self._platny_lidar(cas, lidar):
                vlevo = "volno"
                if not math.isinf(lidar.vlevo):
                    vlevo = f"{lidar.vlevo:.2f} m"
                vpravo = "volno"
                if not math.isinf(lidar.vpravo):
                    vpravo = f"{lidar.vpravo:.2f} m"
                mereni = f"LiDAR vlevo={vlevo}, vpravo={vpravo}"
            else:
                mereni = "Čekám na platné měření LiDARu."
        return mereni

    def _popis_pohybu(self, povel):
        # Pouze popisuje povel, žádnou jeho hodnotu nemění.
        if povel.vx == 0 and povel.vy == 0 and povel.omega == 0:
            return "povel: zastavit (všechny rychlosti 0)"

        smer_x = "vpřed"
        if not povel.vx >= 0:
            smer_x = "vzad"
        smer_y = "vlevo"
        if not povel.vy >= 0:
            smer_y = "vpravo"
        smer_otaceni = "vlevo"
        if not povel.omega >= 0:
            smer_otaceni = "vpravo"

        otaceni = "otáčení 0.0°/s"
        rychlost_otaceni = abs(math.degrees(povel.omega))
        if rychlost_otaceni >= 0.05:
            otaceni = f"otáčení {smer_otaceni} {rychlost_otaceni:.1f}°/s"

        dopredu = f"{smer_x} {abs(povel.vx):.2f} m/s"
        do_strany = f"{smer_y} {abs(povel.vy):.2f} m/s"
        return f"povel: {dopredu}, {do_strany}, {otaceni}"
