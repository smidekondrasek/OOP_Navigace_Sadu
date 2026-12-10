# Převod úhlového skenu LiDARu na boční vzdálenosti pro řadič.

import math

from .navigace import BocniVzdalenosti


def bocni_vzdalenosti(
    rozsahy, uhel_min, krok_uhlu, dosah_min, dosah_max, cas, natoceni=0.0,
):
    # Vybere nejbližší paprsek k ±90° v osách dronu.
    #
    # Natočení LiDARu vůči dronu je kladné doleva. Chybějící nebo
    # neplatný paprsek vrací NaN. Bezodrazový paprsek vrací známý dosah.
    #
    def vzdalenost(smer):
        if len(rozsahy) == 0:
            return math.nan
        for hodnota in (uhel_min, krok_uhlu, dosah_min, dosah_max, natoceni):
            if not math.isfinite(hodnota):
                return math.nan
        if krok_uhlu == 0:
            return math.nan
        if not 0 <= dosah_min < dosah_max:
            return math.nan
        # Vybereme ekvivalent úhlu nejblíže středu skutečného skenu.
        stred = uhel_min + (len(rozsahy) - 1) * krok_uhlu / 2
        rozdil_uhlu = smer - natoceni - stred
        uhel = stred + math.remainder(rozdil_uhlu, math.tau)
        index = round((uhel - uhel_min) / krok_uhlu)
        if not 0 <= index < len(rozsahy):
            return math.nan
        hodnota = rozsahy[index]
        if hodnota == math.inf:
            return dosah_max
        if 0 < hodnota and dosah_min <= hodnota <= dosah_max:
            return hodnota
        return math.nan

    vlevo = vzdalenost(math.pi / 2)
    vpravo = vzdalenost(-math.pi / 2)
    return BocniVzdalenosti(vlevo, vpravo, cas)
