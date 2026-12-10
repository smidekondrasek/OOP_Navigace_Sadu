# Propojení navigace s ROS 2 a volitelně s ArduCopterem v GUIDED.
#
# Uzel páruje snímky kamery s měřením výšky podle časových značek,
# ze skenu vybírá vzdálenosti vlevo a vpravo a v pravidelné smyčce
# volá řadič. Publikuje diagnostický požadavek v osách dronu a stav
# automatu. S povolit_guided=true předává rychlosti také MAVROSu.
# FC musí být připojený, odjištěný, v GUIDED a poskytovat čerstvou
# lokální polohu. Program neodjišťuje motory, nevzlétá ani nemění režim.
# Při ztrátě podmínek po zahájení řízení se navigace zablokuje poruchou.
# Centrování využívá pouze LiDAR. Chyba kamery během centrování
# obnoví odhad pro příští výjezd. Během manévru přeruší navigaci.
# Uzel dědí od Node a obsahuje řadič a odhad. Jako adaptér převádí
# zprávy ROS na objekty používané nezávislou navigací a zpět.
# Potomci VystupPovelu přepisují vytvor_zpravu; společná metoda odesli
# tak polymorfně odešle diagnostiku nebo rychlostní povel pro MAVROS.
#

import math

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, Range
from std_msgs.msg import String

from .lidar import bocni_vzdalenosti
from .opticky_tok import KalibraceKamery, OptickyTok
from .navigace import NavigaceSadu, Povel


def _sekundy(znacka):
    return znacka.sec + znacka.nanosec * 1e-9


class VystupPovelu:
    # Společné odeslání; konkrétní podobu zprávy určí potomek.

    def __init__(self, uzel, typ_zpravy, tema, ramec):
        self._publisher = uzel.create_publisher(typ_zpravy, tema, 10)
        self._ramec = ramec

    def vytvor_zpravu(self, povel):
        raise NotImplementedError("Podobu zprávy musí určit potomek.")

    def odesli(self, povel, ted):
        zprava = self.vytvor_zpravu(povel)  # Volá implementaci konkrétního potomka.
        zprava.header.stamp = ted.to_msg()
        zprava.header.frame_id = self._ramec
        self._publisher.publish(zprava)


class DiagnostickyVystup(VystupPovelu):
    def __init__(self, uzel, ramec):
        super().__init__(uzel, TwistStamped, "~/diagnosticky_povel", ramec)

    def vytvor_zpravu(self, povel):  # Přepsaná metoda pro diagnostiku.
        zprava = TwistStamped()
        zprava.twist.linear.x = povel.vx
        zprava.twist.linear.y = povel.vy
        zprava.twist.angular.z = povel.omega
        return zprava


class GuidedVystup(VystupPovelu):
    def __init__(self, uzel):
        super().__init__(
            uzel, PositionTarget, "/mavros/setpoint_raw/local", "base_link",
        )

    def vytvor_zpravu(self, povel):  # Přepsaná metoda pro MAVROS GUIDED.
        zprava = PositionTarget()
        zprava.coordinate_frame = PositionTarget.FRAME_BODY_NED
        # Aktivní jsou všechny tři rychlosti a yaw_rate.
        zprava.type_mask = (
            PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW
        )
        # ROS osy FLU převede na FRD/NED až MAVROS.
        zprava.velocity.x = povel.vx
        zprava.velocity.y = povel.vy
        zprava.velocity.z = 0.0
        zprava.yaw_rate = povel.omega
        return zprava


class UzelNavigaceSadu(Node):  # Náš uzel dědí komunikační možnosti ROS Node.
    def __init__(self):
        super().__init__("navigace_sadu")  # Inicializace knihovního předka.
        # Záporná výchozí ohniska vyžadují explicitní kalibraci kamery.
        fx = self.declare_parameter("fx", -1.0).value
        fy = self.declare_parameter("fy", -1.0).value
        cx = self.declare_parameter("cx", -1.0).value
        cy = self.declare_parameter("cy", -1.0).value
        kalibrace = KalibraceKamery(fx, fy, cx, cy)
        self._odhad = OptickyTok(kalibrace)
        self._navigace = NavigaceSadu()
        self._bridge = CvBridge()
        self._poloha = None
        self._lidar = None
        self._stav = None
        self._posledni_popis = None
        self._podrobny_vypis = self.declare_parameter("podrobny_vypis", False).value
        self._kroky_od_vypisu = 20  # Výpis přibližně jednou za sekundu.
        self._povolit_guided = self.declare_parameter("povolit_guided", False).value
        self._fc = None
        self._cas_fc = None
        self._cas_polohy_fc = None
        self._ridim_fc = False
        self._blokace_fc = ""
        if self._povolit_guided:
            self._guided_vystup = GuidedVystup(self)
            self._fc_sub = self.create_subscription(
                State, "/mavros/state", self._stav_fc, 10,
            )
            self._pose_sub = self.create_subscription(
                PoseStamped, "/mavros/local_position/pose",
                self._poloha_fc, qos_profile_sensor_data,
            )
        self._ramec = self.declare_parameter("ramec_dronu", "base_link").value
        natoceni = self.declare_parameter("natoceni_lidaru_deg", 0.0).value
        self._natoceni_lidaru = math.radians(natoceni)
        self._diagnosticky_vystup = DiagnostickyVystup(self, self._ramec)
        self._stav_pub = self.create_publisher(String, "~/stav", 10)
        self._scan_sub = self.create_subscription(
            LaserScan, "/scan", self._scan, qos_profile_sensor_data,
        )
        self._kamera_sub = Subscriber(
            self, Image, "/kamera_dolu/image_rect", qos_profile=qos_profile_sensor_data,
        )
        self._vyska_sub = Subscriber(
            self, Range, "/vyska_nad_zemi", qos_profile=qos_profile_sensor_data,
        )
        self._synchronizace = ApproximateTimeSynchronizer(
            [self._kamera_sub, self._vyska_sub], queue_size=10, slop=0.05,
        )
        self._synchronizace.registerCallback(self._snimek)
        self._timer = self.create_timer(0.05, self._krok)

    def _scan(self, msg):  # Callback po přijetí skenu LiDARu.
        self._lidar = bocni_vzdalenosti(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            msg.range_max, _sekundy(msg.header.stamp), self._natoceni_lidaru,
        )

    def _snimek(self, snimek, vyskomer):  # Callback spárovaného obrazu a výšky.
        vyska = vyskomer.range
        if not math.isfinite(vyska):
            self._chyba_vstupu("Neplatná výška nad zemí.")
            return
        v_dosahu = 0 <= vyskomer.min_range <= vyska <= vyskomer.max_range
        if not v_dosahu or not vyska > 0:
            self._chyba_vstupu("Neplatná výška nad zemí.")
            return
        try:
            obraz = self._bridge.imgmsg_to_cv2(snimek, desired_encoding="mono8")
        except CvBridgeError as chyba:
            self._chyba_vstupu(f"Neplatný obraz: {chyba}")
            return
        cas_snimku = _sekundy(snimek.header.stamp)
        self._poloha = self._odhad.aktualizuj(obraz, vyska, cas_snimku)
        if self._odhad.get_chyba():
            self._chyba_vstupu(self._odhad.get_chyba())

    def _chyba_vstupu(self, duvod):
        self._poloha = None
        if self._navigace.probiha_manevr():
            self._navigace.prerus(duvod)
        else:
            self._odhad.reset()

    def _stav_fc(self, zprava):  # Heartbeat z FC přes MAVROS.
        self._fc = zprava
        self._cas_fc = self.get_clock().now().nanoseconds * 1e-9

    def _poloha_fc(self, zprava):  # Odhad FC je oddělený od polohy pro manévr.
        p = zprava.pose.position
        self._cas_polohy_fc = None
        if not math.isfinite(p.x):
            return
        if not math.isfinite(p.y):
            return
        if not math.isfinite(p.z):
            return
        self._cas_polohy_fc = _sekundy(zprava.header.stamp)

    def _spojeni_guided(self, cas):
        if self._fc is None or self._cas_fc is None:
            return False
        stari = cas - self._cas_fc
        if not 0 <= stari <= 2.5:
            return False
        if not self._fc.connected:
            return False
        if not self._fc.armed:
            return False
        return self._fc.mode == "GUIDED"

    def _duvod_blokace_guided(self, cas):
        if not self._spojeni_guided(cas):
            return "Čekám na připojený a odjištěný FC v režimu GUIDED."
        if self._cas_polohy_fc is not None:
            stari = cas - self._cas_polohy_fc
            if 0 <= stari <= 0.5:
                return ""
        return "Chybí čerstvá lokální poloha FC; ověř EKF a telemetrii."

    def _krok(self):  # Callback pravidelného časovače.
        ted = self.get_clock().now()
        cas = ted.nanoseconds * 1e-9
        self._blokace_fc = ""
        if self._povolit_guided:
            self._blokace_fc = self._duvod_blokace_guided(cas)
        if self._blokace_fc:
            if self._ridim_fc:
                self._navigace.prerus(self._blokace_fc)
            povel = Povel()  # Před připravením FC neposouváme stavový automat.
        else:
            self._ridim_fc = self._povolit_guided
            povel = self._navigace.krok(cas, self._lidar, self._poloha)
        stav = self._navigace.get_stav()
        self._stav = stav
        popis = self._navigace.get_popis_stavu()
        if self._blokace_fc and not self._navigace.get_duvod_poruchy():
            popis = self._blokace_fc
        zmena_popisu = popis != self._posledni_popis
        if zmena_popisu:
            self.get_logger().info(f"UDÁLOST: {popis}")
            if self._navigace.probiha_manevr() and not self._podrobny_vypis:
                self.get_logger().info(self._navigace.get_popis_cile())
                self.get_logger().info(
                    "Požadované rychlosti: "
                    "+vx vpřed, +vy vlevo, +ω vlevo; vz=0."
                )
                self.get_logger().info(self._navigace.HLAVICKA_PRUBEHU)
            self._posledni_popis = popis

        self._diagnosticky_vystup.odesli(povel, ted)
        self._stav_pub.publish(String(data=stav))
        # Při poruše odhadu posíláme nulu; při převzetí pilotem již do FC nevstupujeme.
        odeslat_fc = self._povolit_guided and self._spojeni_guided(cas)
        if odeslat_fc:
            self._guided_vystup.odesli(povel, ted)
        self._kroky_od_vypisu += 1
        if zmena_popisu or self._kroky_od_vypisu >= 20:
            vystup = "ROS diagnostika"
            if self._povolit_guided:
                vystup = "GUIDED čekání"
                if odeslat_fc:
                    vystup = "Povel předán MAVROSu"
            radek = self._navigace.get_radek_prubehu(cas, self._poloha, povel)
            if self._podrobny_vypis:
                radek = self._navigace.get_popis_kroku(
                    cas, self._lidar, self._poloha, povel,
                )
            if radek is not None:
                self.get_logger().info(f"{vystup} | {radek}")
            self._kroky_od_vypisu = 0


def main():
    rclpy.init()
    uzel = None
    try:
        uzel = UzelNavigaceSadu()
        rclpy.spin(uzel)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if uzel is not None:
            uzel.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
