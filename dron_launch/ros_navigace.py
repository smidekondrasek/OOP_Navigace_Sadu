# Propojení navigace s ROS 2 pro simulaci a přehrávání měření.
#
# Uzel páruje snímky kamery s měřením výšky podle časových značek,
# ze skenu vybírá vzdálenosti vlevo a vpravo a v pravidelné smyčce
# volá řadič. Publikuje diagnostický požadavek v osách dronu a stav
# automatu. Výstup sleduje simulátor nebo operátor při přehrávání.
# Centrování využívá pouze LiDAR. Chyba kamery během centrování
# obnoví odhad pro příští výjezd. Během manévru přeruší navigaci.
# Uzel dědí od Node a obsahuje řadič a odhad. Jako adaptér převádí
# zprávy ROS na objekty používané nezávislou navigací a zpět.
#

import math

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, Range
from std_msgs.msg import String

from .lidar import bocni_vzdalenosti
from .opticky_tok import KalibraceKamery, OptickyTok
from .navigace import NavigaceSadu


def _sekundy(znacka):
    return znacka.sec + znacka.nanosec * 1e-9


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
        self._kroky_od_vypisu = 20  # Výpis přibližně jednou za sekundu.
        self._ramec = self.declare_parameter("ramec_dronu", "base_link").value
        natoceni = self.declare_parameter("natoceni_lidaru_deg", 0.0).value
        self._natoceni_lidaru = math.radians(natoceni)
        self._povel_pub = self.create_publisher(TwistStamped, "~/diagnosticky_povel", 10)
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
        if not (math.isfinite(vyskomer.range)
                and 0 <= vyskomer.min_range <= vyskomer.range <= vyskomer.max_range
                and vyskomer.range > 0):
            self._chyba_vstupu("Neplatná výška nad zemí.")
            return
        try:
            obraz = self._bridge.imgmsg_to_cv2(snimek, desired_encoding="mono8")
        except CvBridgeError as chyba:
            self._chyba_vstupu(f"Neplatný obraz: {chyba}")
            return
        self._poloha = self._odhad.aktualizuj(obraz, vyskomer.range, _sekundy(snimek.header.stamp))
        if self._odhad.get_chyba():
            self._chyba_vstupu(self._odhad.get_chyba())

    def _chyba_vstupu(self, duvod):
        self._poloha = None
        if self._navigace.probiha_manevr():
            self._navigace.prerus(duvod)
        else:
            self._odhad.reset()

    def _krok(self):  # Callback pravidelného časovače.
        ted = self.get_clock().now()
        povel = self._navigace.krok(ted.nanoseconds * 1e-9, self._lidar, self._poloha)
        stav = self._navigace.get_stav()
        zmena_stavu = stav != self._stav
        if stav != self._stav:
            duvod = self._navigace.get_duvod_poruchy()
            self.get_logger().info(f"{stav}: {duvod}" if duvod else stav)
            self._stav = stav

        zprava = TwistStamped()
        zprava.header.stamp = ted.to_msg()
        zprava.header.frame_id = self._ramec
        zprava.twist.linear.x = povel.vx
        zprava.twist.linear.y = povel.vy
        zprava.twist.angular.z = povel.omega
        self._povel_pub.publish(zprava)
        self._stav_pub.publish(String(data=stav))
        self._kroky_od_vypisu += 1
        if zmena_stavu or self._kroky_od_vypisu >= 20:
            self.get_logger().info(
                f"ROS diagnostika | {stav} | vx={povel.vx:+.2f} m/s | "
                f"vy={povel.vy:+.2f} m/s | omega={povel.omega:+.2f} rad/s"
            )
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
