import math

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseStamped, PoseArray
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from tf2_geometry_msgs import do_transform_pose
from rclpy.node import Node
from rclpy.logging import get_logger
from rclpy.time import Time
import time
import tf_transformations
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
from datetime import datetime
import threading

# 介面（demo_ui）按「停止」時會設定這個旗標。所有迴圈都會檢查它：停車、取消 Nav2、結束任務。
STOP_REQUESTED = threading.Event()


def _running():
    return rclpy.ok() and not STOP_REQUESTED.is_set()

# Use ROS2 to navigate through poses and publish the robot's pose in the map frame. The code defines a `PosePublisher` class that updates and retrieves the robot's pose, a `wait_for_task` function to monitor navigation tasks, and a `LocalizationNode` class that listens for transforms and combines them to determine the robot's pose in the map frame. The `main` function initializes ROS2, sets up navigation goals based on an experiment type, and executes the navigation tasks while logging feedback.
class PosePublisher(Node):

    def __init__(self, tf_buffer, tf_listener):
        super().__init__('pose_publisher')
        self.tf_buffer = tf_buffer
        self.tf_listener = tf_listener
        self.pose = None

    def update_pose(self, trans):
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = 'map'
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.pose.position.x = trans.transform.translation.x
        pose_msg.pose.position.y = trans.transform.translation.y
        pose_msg.pose.position.z = trans.transform.translation.z
        pose_msg.pose.orientation = trans.transform.rotation
        self.pose = pose_msg

    def get_pose(self):
        return self.pose

# def wait_for_task(navigator, timeout_s=180.0):
#     start = navigator.get_clock().now()
#     i = 0
    
#     while not navigator.isTaskComplete():
#         i += 1
#         feedback = navigator.getFeedback()
#         if feedback is not None:
#             # 顯示資訊 (每 5 次顯示一次)
#             if i % 5 == 0:
#                 print("----- NAV FEEDBACK -----")
#                 print("Elapsed:", (navigator.get_clock().now() - start).nanoseconds / 1e9, "s")
#                 try:
#                     print("Distance remaining:", feedback.distance_remaining)
#                 except AttributeError:
#                     print("No distance_remaining in feedback")
#                 print("Navigation time:", feedback.navigation_time.sec, "s")
#                 if hasattr(feedback, "current_pose"):
#                     cp = feedback.current_pose.pose.position
#                     print(f"Current pose: x={cp.x:.3f}, y={cp.y:.3f}")
#                 if hasattr(feedback, "current_behavior_tree"):
#                     print("BT:", feedback.current_behavior_tree)

#         rclpy.spin_once(navigator, timeout_sec=0.2)
        
#     # Add this line to correctly pass the result back to the main loop
#     return navigator.getResult()


def wait_for_task(navigator, timeout_s=80.0):
    start = navigator.get_clock().now()
    i = 0
    
    while not navigator.isTaskComplete():
        # 1. 取得當前經過的時間
        now = navigator.get_clock().now()
        elapsed_time = (now - start).nanoseconds / 1e9
        
        # 2. 檢查是否超時
        if elapsed_time > timeout_s:
            print(f"\n[強制完成] 導航時間已達 {elapsed_time:.1f} 秒，超過設定的 timeout ({timeout_s}s)。")
            print("視為任務已到達容許範圍，正在取消 Nav2 動作伺服器的剩餘目標...")
            # 必須呼叫 cancelTask，否則 Nav2 底層會一直卡在運算，影響下一次導航
            navigator.cancelTask()
            break
            
        i += 1
        feedback = navigator.getFeedback()
        if feedback is not None:
            # 顯示資訊 (每 5 次顯示一次)
            if i % 5 == 0:
                print("----- NAV FEEDBACK -----")
                print("Elapsed:", elapsed_time, "s")
                try:
                    print("Distance remaining:", feedback.distance_remaining)
                except AttributeError:
                    print("No distance_remaining in feedback")
                print("Navigation time:", feedback.navigation_time.sec, "s")
                if hasattr(feedback, "current_pose"):
                    cp = feedback.current_pose.pose.position
                    print(f"Current pose: x={cp.x:.3f}, y={cp.y:.3f}")
                if hasattr(feedback, "current_behavior_tree"):
                    print("BT:", feedback.current_behavior_tree)

        rclpy.spin_once(navigator, timeout_sec=0.2)
    return navigator.getResult()


def pause_navigation(t):
    time.sleep(t)


# ============================================================
# 你自己的 LocalizationNode
# ============================================================
# from your_package.localization_node import LocalizationNode
class LocalizationNode(Node):

    def __init__(self):
        super().__init__('localization_node')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.pose_publisher = PosePublisher(self.tf_buffer, self.tf_listener)

    def timer_callback(self):
        time_now = self.get_clock().now()
        seconds, nanoseconds = time_now.seconds_nanoseconds()
        target_time = Time(seconds=seconds, nanoseconds=nanoseconds) - Duration(seconds=1.0)

        map_to_odom = self.tf_buffer.lookup_transform(
            target_frame='map',
            source_frame='odom',
            time=Time(),
            timeout=Duration(seconds=2.0)
        )

        odom_to_base_link = self.tf_buffer.lookup_transform(
            target_frame='odom',
            source_frame='base_link',
            time=Time(),
            timeout=Duration(seconds=2.0)
        )

        combined_transform = self.combine_transforms(
            map_to_odom,
            odom_to_base_link
        )

        self.print_transform(combined_transform)

        if combined_transform:
            self.pose_publisher.update_pose(combined_transform)

    def combine_transforms(self, transform1, transform2):

        t1_translation = transform1.transform.translation
        t1_rotation = transform1.transform.rotation

        t2_translation = transform2.transform.translation
        t2_rotation = transform2.transform.rotation

        t1_matrix = tf_transformations.translation_matrix(
            [
                t1_translation.x,
                t1_translation.y,
                t1_translation.z
            ]
        )

        t1_rotation_matrix = tf_transformations.quaternion_matrix(
            [
                t1_rotation.x,
                t1_rotation.y,
                t1_rotation.z,
                t1_rotation.w
            ]
        )

        t1_matrix = tf_transformations.concatenate_matrices(
            t1_matrix,
            t1_rotation_matrix
        )

        t2_matrix = tf_transformations.translation_matrix(
            [
                t2_translation.x,
                t2_translation.y,
                t2_translation.z
            ]
        )

        t2_rotation_matrix = tf_transformations.quaternion_matrix(
            [
                t2_rotation.x,
                t2_rotation.y,
                t2_rotation.z,
                t2_rotation.w
            ]
        )

        t2_matrix = tf_transformations.concatenate_matrices(
            t2_matrix,
            t2_rotation_matrix
        )

        combined_matrix = tf_transformations.concatenate_matrices(
            t1_matrix,
            t2_matrix
        )

        combined_transform = transform1

        (
            combined_transform.transform.translation.x,
            combined_transform.transform.translation.y,
            combined_transform.transform.translation.z
        ) = tf_transformations.translation_from_matrix(
            combined_matrix
        )

        (
            combined_transform.transform.rotation.x,
            combined_transform.transform.rotation.y,
            combined_transform.transform.rotation.z,
            combined_transform.transform.rotation.w
        ) = tf_transformations.quaternion_from_matrix(
            combined_matrix
        )

        return combined_transform

    def print_transform(self, trans):

        translation = trans.transform.translation
        rotation = trans.transform.rotation

        rot_matrix = tf_transformations.quaternion_matrix(
            [
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w
            ]
        )

        self.get_logger().info(
            f'At time {trans.header.stamp.sec}.'
            f'{trans.header.stamp.nanosec}'
        )

        self.get_logger().info(
            f'- Translation: '
            f'[{translation.x:.3f}, '
            f'{translation.y:.3f}, '
            f'{translation.z:.3f}]'
        )

        self.get_logger().info(
            f'- Rotation: in Quaternion '
            f'[{rotation.x:.3f}, '
            f'{rotation.y:.3f}, '
            f'{rotation.z:.3f}, '
            f'{rotation.w:.3f}]'
        )

        rpy_rad = tf_transformations.euler_from_quaternion(
            [
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w
            ]
        )

        rpy_deg = [
            angle * 180.0 / 3.141592653589793
            for angle in rpy_rad
        ]

        self.get_logger().info(
            f'- Rotation: in RPY (radian) '
            f'[{rpy_rad[0]:.3f}, '
            f'{rpy_rad[1]:.3f}, '
            f'{rpy_rad[2]:.3f}]'
        )

        self.get_logger().info(
            f'- Rotation: in RPY (degree) '
            f'[{rpy_deg[0]:.3f}, '
            f'{rpy_deg[1]:.3f}, '
            f'{rpy_deg[2]:.3f}]'
        )

        self.get_logger().info('- Matrix:')

        for row in rot_matrix:
            self.get_logger().info(
                f' {row[0]:.3f} '
                f'{row[1]:.3f} '
                f'{row[2]:.3f} '
                f'{row[3]:.3f}'
            )


def create_pose(navigator, x, y, qz=0.0, qw=1.0):
    """
    建立一個 map frame 下的 PoseStamped
    """

    pose = PoseStamped()

    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()

    pose.pose.position.x = x
    pose.pose.position.y = y

    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw

    return pose


def get_yaw_from_quaternion(q):
    """將四元數轉換為 Yaw (弧度)"""
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def absolute_spin(navigator, tf_buffer, target_yaw_rad):
    """
    使用 TF2 取得絕對座標並計算所需旋轉角度
    """
    try:
        now = rclpy.time.Time()

        trans = tf_buffer.lookup_transform(
            'map',
            'base_link',
            now,
            timeout=rclpy.duration.Duration(seconds=1.0)
        )

        current_yaw = get_yaw_from_quaternion(
            trans.transform.rotation
        )

    except Exception as e:
        print(f"[Absolute Spin] 取得 TF 失敗: {e}")
        return

    diff_yaw = target_yaw_rad - current_yaw

    diff_yaw = math.atan2(
        math.sin(diff_yaw),
        math.cos(diff_yaw)
    )

    print(
        f"[Absolute Spin] "
        f"目前朝向: {math.degrees(current_yaw):.1f}° | "
        f"目標朝向: {math.degrees(target_yaw_rad):.1f}°"
    )

    print(
        f"[Absolute Spin] "
        f"正在執行精準補償旋轉: {math.degrees(diff_yaw):.1f}°"
    )

    navigator.spin(diff_yaw)

    while not navigator.isTaskComplete():
        rclpy.spin_once(navigator, timeout_sec=0.1)

def get_fresh_yaw(navigator, tf_buffer, max_tf_age_s=0.5):
    """讀取最新 TF；使用 navigator 的 ROS clock 比較時間戳。"""
    trans = tf_buffer.lookup_transform('map', 'base_link', Time())
    stamp = trans.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    age_s = (navigator.get_clock().now().nanoseconds - stamp_ns) / 1e9
    if stamp_ns <= 0 or age_s > max_tf_age_s or age_s < -0.05:
        raise ValueError(f"TF 時間戳無效或過舊: age={age_s:.3f}s")
    yaw = get_yaw_from_quaternion(trans.transform.rotation)
    if not math.isfinite(yaw):
        raise ValueError("TF yaw 不是有限數值")
    return yaw


class FrozenMapPose:
    """開始時記下一次 map→odom（AMCL 的修正），之後只用 odom 推算車子在 map 上的位置。

    原地旋轉時 AMCL 每轉約 11° 就更新一次，每次位置會跳 1～3 cm。精確靠近和補轉時如果一直用
    最新的 map 座標，目標點會跟著跳，車子就一直來回修（spin_test15 在 D 點調整了 20 秒，
    AMCL 累計跳了 0.43 m）。odom 在短距離內很準又不會跳，所以靠近時只用 odom。
    """

    def __init__(self, navigator, tf_buffer, max_tf_age_s=0.5, wait_s=2.0):
        self.navigator = navigator
        self.tf_buffer = tf_buffer
        self.max_tf_age_s = max_tf_age_s
        deadline = time.monotonic() + wait_s
        while True:
            try:
                tr = tf_buffer.lookup_transform('map', 'odom', Time())
                break
            except Exception:
                if time.monotonic() >= deadline:
                    raise
                rclpy.spin_once(navigator, timeout_sec=0.05)
        t = tr.transform.translation
        self.ox, self.oy = t.x, t.y
        self.oyaw = get_yaw_from_quaternion(tr.transform.rotation)
        # 修正的目標值；pose() 會讓 (ox, oy, oyaw) 在 _dur 秒內平順地移到目標，不是瞬間跳過去
        self.tx, self.ty, self.tyaw = self.ox, self.oy, self.oyaw
        self._sx, self._sy, self._syaw = self.ox, self.oy, self.oyaw
        self._t0, self._dur = time.monotonic(), 0.0

    def set_target(self, ox, oy, oyaw, duration=0.0):
        """設定新的 map→odom。duration > 0 時在這段時間內平順地過渡（位置和角度用同一個比例）。"""
        self._blend()
        self._sx, self._sy, self._syaw = self.ox, self.oy, self.oyaw
        self.tx, self.ty, self.tyaw = ox, oy, oyaw
        self._t0, self._dur = time.monotonic(), max(0.0, duration)
        self._blend()

    def nudge_yaw(self, delta, px, py):
        """以車子目前的地圖位置 (px, py) 為中心，把整個 odom 座標系轉 delta（車子位置不變，車頭改 delta）。"""
        c, s = math.cos(delta), math.sin(delta)
        def rot(ox, oy, oyaw):
            dx, dy = ox - px, oy - py
            return px + c * dx - s * dy, py + s * dx + c * dy, oyaw + delta
        self._sx, self._sy, self._syaw = rot(self._sx, self._sy, self._syaw)
        self.tx, self.ty, self.tyaw = rot(self.tx, self.ty, self.tyaw)
        self.ox, self.oy, self.oyaw = rot(self.ox, self.oy, self.oyaw)

    def _blend(self):
        f = 1.0 if self._dur <= 0 else min(1.0, (time.monotonic() - self._t0) / self._dur)
        self.ox = self._sx + f * (self.tx - self._sx)
        self.oy = self._sy + f * (self.ty - self._sy)
        d = math.atan2(math.sin(self.tyaw - self._syaw), math.cos(self.tyaw - self._syaw))
        self.oyaw = self._syaw + f * d

    def pose(self):
        """回傳 (x, y, yaw)：用記下的 map→odom，加上最新的 odom→base_link。"""
        self._blend()
        trans = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
        stamp = trans.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_s = (self.navigator.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns <= 0 or age_s > self.max_tf_age_s or age_s < -0.05:
            raise ValueError(f"odom TF 時間戳無效或過舊: age={age_s:.3f}s")
        bx = trans.transform.translation.x
        by = trans.transform.translation.y
        byaw = get_yaw_from_quaternion(trans.transform.rotation)
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        x = self.ox + c * bx - s * by
        y = self.oy + s * bx + c * by
        yaw = math.atan2(math.sin(self.oyaw + byaw), math.cos(self.oyaw + byaw))
        return x, y, yaw


def rotate_to_yaw(
    navigator, tf_buffer, target_yaw=None, *, relative_angle_deg=None,
    timeout_s=30.0, tf_failure_timeout_s=2.0, max_tf_age_s=0.5,
):
    """旋轉完成或一般旋轉超時回傳絕對目標 yaw；TF／其他失敗回傳 None。

    絕對 target_yaw 與相對 relative_angle_deg 二擇一。相對目標在
    本函式處理 callbacks 並取得新鮮 TF 後才計算，避免 input 後使用舊姿態。
    總超時及 TF 連續失敗超時使用 monotonic clock，不受 ROS 時間暫停影響。
    """
    from geometry_msgs.msg import Twist

    # 送到 cmd_vel_nav，跟 Nav2 走同一個速度平滑器：交棒時速度能平順銜接，也不會跟平滑器搶 cmd_vel_filtered
    cmd_pub = navigator.create_publisher(Twist, '/cmd_vel_nav', 10)
    start = time.monotonic()
    tf_failure_start = None
    kp = 1.0
    max_wz = 0.5
    # Tracer 原地轉太慢會不動（實測 0.04～0.05 rad/s 幾乎不動），所以設一個最低角速度。
    # 0.15 是暫定值，要用原地旋轉測試找出實際門檻後再調整。
    min_wz = ROT_MIN_WZ
    yaw_tolerance = math.radians(2.0)

    try:
        if (target_yaw is None) == (relative_angle_deg is None):
            raise ValueError("請指定絕對 yaw 或相對角度其中一個")
        angle = target_yaw if target_yaw is not None else relative_angle_deg
        if not math.isfinite(angle):
            raise ValueError("旋轉角度必須為有限數值")
        if not all(math.isfinite(v) and v > 0 for v in (
                timeout_s, tf_failure_timeout_s, max_tf_age_s)):
            raise ValueError("超時及 TF 新鮮度門檻必須為正數")

        # 暫停量測後先處理排隊的 TF callbacks；此階段只發送停止命令。
        for _ in range(2):  # 原本 5 × 0.1 s；縮短，減少到點後的停頓
            if not _running():
                return None
            rclpy.spin_once(navigator, timeout_sec=0.05)

        # 旋轉時只用 odom 的朝向（開始時記下一次 AMCL 修正），不被 AMCL 的更新拉著跑。
        frozen = FrozenMapPose(navigator, tf_buffer, max_tf_age_s)

        while _running():
            if time.monotonic() - start >= timeout_s:
                # 原本的處理：旋轉超時即終止整個任務。
                # print(f"Rotation timeout ({timeout_s}s), stop mission")
                # return None

                # 改為停止本次旋轉並繼續任務；TF 無效仍視為失敗。
                cmd_pub.publish(Twist())
                current_yaw = frozen.pose()[2]
                if target_yaw is None:
                    print("Rotation target unavailable, stop mission")
                    return None
                error = math.atan2(
                    math.sin(target_yaw - current_yaw),
                    math.cos(target_yaw - current_yaw),
                )
                print(
                    f"Rotation timeout ({timeout_s}s), "
                    f"remaining error={math.degrees(error):.1f}°, "
                    "stop rotation and continue mission"
                )
                # 保留原定路段朝向，不將未轉完的實際朝向設為下一點目標。
                return target_yaw

            # 先更新 TF buffer，再做非阻塞查詢，避免等待 TF 時堵住 callback。
            rclpy.spin_once(navigator, timeout_sec=0.05)
            try:
                current_yaw = frozen.pose()[2]
            except Exception as exc:
                cmd_pub.publish(Twist())
                if tf_failure_start is None:
                    tf_failure_start = time.monotonic()
                    print(f"Rotation TF unavailable, stopping: {exc}")
                if time.monotonic() - tf_failure_start >= tf_failure_timeout_s:
                    print("Rotation TF recovery timeout, stop mission")
                    return None
                continue

            tf_failure_start = None
            if target_yaw is None:
                target_yaw = current_yaw + math.radians(relative_angle_deg)
            target_yaw = math.atan2(math.sin(target_yaw), math.cos(target_yaw))
            error = math.atan2(
                math.sin(target_yaw - current_yaw),
                math.cos(target_yaw - current_yaw),
            )
            print(
                f"current={math.degrees(current_yaw):.1f}°, "
                f"target={math.degrees(target_yaw):.1f}°, "
                f"error={math.degrees(error):.1f}°"
            )
            if abs(error) < yaw_tolerance:
                print("Rotation finished")
                return target_yaw

            twist = Twist()
            wz = min(max_wz, max(min_wz, kp * abs(error)))
            twist.angular.z = math.copysign(wz, error)
            cmd_pub.publish(twist)

        return None
    except Exception as exc:
        print(f"Rotation failed, stop mission: {exc}")
        return None
    finally:
        # 包含正常完成、超時、例外及 KeyboardInterrupt，皆嘗試送出零速度。
        # ROS context 若已關閉，發布可能失敗；不可讓清理錯誤蓋過原始例外。
        try:
            cmd_pub.publish(Twist())
        except Exception as exc:
            print(f"Unable to publish rotation stop: {exc}")
        finally:
            try:
                navigator.destroy_publisher(cmd_pub)
            except Exception as exc:
                print(f"Unable to destroy rotation publisher: {exc}")


def get_fresh_pose(navigator, tf_buffer, max_tf_age_s=0.5):
    """車子在 map 上的最新位置 (x, y, yaw)；odom TF 太舊就丟例外。

    不直接查 map→base_link：AMCL 發布的 map→odom 時間戳會往後加 transform_tolerance（未來的時間），
    程式剛啟動、TF 緩存還很短時，找不到跟 odom→base_link 重疊的時間，會出現 ExtrapolationException
    （spin_test20 出發前 A 點的定位修正就是這樣被略過）。所以分成 map→odom 和 odom→base_link 兩段查。
    """
    return FrozenMapPose(navigator, tf_buffer, max_tf_age_s, wait_s=0.0).pose()


def odom_pose_at(tf_buffer, stamp, earlier_s=0.0):
    """base_link 在 odom 的位置 (x, y, yaw)，取 stamp 往前 earlier_s 秒那一刻；查不到就用最新的。"""
    try:
        tr = tf_buffer.lookup_transform(
            'odom', 'base_link', Time.from_msg(stamp) - Duration(seconds=earlier_s))
    except Exception:
        tr = tf_buffer.lookup_transform('odom', 'base_link', Time())
    t = tr.transform.translation
    return t.x, t.y, get_yaw_from_quaternion(tr.transform.rotation)


def fine_approach(
    navigator, tf_buffer, target_x, target_y, *,
    pos_tol=None, timeout_s=30.0, max_tf_age_s=0.5, correct_first=False, label="",
):
    """Nav2 開到目標附近後，用慢速直接開到 (target_x, target_y)。

    RPP 是追前方一點的控制方式，很難修正最後幾公分的側向偏差，容易從目標旁邊擦過去。
    這裡改成：先原地轉向目標，再直線慢慢開過去；目標在後方就直接倒退，不整個轉身。
    距離小於 pos_tol 就停。朝向不在這裡處理，之後再用 rotate_to_yaw 轉。
    成功回傳 True；逾時或 TF 失敗回傳 False（呼叫端決定要不要繼續）。
    """
    from geometry_msgs.msg import Twist

    if pos_tol is None:
        pos_tol = FINE_POS_TOL
    # 送到 cmd_vel_nav，跟 Nav2 走同一個速度平滑器：交棒時速度能平順銜接，也不會跟平滑器搶 cmd_vel_filtered
    cmd_pub = navigator.create_publisher(Twist, '/cmd_vel_nav', 10)
    start = time.monotonic()
    try:
        # 開始時記下一次 AMCL 修正，之後只用 odom，目標點不會被 AMCL 的更新拉著跑。
        frozen = FrozenMapPose(navigator, tf_buffer, max_tf_age_s)
    except Exception as exc:
        print(f"Fine approach: 取得 map→odom 失敗: {exc}")
        navigator.destroy_publisher(cmd_pub)
        return False
    if correct_first:
        # 接近目標、車子還在慢慢前進時就先用 scan 修正位置。修正後目標大多還在前方，
        # 不用停好之後才發現目標跑到側邊、轉 90° 過去再轉回來（spin_test20 到點時轉了 200～270°）。
        relocalize(navigator, tf_buffer, label=f"{label} 接近中", frozen=frozen, moving=True)
    # 方向差在這個角度內就邊走邊轉（弧線），不停下來；超過才原地轉。
    # 原本 15° 就原地轉，交棒時常常要先停一下，感覺會頓。
    turn_enter = math.radians(60.0)    # 超過這個才改成原地轉
    turn_release = math.radians(40.0)  # 原地轉到這個角度內就恢復邊走邊轉（避免來回切換）
    driving = True
    try:
        while _running():
            if time.monotonic() - start >= timeout_s:
                print(f"Fine approach timeout ({timeout_s}s)")
                return False
            rclpy.spin_once(navigator, timeout_sec=0.05)
            try:
                x, y, yaw = frozen.pose()
            except Exception as exc:
                cmd_pub.publish(Twist())
                print(f"Fine approach TF unavailable: {exc}")
                if time.monotonic() - start >= timeout_s:
                    return False
                continue

            dx, dy = target_x - x, target_y - y
            dist = math.hypot(dx, dy)
            if dist < pos_tol:
                print(f"Fine approach done: dist={dist:.3f} m")
                return True

            bearing = math.atan2(dy, dx)
            err = math.atan2(math.sin(bearing - yaw), math.cos(bearing - yaw))
            direction = 1.0
            if abs(err) > math.pi / 2:          # 目標在後方：倒退過去
                direction = -1.0
                err = math.atan2(math.sin(err + math.pi), math.cos(err + math.pi))

            twist = Twist()
            limit = turn_enter if driving else turn_release
            if abs(err) > limit:
                # 目標在側邊：原地轉向
                driving = False
                wz = min(FINE_MAX_WZ, max(ROT_MIN_WZ, 1.0 * abs(err)))
                twist.angular.z = math.copysign(wz, err)
            else:
                # 邊走邊轉：方向差越大走越慢（乘上 cos），但不低於 Tracer 會動的速度
                driving = True
                v = min(FINE_MAX_VX, max(FINE_MIN_VX, 0.5 * dist))
                v = max(FINE_MIN_VX, v * math.cos(err))
                twist.linear.x = direction * v
                twist.angular.z = max(-FINE_MAX_WZ, min(FINE_MAX_WZ, 1.5 * err))
            print(f"fine: dist={dist:.3f} m, heading_err={math.degrees(err):.1f}°, "
                  f"v={twist.linear.x:+.3f}, wz={twist.angular.z:+.2f}")
            cmd_pub.publish(twist)
        return False
    finally:
        try:
            cmd_pub.publish(Twist())
        except Exception as exc:
            print(f"Unable to publish fine approach stop: {exc}")
        finally:
            try:
                navigator.destroy_publisher(cmd_pub)
            except Exception as exc:
                print(f"Unable to destroy fine approach publisher: {exc}")


def line_approach_cmd(ex, ey, eth, state):
    """直線進點控制器的一步。輸入是車子在「目標座標系」的誤差：
    ex：沿目標朝向的位置（還沒到是負的），ey：側向偏差（左正），eth：車頭跟目標朝向的差。
    state：dict，記住目前階段（'backup' 倒退 / 'forward' 前進）和是否在原地轉。
    回傳 (v, wz, done)。
    """
    if state.get('phase') == 'backup':
        if ex <= -state['backup_dist']:
            state['phase'] = 'forward'
        else:
            # 倒退時也順便把側向偏差修小：倒車時車頭要朝偏差的同一側偏
            th_des = max(-LINE_MAX_ANGLE / 2, min(LINE_MAX_ANGLE / 2, math.atan(LINE_K_LAT * ey)))
            herr = math.atan2(math.sin(th_des - eth), math.cos(th_des - eth))
            wz = max(-FINE_MAX_WZ, min(FINE_MAX_WZ, LINE_K_HEAD * herr))
            return -LINE_BACKUP_VX, wz, False

    remaining = -ex
    if remaining <= LINE_STOP_DIST:
        return 0.0, 0.0, True
    # 側向偏差越大，切入角越大；偏差變小時車頭自然轉回目標朝向
    th_des = -math.atan(LINE_K_LAT * ey)
    th_des = max(-LINE_MAX_ANGLE, min(LINE_MAX_ANGLE, th_des))
    herr = math.atan2(math.sin(th_des - eth), math.cos(th_des - eth))
    enter, release = math.radians(50.0), math.radians(25.0)
    if abs(herr) > (release if state.get('turning') else enter):
        # 車頭差太多（例如 Nav2 失敗後接手）：先原地轉
        state['turning'] = True
        wz = min(FINE_MAX_WZ, max(ROT_MIN_WZ, abs(herr)))
        return 0.0, math.copysign(wz, herr), False
    state['turning'] = False
    v = min(LINE_MAX_VX, max(FINE_MIN_VX, LINE_K_V * remaining + 0.02))
    v = max(FINE_MIN_VX, v * math.cos(herr))
    wz = LINE_K_HEAD * herr
    if abs(herr) > math.radians(2.0):
        wz = math.copysign(max(abs(wz), 0.06), herr)   # 太小的角速度 Tracer 不太反應
    wz = max(-FINE_MAX_WZ, min(FINE_MAX_WZ, wz))
    return v, wz, False


def line_approach(
    navigator, tf_buffer, target_x, target_y, target_yaw, *,
    label="", backup_dist=0.0, timeout_s=40.0, max_tf_age_s=0.5,
):
    """沿著「通過目標點、方向是目標朝向」的直線慢慢開到點上。

    到點時車頭已經對準目標朝向，不用停好之後再原地轉（原本 fine_approach 是先衝著目標點開，
    到了再轉，spin_test21 到點時總共轉了 80～250°）。
    接近途中用 scan 修正兩次位置（開始時、剩約 LINE_MID_CORR_DIST 時），車子不用停。
    backup_dist > 0：先沿直線倒退這麼遠再重新進點（停好後側向還差太多時用）。
    回傳 (ok, 側向殘差 m)。
    """
    from geometry_msgs.msg import Twist

    cmd_pub = navigator.create_publisher(Twist, '/cmd_vel_nav', 10)
    start = time.monotonic()
    try:
        frozen = FrozenMapPose(navigator, tf_buffer, max_tf_age_s)
    except Exception as exc:
        print(f"Line approach: 取得 map→odom 失敗: {exc}")
        navigator.destroy_publisher(cmd_pub)
        return False, 0.0
    state = {'phase': 'backup' if backup_dist > 0 else 'forward', 'backup_dist': backup_dist}
    if backup_dist <= 0:
        relocalize(navigator, tf_buffer, label=f"{label} 接近中", frozen=frozen, moving=True)
    mid_done = False
    c, s_ = math.cos(target_yaw), math.sin(target_yaw)
    ey = 0.0
    last_print = 0.0
    try:
        while _running():
            if time.monotonic() - start >= timeout_s:
                print(f"Line approach timeout ({timeout_s}s)")
                return False, ey
            rclpy.spin_once(navigator, timeout_sec=0.05)
            try:
                x, y, yaw = frozen.pose()
            except Exception as exc:
                cmd_pub.publish(Twist())
                print(f"Line approach TF unavailable: {exc}")
                continue
            dx, dy = x - target_x, y - target_y
            ex = c * dx + s_ * dy
            ey = -s_ * dx + c * dy
            eth = math.atan2(math.sin(yaw - target_yaw), math.cos(yaw - target_yaw))
            if (not mid_done and state['phase'] == 'forward'
                    and -LINE_MID_CORR_DIST <= ex < -LINE_STOP_DIST - 0.05):
                mid_done = True
                relocalize(navigator, tf_buffer, label=f"{label} 接近中 2", frozen=frozen, moving=True)
                continue
            v, wz, done = line_approach_cmd(ex, ey, eth, state)
            if done:
                print(f"Line approach done: 前後 {ex:+.3f} m, 側向 {ey:+.3f} m, 朝向差 {math.degrees(eth):+.1f}°")
                return True, ey
            twist = Twist()
            twist.linear.x = v
            twist.angular.z = wz
            cmd_pub.publish(twist)
            if time.monotonic() - last_print > 0.3:
                last_print = time.monotonic()
                print(f"line[{state['phase']}]: 剩 {-ex:.3f} m, 側向 {ey:+.3f} m, "
                      f"朝向差 {math.degrees(eth):+.1f}°, v={v:+.3f}, wz={wz:+.2f}")
        return False, ey
    finally:
        try:
            cmd_pub.publish(Twist())
        except Exception as exc:
            print(f"Unable to publish line approach stop: {exc}")
        finally:
            try:
                navigator.destroy_publisher(cmd_pub)
            except Exception as exc:
                print(f"Unable to destroy line approach publisher: {exc}")


class ObstacleWatcher:
    """收 /scan（lidar 16 線壓平、已濾掉地板），給直線行駛檢查前方有沒有障礙物。"""

    def __init__(self, node):
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        self.pts = None          # base_link 座標的點 (N×2)
        self.stamp = 0.0         # 收到的時間（monotonic）
        self._sub = node.create_subscription(LaserScan, OBST_SCAN_TOPIC, self._cb, qos_profile_sensor_data)

    def _cb(self, m):
        import numpy as np
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        r = np.asarray(m.ranges, dtype=float)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= 4.0)
        self.pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]   # /scan 的 frame 是 base_link
        self.stamp = time.monotonic()

    def nearest_ahead(self, max_x):
        """車子正前方、車寬範圍內最近的障礙物距離（從車子中心算，m）。沒有回傳 inf；scan 太舊回傳 None。"""
        if self.pts is None or time.monotonic() - self.stamp > 0.5:
            return None
        P = self.pts
        sel = (P[:, 0] > 0.0) & (P[:, 0] <= max_x) & (abs(P[:, 1]) <= OBST_HALF_WIDTH)
        return float(P[sel, 0].min()) if sel.any() else float('inf')


OBSTACLES = None   # main() / demo_ui 建立
LAST_DRIVE_FROZEN = None   # drive_straight 到點時的位置估計（行駛中用 scan 修正過，比 AMCL 準）
CREEP_MAX = 0.15           # m；前後差超過這個不微調（多半是定位錯，不是真的差這麼多）


def set_amcl_pose(navigator, tf_buffer, x, y, yaw, label=""):
    """送 /initialpose 把 AMCL 設到 (x, y, yaw)，等它套用。"""
    from geometry_msgs.msg import PoseWithCovarianceStamped
    pub = navigator.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        deadline = time.monotonic() + 1.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(navigator, timeout_sec=0.05)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = navigator.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.02 ** 2
        msg.pose.covariance[7] = 0.02 ** 2
        msg.pose.covariance[35] = math.radians(1.0) ** 2
        pub.publish(msg)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(navigator, timeout_sec=0.05)
            try:
                nx, ny, _ = get_fresh_pose(navigator, tf_buffer)
                if math.hypot(nx - x, ny - y) < 0.01:
                    return True
            except Exception:
                pass
        print(f"[{label}] AMCL 還沒套用行駛中的位置（等了 3 秒），繼續")
        return False
    finally:
        navigator.destroy_publisher(pub)


def straight_cmd(ex, ey, eth, remaining, lookahead, v_prev_cap=None):
    """直線行駛控制器的一步（pure pursuit 追直線上前方一點）。
    ex, ey：車子在「直線座標」的位置（ex 沿直線，ey 側向，左正）；eth：車頭跟直線方向的差。
    remaining：沿直線離終點還多遠。回傳 (v, wz)。"""
    # 追直線上前方 lookahead 的點（直線延伸過終點，所以快到點時車頭也會對齊直線）
    L = max(STRAIGHT_MIN_LOOKAHEAD, min(lookahead, STRAIGHT_LOOKAHEAD))
    px, py = L, -ey                          # 目標點在車子座標系：先算在直線座標再轉
    c, s = math.cos(-eth), math.sin(-eth)
    lx, ly = c * px - s * py, s * px + c * py
    d2 = lx * lx + ly * ly
    kappa = 2.0 * ly / d2 if d2 > 1e-6 else 0.0
    # 速度：最高 STRAIGHT_MAX_VX，接近終點時依減速度平順降下來（v = sqrt(2·a·d)）
    # 最後 STRAIGHT_CREEP_DIST 用最低速爬進去：Tracer 有約 0.4 s 延遲，速度太快會滑過頭
    v = min(STRAIGHT_MAX_VX, math.sqrt(2.0 * STRAIGHT_DECEL * max(remaining - STRAIGHT_CREEP_DIST, 0.0)))
    v = max(STRAIGHT_MIN_VX, v)
    if abs(eth) > math.radians(35.0):        # 車頭差很多時先放慢，邊走邊轉
        v = STRAIGHT_MIN_VX
    wz = max(-STRAIGHT_MAX_WZ, min(STRAIGHT_MAX_WZ, kappa * v))
    return v, wz


def drive_straight(navigator, tf_buffer, target_x, target_y, *, label="", timeout_s=90.0,
                   max_tf_age_s=0.5):
    """demo 用：從目前位置沿直線開到 (target_x, target_y)，到點直接停。

    前方有障礙物：減速、停下來等；擋住超過 OBST_WAIT_S 秒就回傳 blocked=True，由呼叫端改用 Nav2 繞路。

    - 整段用出發時的 map→odom（之前停著時已用 scan 修正過），途中 AMCL 的跳動不會讓車子左右晃
    - 離終點 STRAIGHT_CORR_DIST 時邊走邊用 scan 修正一次，修正量在 STRAIGHT_BLEND_S 秒內慢慢套用
    - 不倒退、不原地自旋；到點時車頭朝直線方向
    回傳 (ok, 到點時沿直線剩餘, 側向誤差, blocked)。
    """
    from geometry_msgs.msg import Twist

    cmd_pub = navigator.create_publisher(Twist, '/cmd_vel_nav', 10)
    start = time.monotonic()
    try:
        frozen = FrozenMapPose(navigator, tf_buffer, max_tf_age_s)
        sx, sy, _ = frozen.pose()
    except Exception as exc:
        print(f"Drive straight: 取得位置失敗: {exc}")
        navigator.destroy_publisher(cmd_pub)
        return False, 0.0, 0.0, False
    line_yaw = math.atan2(target_y - sy, target_x - sx)
    c, s_ = math.cos(line_yaw), math.sin(line_yaw)
    # 終點沿直線往前多算一點：到點後重新比對，每次都還差 3～4 cm 沒到（spin_test27/28 每個點都是正的）
    target_x += c * STRAIGHT_ALONG_BIAS
    target_y += s_ * STRAIGHT_ALONG_BIAS
    leg_len = math.hypot(target_x - sx, target_y - sy)
    try:
        ox0, oy0, _ = odom_pose_at(tf_buffer, navigator.get_clock().now().to_msg())
    except Exception:
        ox0 = oy0 = None
    tf_fail_since = None
    last_amcl = time.monotonic()
    blocked_since = None
    print(f"直線行駛到 {label}：距離 {leg_len:.2f} m，方向 {math.degrees(line_yaw):.1f}°")
    try:   # 把直線發布到 /plan，RViz 和 demo 介面才看得到路線
        from nav_msgs.msg import Path as PathMsg
        plan_pub = navigator.create_publisher(PathMsg, '/plan', 1)
        pm_ = PathMsg()
        pm_.header.frame_id = 'map'
        pm_.header.stamp = navigator.get_clock().now().to_msg()
        n_ = max(2, int(math.hypot(target_x - sx, target_y - sy) / 0.1) + 1)
        for i_ in range(n_):
            f_ = i_ / (n_ - 1)
            ps = PoseStamped()
            ps.header = pm_.header
            ps.pose.position.x = sx + f_ * (target_x - sx)
            ps.pose.position.y = sy + f_ * (target_y - sy)
            ps.pose.orientation.z = math.sin(line_yaw / 2.0)
            ps.pose.orientation.w = math.cos(line_yaw / 2.0)
            pm_.poses.append(ps)
        plan_pub.publish(pm_)
        rclpy.spin_once(navigator, timeout_sec=0.0)
        navigator.destroy_publisher(plan_pub)
    except Exception as exc:
        print(f"發布路線失敗（不影響行駛）: {exc}")
    corr_done = False
    corr2_done = False
    amcl_tracking = True
    ex = ey = 0.0
    last_print = 0.0
    prev_xy = None
    ey_int = 0.0
    last_int_t = None
    try:
        while _running():
            if time.monotonic() - start >= timeout_s:
                print(f"Drive straight timeout ({timeout_s}s)")
                return False, -ex, ey, False
            rclpy.spin_once(navigator, timeout_sec=0.05)
            # 一路跟著 AMCL 修正位置，但平順地套用：Tracer 的 odom 每走一段車頭會往左偏 5～11°
            # （spin_test24 只用 odom 走 B→C，偏了 0.66 m），不修正一定會偏掉；直接套用 AMCL 又會跳。
            if amcl_tracking and time.monotonic() - last_amcl >= STRAIGHT_AMCL_PERIOD:
                last_amcl = time.monotonic()
                try:
                    tr = tf_buffer.lookup_transform('map', 'odom', Time())
                    if frozen._dur <= 0 or time.monotonic() - frozen._t0 >= frozen._dur:
                        frozen.set_target(tr.transform.translation.x, tr.transform.translation.y,
                                          get_yaw_from_quaternion(tr.transform.rotation),
                                          STRAIGHT_AMCL_BLEND)
                except Exception:
                    pass
            try:
                x, y, yaw = frozen.pose()
                tf_fail_since = None
            except Exception as exc:
                cmd_pub.publish(Twist())
                if tf_fail_since is None:
                    tf_fail_since = time.monotonic()
                    print(f"Drive straight 讀不到位置，先停車: {exc}")
                if time.monotonic() - tf_fail_since > 2.0:
                    print("Drive straight 超過 2 秒讀不到位置，停止這一段")
                    return False, -ex, ey, False
                continue
            # 最後一次修正後補償 odom 車頭漂移：Tracer 直走時實際會比 odom 多往左轉，
            # 到點重新比對車頭每次都差 +2～+4°（spin_test28），不補的話最後會偏到線的左邊
            drift_comp = not amcl_tracking      # 不再跟 AMCL 後（第一次修正後）就開始補
            if drift_comp and prev_xy is not None:
                ds = math.hypot(x - prev_xy[0], y - prev_xy[1])
                if ds < 0.2:
                    frozen.nudge_yaw(math.radians(ODOM_YAW_DRIFT_DEG_PER_M) * ds, x, y)
                    x, y, yaw = frozen.pose()
            prev_xy = (x, y)
            dx, dy = x - target_x, y - target_y
            ex = c * dx + s_ * dy                # 終點前是負的
            ey = -s_ * dx + c * dy
            eth = math.atan2(math.sin(yaw - line_yaw), math.cos(yaw - line_yaw))
            remaining = -ex
            if not corr_done and remaining <= STRAIGHT_CORR_DIST:
                corr_done = True
                relocalize(navigator, tf_buffer, label=f"{label} 接近中", frozen=frozen,
                           moving=True, blend_s=STRAIGHT_BLEND_S)
                # 修正後不再跟著 AMCL：AMCL 本身有 10～15 cm 的固定偏差，跟著它最後 1.5 m 會被拉回錯的位置
                # （spin_test25 每個點到點後重新比對都差 10～19 cm）。最後這段只用 odom，誤差約 2～3 cm。
                amcl_tracking = False
                continue
            if corr_done and not corr2_done and remaining <= STRAIGHT_CORR2_DIST:
                corr2_done = True
                relocalize(navigator, tf_buffer, label=f"{label} 接近中 2", frozen=frozen,
                           moving=True, blend_s=STRAIGHT_BLEND2_S)
                continue
            if remaining <= STRAIGHT_STOP_DIST:
                # 防呆：車子實際走的距離（odom）要接近整段長度才算到點
                traveled = None
                if ox0 is not None:
                    try:
                        ox1, oy1, _ = odom_pose_at(tf_buffer, navigator.get_clock().now().to_msg())
                        traveled = math.hypot(ox1 - ox0, oy1 - oy0)
                    except Exception:
                        traveled = None
                if traveled is not None and traveled < leg_len - 0.4:
                    cmd_pub.publish(Twist())
                    print(f"Drive straight 位置不合理：判斷到點，但車子只走了 {traveled:.2f} m"
                          f"（這段 {leg_len:.2f} m）。停止這一段")
                    return False, remaining, ey, False
                print(f"到達 {label}：沿直線剩 {remaining:+.3f} m，側向 {ey:+.3f} m，"
                      f"車頭差 {math.degrees(eth):+.1f}°")
                global LAST_DRIVE_FROZEN
                LAST_DRIVE_FROZEN = frozen
                return True, remaining, ey, False
            # 側向積分：最後一段每次到點都還偏左 2～2.5 cm（spin_test29），pure pursuit 只會慢慢收，收不完
            now_ = time.monotonic()
            if corr2_done and last_int_t is not None:
                ey_int += ey * min(now_ - last_int_t, 0.2)
                ey_int = max(-STRAIGHT_LAT_I_MAX / STRAIGHT_LAT_KI, min(STRAIGHT_LAT_I_MAX / STRAIGHT_LAT_KI, ey_int))
            last_int_t = now_
            v, wz = straight_cmd(ex, ey + STRAIGHT_LAT_KI * ey_int, eth, remaining,
                                 STRAIGHT_MIN_LOOKAHEAD + STRAIGHT_LOOKAHEAD_GAIN * remaining)
            if drift_comp:
                # 前饋：Tracer 直走會自己往左偏，預先多給一點右轉（跟上面的車頭補償一致，控制器就不用一直追）
                wz -= math.radians(ODOM_YAW_DRIFT_DEG_PER_M) * v
                wz = max(-STRAIGHT_MAX_WZ, min(STRAIGHT_MAX_WZ, wz))
            # lidar 避障：只看終點之前的範圍（終點後面的牆不算）
            if OBSTACLES is not None:
                d = OBSTACLES.nearest_ahead(min(OBST_SLOW_DIST, remaining + OBST_BEYOND_GOAL))
                if d is None:
                    v = min(v, STRAIGHT_MIN_VX * 2)          # scan 太舊：先慢慢走
                elif d <= OBST_STOP_DIST:
                    cmd_pub.publish(Twist())
                    if blocked_since is None:
                        blocked_since = time.monotonic()
                        print(f"前方 {d:.2f} m 有障礙物，停下來等")
                    if time.monotonic() - blocked_since >= OBST_WAIT_S:
                        print(f"等了 {OBST_WAIT_S:.0f} 秒還擋著，改用 Nav2 繞路")
                        return False, remaining, ey, True
                    continue
                elif d < OBST_SLOW_DIST:
                    v = max(STRAIGHT_MIN_VX, v * (d - OBST_STOP_DIST) / (OBST_SLOW_DIST - OBST_STOP_DIST))
                if blocked_since is not None and (d is None or d > OBST_STOP_DIST):
                    print("障礙物清除，繼續前進")
                    blocked_since = None
            tw = Twist()
            tw.linear.x = v
            tw.angular.z = wz
            cmd_pub.publish(tw)
            if time.monotonic() - last_print > 0.5:
                last_print = time.monotonic()
                print(f"straight: 剩 {remaining:.2f} m, 側向 {ey:+.3f} m, 車頭差 {math.degrees(eth):+.1f}°, "
                      f"v={v:.2f}, wz={wz:+.2f}")
        return False, -ex, ey, False
    finally:
        try:
            cmd_pub.publish(Twist())
        except Exception:
            pass
        try:
            navigator.destroy_publisher(cmd_pub)
        except Exception:
            pass


def match_scan_to_map(dist, ox, oy, res, points, x, y, yaw, *,
                      sigma=0.05, span=0.20, step=0.02, yaw_span_deg=4.0):
    """在 (x, y, yaw) 附近搜尋 scan 跟地圖最吻合的位置。

    dist：地圖每一格到最近障礙物的距離（m）。points：scan 點，base_link 座標（N×2）。
    分數 = 每個 scan 點離地圖障礙物多近（exp(-d²/2σ²) 的平均），1 代表全部剛好落在牆上。
    先粗搜（step、1°），最佳值在搜尋邊界上就以它為中心再搜一次，最後細搜（5 mm、0.25°）。
    回傳 (best_x, best_y, best_yaw, 原位置分數, 最佳分數)。
    """
    import numpy as np
    H, W = dist.shape

    def scores(cx, cy, cyaw, dxs, dys, dyaws):
        out = np.empty((len(dyaws), len(dxs), len(dys)))
        for k, dt in enumerate(dyaws):
            c, s = math.cos(cyaw + dt), math.sin(cyaw + dt)
            rx = c * points[:, 0] - s * points[:, 1]
            ry = s * points[:, 0] + c * points[:, 1]
            i = np.floor(((cx + dxs)[:, None, None] + rx[None, None, :] - ox) / res).astype(np.int32)
            j = np.floor(((cy + dys)[None, :, None] + ry[None, None, :] - oy) / res).astype(np.int32)
            i, j = np.broadcast_arrays(i, j)
            inb = (i >= 0) & (i < W) & (j >= 0) & (j < H)
            d = np.ones(i.shape)
            d[inb] = dist[j[inb], i[inb]]
            out[k] = np.exp(-d ** 2 / (2 * sigma ** 2)).mean(axis=2)
        return out

    base = float(scores(x, y, yaw, np.zeros(1), np.zeros(1), np.zeros(1))[0, 0, 0])
    cx, cy, cyaw = x, y, yaw
    grid = np.arange(-span, span + 1e-9, step)
    yaws = np.radians(np.arange(-yaw_span_deg, yaw_span_deg + 1e-9, 1.0))
    for _ in range(2):
        sc = scores(cx, cy, cyaw, grid, grid, yaws)
        k, a, b = np.unravel_index(np.argmax(sc), sc.shape)
        cx, cy, cyaw = cx + grid[a], cy + grid[b], cyaw + yaws[k]
        on_edge = a in (0, len(grid) - 1) or b in (0, len(grid) - 1)
        if not on_edge:
            break
    fine = np.arange(-2 * step, 2 * step + 1e-9, 0.005)
    fyaw = np.radians(np.arange(-1.0, 1.0 + 1e-9, 0.25))
    sc = scores(cx, cy, cyaw, fine, fine, fyaw)
    k, a, b = np.unravel_index(np.argmax(sc), sc.shape)
    return cx + fine[a], cy + fine[b], cyaw + fyaw[k], base, float(sc[k, a, b])


class ScanMatcher:
    """收集 /map 和 lidar scan，給 relocalize() 用。

    AMCL 的位置估計會偏 8～16 cm（spin_test18 用 scan 對地圖比對量到的），而且車子停著時
    AMCL 不會更新。到點後用 scan 直接對地圖比對，找出最吻合的位置來修正 AMCL。
    """

    def __init__(self, navigator):
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        self.dist = None
        self.scans = []
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self._map_sub = navigator.create_subscription(OccupancyGrid, '/map', self._map_cb, q)
        self._scan_sub = navigator.create_subscription(
            LaserScan, RELOC_SCAN_TOPIC, self._scan_cb, qos_profile_sensor_data)

    def _map_cb(self, m):
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        self.res = m.info.resolution
        self.ox = m.info.origin.position.x
        self.oy = m.info.origin.position.y
        self.dist = distance_transform_edt(~(g >= 65)) * self.res
        print(f"ScanMatcher: 收到地圖 {m.info.width}x{m.info.height}")

    def _scan_cb(self, msg):
        self.scans.append(msg)
        if len(self.scans) > 10:
            self.scans.pop(0)


SCAN_MATCHER = None   # main() 建立


def relocalize(navigator, tf_buffer, label="", *, frozen=None, moving=False, apply=True, result=None,
               blend_s=None):
    """用 scan 對地圖比對，修正車子在地圖上的位置。回傳修正量 (m)；沒修正或失敗回傳 None。

    moving=False：車子停著。收新的 scan，修正後等 AMCL 套用完才回傳。
    moving=True ：車子還在慢慢前進（接近目標時）。直接用最近收到的 scan，每幀用它自己時間點的
                  odom 位置補償移動，不用停車。
    frozen：fine_approach 用的 FrozenMapPose。有給的話，修正結果會直接寫進去，
            fine_approach 馬上朝修正後的目標前進，不用等 AMCL。
    兩種情況都會送 /initialpose 修正 AMCL，讓下一段也用修正後的位置。
    apply=False：只計算、不修正（量測點位用）。result：dict，會填入比對結果 x, y, yaw, base, best。
    """
    import numpy as np
    from geometry_msgs.msg import PoseWithCovarianceStamped

    m = SCAN_MATCHER
    if not RELOC_ENABLED or m is None:
        return None
    deadline = time.monotonic() + 3.0
    while m.dist is None and time.monotonic() < deadline:
        rclpy.spin_once(navigator, timeout_sec=0.05)
    if m.dist is None:
        print(f"[定位修正 {label}] 沒收到地圖，略過")
        return None

    if moving:
        rclpy.spin_once(navigator, timeout_sec=0.0)
        scans = list(m.scans[-RELOC_NUM_SCANS:])
        if scans:
            st = scans[-1].header.stamp
            age = (navigator.get_clock().now().nanoseconds
                   - (st.sec * 1_000_000_000 + st.nanosec)) / 1e9
            if age > 0.5:
                print(f"[定位修正 {label}] 最新的 scan 已經 {age:.1f} 秒前，略過")
                return None
    else:
        m.scans.clear()
        deadline = time.monotonic() + 3.0
        while len(m.scans) < RELOC_NUM_SCANS and time.monotonic() < deadline:
            rclpy.spin_once(navigator, timeout_sec=0.05)
        scans = list(m.scans[:RELOC_NUM_SCANS])
    if not scans:
        print(f"[定位修正 {label}] 沒收到 scan，略過")
        return None
    ref = scans[-1].header.stamp
    try:
        rx, ry, ryaw = odom_pose_at(tf_buffer, ref, RELOC_SCAN_LATENCY)   # 參考時間點：最新一幀 scan
        if frozen is None:
            snap = FrozenMapPose(navigator, tf_buffer, wait_s=0.0)
        else:
            snap = frozen
        # 用「修正目標」當起點（前一次修正可能還在平順過渡中）
        c, s_ = math.cos(snap.tyaw), math.sin(snap.tyaw)
        x = snap.tx + c * rx - s_ * ry                       # 修正前：參考時間點的 map 位置
        y = snap.ty + s_ * rx + c * ry
        yaw = math.atan2(math.sin(snap.tyaw + ryaw), math.cos(snap.tyaw + ryaw))
        tr = tf_buffer.lookup_transform('base_link', scans[0].header.frame_id, Time())
    except Exception as exc:
        print(f"[定位修正 {label}] 讀取 TF 失敗，略過: {exc}")
        return None
    sx, sy = tr.transform.translation.x, tr.transform.translation.y
    syaw = get_yaw_from_quaternion(tr.transform.rotation)
    pts = []
    for sc in scans:
        try:
            kx, ky, kyaw = odom_pose_at(tf_buffer, sc.header.stamp, RELOC_SCAN_LATENCY)
        except Exception:
            continue
        a = sc.angle_min + np.arange(len(sc.ranges)) * sc.angle_increment
        r = np.asarray(sc.ranges, dtype=float)
        ok = np.isfinite(r) & (r >= max(sc.range_min, 0.45)) & (r <= RELOC_MAX_RANGE)
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        bx_ = sx + math.cos(syaw) * lx - math.sin(syaw) * ly      # 這一幀的 base_link 座標
        by_ = sy + math.sin(syaw) * lx + math.cos(syaw) * ly
        # 這一幀的 base_link → 參考時間點的 base_link（用 odom 補償這段時間的移動）
        dth = kyaw - ryaw
        dx0, dy0 = kx - rx, ky - ry
        ox_ = math.cos(-ryaw) * dx0 - math.sin(-ryaw) * dy0
        oy_ = math.sin(-ryaw) * dx0 + math.cos(-ryaw) * dy0
        pts.append(np.c_[ox_ + math.cos(dth) * bx_ - math.sin(dth) * by_,
                         oy_ + math.sin(dth) * bx_ + math.cos(dth) * by_])
    if not pts:
        print(f"[定位修正 {label}] scan 對不到 odom 時間，略過")
        return None
    P = np.vstack(pts)
    if len(P) > 1200:
        P = P[np.linspace(0, len(P) - 1, 1200).astype(int)]
    if len(P) < 50:
        print(f"[定位修正 {label}] scan 點太少（{len(P)}），略過")
        return None

    bx, by, byaw, base, best = match_scan_to_map(
        m.dist, m.ox, m.oy, m.res, P, x, y, yaw, sigma=RELOC_SIGMA)
    shift = math.hypot(bx - x, by - y)
    dyaw = math.degrees(math.atan2(math.sin(byaw - yaw), math.cos(byaw - yaw)))
    print(f"[定位修正 {label}] 吻合度 {base:.2f} → {best:.2f}，"
          f"位置差 {shift:.3f} m，角度差 {dyaw:+.1f}°")
    if result is not None:
        result.update(x=bx, y=by, yaw=byaw, base=base, best=best)
    if not apply:
        return None
    if moving and shift < RELOC_MOVING_MIN_XY and abs(dyaw) < RELOC_MOVING_MIN_YAW_DEG:
        print(f"[定位修正 {label}] 差距在比對雜訊範圍內，不修正")
        return None
    if best - base < RELOC_MIN_GAIN or best < RELOC_MIN_SCORE:
        print(f"[定位修正 {label}] 改善不明顯，不修正")
        return None
    confident = best >= RELOC_CONFIDENT_SCORE and best - base >= RELOC_CONFIDENT_GAIN
    if shift > (RELOC_MAX_CORR_CONFIDENT if confident else RELOC_MAX_CORR):
        print(f"[定位修正 {label}] 修正量太大（{shift:.2f} m），可能比對錯誤，不修正")
        return None

    if frozen is not None:
        # 讓 frozen 在參考時間點算出修正後的位置：新的 map→odom = 修正後位置 ∘ (odom→base_link)^-1
        nyaw = math.atan2(math.sin(byaw - ryaw), math.cos(byaw - ryaw))
        c, s_ = math.cos(nyaw), math.sin(nyaw)
        # 移動中：平順過渡，目標線不會瞬間跳（瞬間跳會讓車子左右甩，spin_test22）
        dur = max(shift / RELOC_BLEND_XY_RATE, abs(dyaw) / RELOC_BLEND_YAW_RATE_DEG) if moving else 0.0
        if moving and blend_s is not None:
            dur = max(dur, blend_s)
        frozen.set_target(bx - (c * rx - s_ * ry), by - (s_ * rx + c * ry), nyaw, dur)

    pub = navigator.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        deadline = time.monotonic() + (0.3 if moving else 1.0)
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(navigator, timeout_sec=0.05)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        # AMCL 會用 odom 把這個時間點的位置推到現在
        msg.header.stamp = (Time.from_msg(ref) - Duration(seconds=RELOC_SCAN_LATENCY)).to_msg()
        msg.pose.pose.position.x = bx
        msg.pose.pose.position.y = by
        msg.pose.pose.orientation.z = math.sin(byaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(byaw / 2.0)
        msg.pose.covariance[0] = 0.02 ** 2
        msg.pose.covariance[7] = 0.02 ** 2
        msg.pose.covariance[35] = math.radians(1.0) ** 2
        pub.publish(msg)
        if not moving:
            # 停著時等 AMCL 套用（之後 rotate_to_yaw 會重新讀 map→odom）
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                rclpy.spin_once(navigator, timeout_sec=0.05)
                try:
                    nx, ny, _ = get_fresh_pose(navigator, tf_buffer)
                    if math.hypot(nx - bx, ny - by) < 0.01:
                        break
                except Exception:
                    pass
            else:
                print(f"[定位修正 {label}] AMCL 還沒套用新位置（等了 3 秒），繼續")
    finally:
        navigator.destroy_publisher(pub)
    return shift


def wait_for_task_until_close(
    navigator,
    tf_buffer,
    goal,
    pos_tol=0.08,
    yaw_tol=math.radians(8.0),
    timeout_s=60.0
):
    import time
    import math
    import rclpy
    from nav2_simple_commander.robot_navigator import TaskResult

    start = time.time()

    while _running():

        if time.time() - start > timeout_s:
            print("Navigation timeout, cancel task")
            navigator.cancelTask()
            pause_navigation(1.0)
            return None

        if navigator.isTaskComplete():
            result = navigator.getResult()
            # 原本等 1 秒；接著馬上做精確靠近，不停頓
            return result

        try:
            trans = tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            x = trans.transform.translation.x
            y = trans.transform.translation.y
            current_yaw = get_yaw_from_quaternion(trans.transform.rotation)

            target_x = goal.pose.position.x
            target_y = goal.pose.position.y
            target_yaw = get_yaw_from_quaternion(goal.pose.orientation)

            dx = x - target_x
            dy = y - target_y
            dist = math.sqrt(dx * dx + dy * dy)

            yaw_error = target_yaw - current_yaw
            yaw_error = math.atan2(
                math.sin(yaw_error),
                math.cos(yaw_error)
            )

            print(
                f"dist_to_goal={dist:.3f} m, "
                f"yaw_error={math.degrees(yaw_error):.1f}°"
            )

            if dist < pos_tol and abs(yaw_error) < yaw_tol:
                print(
                    f"Close enough: dist={dist:.3f} m < {pos_tol:.3f} m, "
                    f"yaw_error={math.degrees(yaw_error):.1f}° < {math.degrees(yaw_tol):.1f}°, "
                    "cancel Nav2 and hand over"
                )
                navigator.cancelTask()
                # 原本等 1 秒；現在直接交給精確靠近，車子不會停頓
                return TaskResult.SUCCEEDED

        except Exception as e:
            print(f"wait close TF failed: {e}")

        rclpy.spin_once(navigator, timeout_sec=0.05)

# map frame 的固定點位，格式為 (x, y)，單位為公尺。
# D、E、F 目前僅為示範假座標，不代表實際路線幾何；實機執行前請替換。
WAYPOINTS = {
    "A": (-3.6300, 0.0830),   # 2026-11-27 spin_test31：車子擺在貼紙上用 scan 比對（原本 (-3.5211, -0.0608)，差 18 cm）
    "B": (-1.9349, -0.7592),
    "C": (2.8345, -3.1670),
    "D": (1.3065, -6.1210),  # TODO: 替換為 D 的實際座標
    "E": (-2.9595, -3.7342),  # TODO: 替換為 E 的實際座標
    "F": (-4.7877, -2.8884),  # TODO: 替換為 F 的實際座標
}

# 車頭方向的決定方式：
#   AUTO_YAW_FROM_WAYPOINTS = False：以 A 點擺車的朝向 INITIAL_YAW 為準，之後 = INITIAL_YAW + 累計的 rotate 角度（-90、180、+90）
#   AUTO_YAW_FROM_WAYPOINTS = True ：每段都朝「這段路線的方向」（從 WAYPOINTS 算）
AUTO_YAW_FROM_WAYPOINTS = False
# A 點擺車的正確朝向（度）。2026-11-27 使用者指定：車子擺在 A 時量到 -29.8°（原本 -31.0°）
INITIAL_YAW = math.radians(-29.8)

# rotate_to_yaw 的最低原地轉速（rad/s）。暫定值，待原地旋轉測試後調整。
ROT_MIN_WZ = 0.15

# 到點流程：Nav2 先開到 NAV2_CLOSE_TOL 內，再由 fine_approach 慢速開到 FINE_POS_TOL 內，最後轉到固定朝向。
NAV2_CLOSE_TOL = 1.00   # m；Nav2 開到這個距離內就交給 line_approach。留 1 m 讓車子慢慢對準（0.7 m 時修正後會左右甩）
NAV2_RESCUE_DIST = 1.30 # m；Nav2 逾時或失敗時，如果已經在這個距離內，仍改用 line_approach 靠近
FINE_POS_TOL = 0.03     # m；最後停下的位置誤差（地圖座標）
FINE_MIN_VX = 0.03      # m/s；Tracer 約 0.02 m/s 才會動
FINE_MAX_VX = 0.08      # m/s；最後一段放慢，停得比較準
FINE_MAX_WZ = 0.4       # rad/s

# demo 模式：點到點直接沿直線走（不經過 Nav2 規劃器和 RPP），接近時邊走邊修正，到點不倒退、不自旋
DEMO_STRAIGHT = True           # 改成 False 就回到 Nav2 + line_approach 的走法
STRAIGHT_MAX_VX = 0.35         # m/s（原本 0.25）
STRAIGHT_MIN_VX = 0.03         # m/s；Tracer 約 0.02 m/s 才會動
STRAIGHT_DECEL = 0.15          # m/s²；接近終點的減速度（原本 0.12）
STRAIGHT_MAX_WZ = 0.35         # rad/s
STRAIGHT_LOOKAHEAD = 0.8       # m；追直線前方多遠的點（越長越平順）
STRAIGHT_MIN_LOOKAHEAD = 0.3   # m（原本 0.5 → 0.4）；快到點時追蹤距離縮到這麼短，修正後的側向偏差才收得回來
STRAIGHT_LOOKAHEAD_GAIN = 0.6  # 追蹤距離 = MIN + GAIN × 剩餘距離（最多 STRAIGHT_LOOKAHEAD）
STRAIGHT_CREEP_DIST = 0.05     # m；最後這段用最低速爬進去
STRAIGHT_CORR_DIST = 2.2       # m（原本 1.5）；離終點這麼遠時邊走邊修正一次位置
STRAIGHT_BLEND_S = 1.0         # s（原本 1.5）；修正量在這段時間內慢慢套用（邊走邊轉彎修過去）
STRAIGHT_CORR2_DIST = 1.1      # m（原本 0.6）；再修正一次。spin_test26 在 0.6 m 才修正，剩下的距離不夠把側向偏差收回來（回程 B 停在線外 14 cm）
STRAIGHT_BLEND2_S = 0.6        # s（原本 0.8）
STRAIGHT_ALONG_BIAS = 0.035    # m；終點沿行進方向多走這麼多（補「每次都停在點前 3～4 cm」）
STRAIGHT_LAT_KI = 0.3          # 1/s；側向偏差的積分增益（只在最後一次修正後）
STRAIGHT_LAT_I_MAX = 0.03      # m；積分最多把目標線移這麼多
ODOM_YAW_DRIFT_DEG_PER_M = 2.5 # 度/m；第一次修正後（不跟 AMCL 了），每走 1 m 把車頭估計往左補這麼多
CREEP_START_TOL = 0.03         # m；停好後前後差超過這個，才沿車頭方向微調
CREEP_DONE_TOL = 0.012         # m
CREEP_VX = 0.03                # m/s
STRAIGHT_STOP_DIST = 0.012     # m；沿直線剩這麼近就停（Tracer 停下時還會滑一點）
# 直線行駛的 lidar 避障（/scan 會濾掉 0.45 m 內的點，所以停車距離要比 0.45 m 大）
OBST_SCAN_TOPIC = '/scan'
OBST_HALF_WIDTH = 0.35         # m；車寬一半 0.25 + 左右各 0.10 的餘裕
OBST_STOP_DIST = 0.70          # m（從車子中心算）；前方障礙物比這近就停下
OBST_SLOW_DIST = 1.40          # m；比這近就開始減速
OBST_BEYOND_GOAL = 0.30        # m；只看到終點後 0.3 m 為止，終點後面的牆不算障礙物
OBST_WAIT_S = 2.0              # s；停下來等這麼久還擋著，就改用 Nav2 繞路
DETOUR_HANDOFF_DIST = 0.8      # m；Nav2 繞路到離目標這麼近時，交回直線行駛
START_YAW_TOL_DEG = 15.0       # 度；出發前車頭跟第一段差超過這個才先原地轉（人擺好的朝向就照用）
ARRIVE_YAW_TOL_DEG = 2.0       # 度；到點後車頭跟固定朝向差超過這個才補轉
STRAIGHT_AMCL_PERIOD = 0.3     # s；行駛中每隔多久讀一次 AMCL 的位置
STRAIGHT_AMCL_BLEND = 1.0      # s；AMCL 的修正在這段時間內慢慢套用（不會一下跳過去）

# 直線進點（line_approach）：沿著通過目標點、方向是目標朝向的直線開進去，到點時車頭已經對好
LINE_MAX_VX = 0.25          # m/s；跟 RPP 的速度一樣，交棒時不會突然變速
LINE_K_V = 0.4              # 1/s；速度 = LINE_K_V × 剩餘距離 + 0.02（越近越慢）
LINE_K_LAT = 3.5            # 1/m；側向偏差 → 切入角（偏 5 cm 約 10°）。原本 5.0 反應太猛
LINE_K_HEAD = 1.5           # 1/s；車頭角度差 → 角速度（原本 2.0）
LINE_MAX_ANGLE = math.radians(25.0)   # 切入角上限（原本 40°）
LINE_STOP_DIST = 0.015      # m；沿直線剩這麼近就停（Tracer 停下時還會滑一點）
LINE_MID_CORR_DIST = 0.50   # m；剩這麼遠時再用 scan 修正一次
LINE_BACKUP_VX = 0.06       # m/s；重新進點時的倒退速度
LINE_BACKUP_DIST = 0.35     # m；重新進點時先倒退多遠
REAPPROACH_TOL = 0.04       # m；停好後離目標超過這個才倒退重新進點（最多一次）

# 到點後用 scan 對地圖比對，修正 AMCL 的位置（relocalize）
RELOC_ENABLED = True              # 改成 False 就停用
RELOC_SCAN_TOPIC = '/velodyne_scan'  # 跟 AMCL、建圖用的 scan 一樣
RELOC_NUM_SCANS = 3               # 用幾幀 scan 一起比對
RELOC_MAX_RANGE = 8.0             # m；太遠的點不用
RELOC_SIGMA = 0.05                # m；地圖解析度 5 cm
RELOC_MIN_GAIN = 0.02             # 吻合度至少要提升這麼多才修正
RELOC_MIN_SCORE = 0.35            # 最佳吻合度太低代表比對不可靠，不修正
RELOC_MAX_CORR = 0.30             # m；修正量超過這個就不信
RELOC_MAX_CORR_CONFIDENT = 0.50   # m；但吻合度明顯變好（最佳 ≥ 0.65 且提升 ≥ 0.15）時可以信到這麼大（spin_test26 D 0.51→0.74 差 0.39 m 被擋掉，到點差 20 cm）
RELOC_CONFIDENT_SCORE = 0.65
RELOC_CONFIDENT_GAIN = 0.15
RELOC_SCAN_LATENCY = 0.13         # s；/velodyne_scan 的時間戳比資料實際時間晚這麼多（spin_test22 量到：前後誤差 ≈ -0.128 s × 車速）
RELOC_MOVING_MIN_XY = 0.02        # m；移動中的比對雜訊約 ±2 cm、±2°，差距比這小就不修正
RELOC_MOVING_MIN_YAW_DEG = 1.5    # 度
RELOC_BLEND_XY_RATE = 0.12        # m/s（原本 0.05，13 cm 要套 2.7 秒，套完都快到點了）；移動中套用修正的速度（平順過渡）
RELOC_BLEND_YAW_RATE_DEG = 4.0    # 度/s

# (動作, 點位, 相對旋轉角度)：正值向左、負值向右，單位為度。
# A 是起點，不重複導航至 A；rotate 必須在指定點位到達後執行。
# 各路段的目標點補償 (往前 m, 往左 m)，以該段行進方向為準。
# 回程 B、A 程式判斷已經到點（誤差 2 cm 內），但實際量貼紙每次都偏同一個地方（spin_test29/30）：
#   C→B：偏左 2.4 cm、偏前 1.7 cm；B→A：偏左 1.3 cm、偏後 1.7 cm。照量到的反方向補回去。
# 量到的偏差變了就改這裡；不要補就把那一行刪掉。
# 2026-11-27 重新量了 WAYPOINTS，舊的補償不再適用，先清空：
#   ("C", "B"): (-0.017, -0.024),
#   ("B", "A"): (+0.017, -0.013),
LEG_TARGET_OFFSET = {
}

MISSIONS = {
    "1": {
        "name": "任務一 A-B-C-D-C-B-A",
        "steps": (
            ("move", "B", 0),
            ("move", "C", 0),
            ("rotate", "C", -90),
            ("move", "D", 0),
            ("rotate", "D", 180),
            ("move", "C", 0),
            ("rotate", "C", 90),
            ("move", "B", 0),
            ("move", "A", 0),
        ),
    },
    "2": {
        "name": "任務二 A-F-E-D-E-F-A",
        "steps": (
            ("rotate", "A", -90),
            ("move", "F", 0),
            ("rotate", "F", 90),
            ("move", "E", 0),
            ("move", "D", 0),
            ("rotate", "D", 180),
            ("move", "E", 0),
            ("move", "F", 0),
            ("rotate", "F", -90),
            ("move", "A", 0),
        ),
    },
}


def leg_yaw(waypoints, a, b):
    """從 a 點直線走到 b 點的方向（rad）。"""
    (ax, ay), (bx, by) = waypoints[a], waypoints[b]
    return math.atan2(by - ay, bx - ax)


def next_move_yaw(steps, i, here, waypoints):
    """steps[i] 之後第一個 move 的方向（從 here 出發）；後面沒有 move 就回傳 None。"""
    for action, point, _ in steps[i:]:
        if action == "move":
            return leg_yaw(waypoints, here, point)
    return None


def validate_waypoints(mission, waypoints):
    """在啟動導航前檢查任務所需座標。"""
    required = {"A"} | {point for _, point, _ in mission["steps"]}
    for point in sorted(required):
        coordinates = waypoints.get(point)
        if (coordinates is None or len(coordinates) != 2
                or not all(math.isfinite(value) for value in coordinates)):
            raise ValueError(f"請先設定 WAYPOINTS[{point!r}] 的實際 (x, y) 座標")


def pause_for_measurement(point):
    """在點位量測誤差，按 Enter 後才允許下一個移動或旋轉步驟。"""
    input(
        f"\n目前位於 {point}，請量測 x/y/yaw 誤差。\n"
        "若下一步需要旋轉，將於量測結束後執行。\n"
        "按 ENTER 繼續..."
    )


def creep_along(navigator, tf_buffer, target_x, target_y, heading, *, label="", timeout_s=15.0):
    """停好後沿著車頭方向直直地往前或往後微調，把前後誤差修到 CREEP_DONE_TOL 內。不轉彎、不繞出去。"""
    from geometry_msgs.msg import Twist
    cmd_pub = navigator.create_publisher(Twist, '/cmd_vel_nav', 10)
    start = time.monotonic()
    try:
        frozen = FrozenMapPose(navigator, tf_buffer)
        c, s_ = math.cos(heading), math.sin(heading)
        while _running() and time.monotonic() - start < timeout_s:
            rclpy.spin_once(navigator, timeout_sec=0.05)
            x, y, yaw = frozen.pose()
            along = c * (target_x - x) + s_ * (target_y - y)      # 正 = 目標在前方
            if abs(along) <= CREEP_DONE_TOL:
                print(f"微調完成：前後還差 {along*100:+.1f} cm")
                return True
            tw = Twist()
            tw.linear.x = math.copysign(CREEP_VX, along)
            cmd_pub.publish(tw)
        return False
    except Exception as exc:
        print(f"微調失敗: {exc}")
        return False
    finally:
        try:
            cmd_pub.publish(Twist())
        except Exception:
            pass
        try:
            navigator.destroy_publisher(cmd_pub)
        except Exception:
            pass


def detour_with_nav2(navigator, tf_buffer, x, y, yaw, label=""):
    """前方被擋住時，交給 Nav2 規劃繞過去，離目標 DETOUR_HANDOFF_DIST 內就交回直線行駛。"""
    try:
        navigator.clearGlobalCostmap()       # 只用當下 lidar 看到的障礙物規劃
    except Exception as exc:
        print(f"清空 global costmap 失敗（繼續）: {exc}")
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(navigator, timeout_sec=0.05)
    goal = create_pose(navigator, x, y, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    print(f"Nav2 繞路前往 {label}")
    navigator.goToPose(goal)
    result = wait_for_task_until_close(navigator, tf_buffer, goal, pos_tol=DETOUR_HANDOFF_DIST,
                                       yaw_tol=math.pi, timeout_s=90.0)
    if not _running():
        navigator.cancelTask()
        return False
    if result != TaskResult.SUCCEEDED:
        try:
            px, py, _ = get_fresh_pose(navigator, tf_buffer)
            if math.hypot(x - px, y - py) <= DETOUR_HANDOFF_DIST + 0.3:
                navigator.cancelTask()
                return True
        except Exception:
            pass
        print(f"Nav2 繞路失敗（{result}）")
        return False
    return True


def execute_mission(navigator, tf_buffer, mission, waypoints):
    """依序導航及原地旋轉；任一步驟失敗就停止，不跳到下一點。"""
    global LAST_DRIVE_FROZEN
    validate_waypoints(mission, waypoints)
    current_point = "A"
    # 每一段的目標朝向固定為「起始朝向 + 累計的旋轉角度」（絕對角度）。
    # 原本是用「轉完後的實際朝向」當下一段的目標，到點時多轉或少轉的誤差會一路累積
    # （spin_test11：到 D 時多轉約 15°，回程朝向偏了 33～67°）。
    # 車頭方向從 WAYPOINTS 自動算：出發、原地旋轉後都朝向下一段路線，到點時朝向這一段（或下一段）的路線方向。
    # 改了點座標就不用再手動改朝向或旋轉角度（rotate 的角度只在後面沒有路線時才用）。
    steps = list(mission["steps"])
    travel_yaw = INITIAL_YAW
    # 出發前先用 scan 對地圖修正一次：車子停著時 AMCL 不會更新，
    # 會一直停在設定檔的初始位置（spin_test18 在 A 點偏了約 16 cm）。
    relocalize(navigator, tf_buffer, label=current_point)
    # 起點也先量測，尤其任務二必須在 A 的第一次旋轉前暫停。
    if steps and steps[0][0] == "move":
        if AUTO_YAW_FROM_WAYPOINTS:
            travel_yaw = leg_yaw(waypoints, current_point, steps[0][1])
        try:
            px0, py0, pyaw0 = get_fresh_pose(navigator, tf_buffer)
            ax0, ay0 = waypoints[current_point]
            print(f"出發位置離 {current_point} {math.hypot(px0 - ax0, py0 - ay0)*100:.1f} cm，車頭 {math.degrees(pyaw0):.1f}°")
            d0 = math.degrees(math.atan2(math.sin(travel_yaw - pyaw0), math.cos(travel_yaw - pyaw0)))
            # 出發時車子是人擺的，朝向差不多就直接走（直線行駛會邊走邊修），差很多才先原地轉
            if abs(d0) > START_YAW_TOL_DEG:
                print(f"出發前車頭差 {d0:+.1f}°，先轉到 {current_point}→{steps[0][1]} 的方向 {math.degrees(travel_yaw):.1f}°")
                if rotate_to_yaw(navigator, tf_buffer, target_yaw=travel_yaw) is None or not _running():
                    return False
        except Exception as exc:
            print(f"出發前讀取車頭方向失敗: {exc}")
    pause_for_measurement(current_point)

    for idx, (action, point, angle_deg) in enumerate(steps):
        if not _running():
            return False

        if action == "rotate":
            if point != current_point:
                raise ValueError(f"旋轉點 {point} 與目前點位 {current_point} 不符")
            print(f"\n========== {point} 原地旋轉 {angle_deg:+}° ==========")
            # 目標是絕對朝向：下一段路線的方向（從座標算）。後面沒有路線才用「目前固定朝向 + 旋轉角度」。
            ny = next_move_yaw(steps, idx + 1, point, waypoints) if AUTO_YAW_FROM_WAYPOINTS else None
            if ny is not None:
                travel_yaw = ny
            else:
                travel_yaw = math.atan2(
                    math.sin(travel_yaw + math.radians(angle_deg)),
                    math.cos(travel_yaw + math.radians(angle_deg)),
                )
            print(f"目標朝向 {math.degrees(travel_yaw):.1f}°")
            reached_yaw = rotate_to_yaw(
                navigator, tf_buffer, target_yaw=travel_yaw,
            )
            if reached_yaw is None or not _running():
                return False
            # 原地轉大角度時 AMCL 的位置估計會跳（spin_test16 在 D 轉 180° 後偏了約 0.2 m），出發前再修正一次
            relocalize(navigator, tf_buffer, label=f"{point} 旋轉後")

        elif action == "move" and DEMO_STRAIGHT:
            x, y = waypoints[point]
            off = LEG_TARGET_OFFSET.get((current_point, point))
            if off is not None and current_point in waypoints:
                # 依這段的行進方向補固定偏差：off = (往前 m, 往左 m)
                px0, py0 = waypoints[current_point]
                hd = math.atan2(y - py0, x - px0)
                x += math.cos(hd) * off[0] - math.sin(hd) * off[1]
                y += math.sin(hd) * off[0] + math.cos(hd) * off[1]
                print(f"{current_point}→{point} 目標點補償：往前 {off[0]*100:+.1f} cm，往左 {off[1]*100:+.1f} cm")
            print(f"\n========== {current_point} → {point} ==========")
            ok = False
            for attempt in range(3):
                ok, _, _, blocked = drive_straight(navigator, tf_buffer, x, y, label=point)
                if not _running():
                    return False
                if not blocked:
                    break
                if not detour_with_nav2(navigator, tf_buffer, x, y, travel_yaw, label=point):
                    break
            if not ok:
                print(f"前往 {point} 未完成，停止任務")
                return False
            prev_point = current_point
            current_point = point
            # 到點的車頭方向：下一步直接是 move 就朝下一段，否則朝這一段的路線方向
            if not AUTO_YAW_FROM_WAYPOINTS:
                pass                                   # 固定朝向：沿用 INITIAL_YAW + 累計旋轉
            elif idx + 1 < len(steps) and steps[idx + 1][0] == "move":
                travel_yaw = leg_yaw(waypoints, point, steps[idx + 1][1])
            else:
                travel_yaw = leg_yaw(waypoints, prev_point, point)
            # 停好後用 scan 修正位置（只修正定位，不再移動車子），下一段出發時用
            settle_end = time.monotonic() + 0.6
            while time.monotonic() < settle_end:
                rclpy.spin_once(navigator, timeout_sec=0.05)
            # 比對的起點用行駛中的位置估計，不用 AMCL：AMCL 到點時常偏 25～30 cm（spin_test27 吻合度只有 0.23～0.40），
            # 從那裡開始搜容易在走廊方向對到錯的位置；比對被拒絕時還會拿 AMCL 去微調（回程 C 多爬了 35 cm）
            fz = LAST_DRIVE_FROZEN
            LAST_DRIVE_FROZEN = None
            if fz is not None:
                if relocalize(navigator, tf_buffer, label=point, frozen=fz) is None:
                    try:
                        fx, fy, fyaw = fz.pose()
                        print(f"[定位修正 {point}] 沿用行駛中的位置估計")
                        set_amcl_pose(navigator, tf_buffer, fx, fy, fyaw, label=point)
                    except Exception as exc:
                        print(f"[定位修正 {point}] 沿用行駛中的位置失敗: {exc}")
            else:
                relocalize(navigator, tf_buffer, label=point)
            try:
                px, py, pyaw = get_fresh_pose(navigator, tf_buffer)
                print(f"停好後離 {point} {math.hypot(x - px, y - py):.3f} m")
                along = math.cos(pyaw) * (x - px) + math.sin(pyaw) * (y - py)
                if abs(along) > CREEP_MAX:
                    print(f"前後差 {along*100:+.1f} cm 太大，可能是定位錯誤，不微調")
                elif abs(along) > CREEP_START_TOL:
                    print(f"前後差 {along*100:+.1f} cm，沿車頭方向微調")
                    creep_along(navigator, tf_buffer, x, y, pyaw, label=point)
                    settle_end = time.monotonic() + 0.5
                    while time.monotonic() < settle_end:
                        rclpy.spin_once(navigator, timeout_sec=0.05)
                    px, py, pyaw = get_fresh_pose(navigator, tf_buffer)
                    print(f"微調後離 {point} {math.hypot(x - px, y - py):.3f} m")
                yerr = math.degrees(math.atan2(math.sin(travel_yaw - pyaw), math.cos(travel_yaw - pyaw)))
                if abs(yerr) > ARRIVE_YAW_TOL_DEG:
                    # 車頭要對準這段的固定朝向；差超過 ARRIVE_YAW_TOL_DEG 才原地慢慢補轉
                    print(f"車頭差 {yerr:+.1f}°，慢慢補轉到 {math.degrees(travel_yaw):.1f}°")
                    if rotate_to_yaw(navigator, tf_buffer, target_yaw=travel_yaw) is None or not _running():
                        return False
            except Exception as exc:
                print(f"讀取位置失敗: {exc}")
            pause_for_measurement(current_point)

        elif action == "move":
            x, y = waypoints[point]
            # 到達時保留此路段朝向。轉彎另由 rotate_to_yaw 執行，
            # 不把下一路段朝向放進轉彎點的導航目標。
            goal = create_pose(
                navigator, x, y,
                math.sin(travel_yaw / 2.0), math.cos(travel_yaw / 2.0),
            )
            print(f"\n========== {current_point} → {point} ==========")
            navigator.goToPose(goal)
            # Nav2 階段只要到 NAV2_CLOSE_TOL 內就交棒（朝向不管，最後再轉）。
            result = wait_for_task_until_close(
                navigator, tf_buffer, goal,
                pos_tol=NAV2_CLOSE_TOL, yaw_tol=math.pi, timeout_s=60.0,
            )
            if not _running():
                navigator.cancelTask()
                return False
            if result != TaskResult.SUCCEEDED:
                # Nav2 逾時或失敗，但如果已經很接近，就不放棄，改用 line_approach 靠近。
                try:
                    px, py, _ = get_fresh_pose(navigator, tf_buffer)
                    remaining = math.hypot(x - px, y - py)
                except Exception as exc:
                    print(f"讀取位置失敗: {exc}")
                    remaining = float('inf')
                if remaining > NAV2_RESCUE_DIST:
                    print(f"前往 {point} 失敗或逾時（離目標 {remaining:.2f} m），停止任務")
                    return False
                navigator.cancelTask()
                pause_navigation(1.0)
                print(f"Nav2 未完成，但離 {point} 只剩 {remaining:.2f} m，改用精確靠近")
            current_point = point
            print(f"直線進點 {point}（目標朝向 {math.degrees(travel_yaw):.1f}°）")
            ok, _ = line_approach(navigator, tf_buffer, x, y, travel_yaw, label=point)
            if not ok:
                print(f"進點 {point} 未完成，繼續任務")
            if not _running():
                return False
            # 停好後再用 scan 確認一次；離目標還超過 REAPPROACH_TOL 才倒退重新進點（最多一次）
            settle_end = time.monotonic() + 0.6      # 等車子完全停住再比對
            while time.monotonic() < settle_end:
                rclpy.spin_once(navigator, timeout_sec=0.05)
            relocalize(navigator, tf_buffer, label=point)
            try:
                px, py, _ = get_fresh_pose(navigator, tf_buffer)
                remaining = math.hypot(x - px, y - py)
            except Exception:
                remaining = 0.0
            print(f"停好後離 {point} {remaining:.3f} m")
            if remaining > REAPPROACH_TOL:
                print(f"超過 {REAPPROACH_TOL:.2f} m，倒退 {LINE_BACKUP_DIST:.2f} m 重新進點")
                line_approach(navigator, tf_buffer, x, y, travel_yaw, label=point,
                              backup_dist=LINE_BACKUP_DIST)
                relocalize(navigator, tf_buffer, label=f"{point} 重新進點後")
            if not _running():
                return False
            # 直線進點後車頭通常已經對好；差超過 2° 才會小幅補轉。
            print(f"到達 {point}，補正朝向到 {math.degrees(travel_yaw):.1f}°")
            if rotate_to_yaw(navigator, tf_buffer, target_yaw=travel_yaw) is None \
                    or not _running():
                return False
            # 到點後先量測；下一輪才執行旋轉或前往下一點。
            # 回程重訪點位及最後回到 A 時也會暫停。
            pause_for_measurement(current_point)
        else:
            raise ValueError(f"未知的任務動作: {action}")

    return True


def main():
    selection = input("選擇任務 (1: A-B-C-D / 2: A-F-E-D): ").strip()
    mission = MISSIONS.get(selection)
    if mission is None:
        print(f"未知任務: {selection}，請輸入 1 或 2")
        return

    try:
        validate_waypoints(mission, WAYPOINTS)
    except ValueError as exc:
        print(exc)
        return

    # 啟動前請先將機器人定位於 A，朝向 INITIAL_YAW。
    rclpy.init()
    navigator = BasicNavigator()
    tf_buffer = Buffer()
    # TF 用獨立的 node 在背景持續接收。掛在 navigator 上的話，只有任務迴圈 spin_once 時才處理，
    # /tf 每秒上百則會積在佇列裡，讀到的位置會是舊的（demo_ui 第一次測試：沒動就判斷到 B）。
    tf_node = rclpy.create_node('path_tf_listener')
    tf_listener = TransformListener(tf_buffer, tf_node, spin_thread=True)
    global SCAN_MATCHER
    SCAN_MATCHER = ScanMatcher(tf_node) if RELOC_ENABLED else None   # 跟 TF 一樣在背景接收，scan 不會是舊的
    global OBSTACLES
    OBSTACLES = ObstacleWatcher(tf_node)
    try:
        for _ in range(10):
            rclpy.spin_once(navigator, timeout_sec=0.1)
        navigator.waitUntilNav2Active()
        print(f"開始 {mission['name']}")
        succeeded = execute_mission(navigator, tf_buffer, mission, WAYPOINTS)
        print("任務完成" if succeeded else "任務已停止，未完成完整路線")
    finally:
        if rclpy.ok():
            # 只取消目前任務；不呼叫 lifecycleShutdown()，否則整個 Nav2 會被關閉，
            # 下次執行會卡在 waitUntilNav2Active()，必須重開 navigation.launch.py。
            navigator.cancelTask()
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
