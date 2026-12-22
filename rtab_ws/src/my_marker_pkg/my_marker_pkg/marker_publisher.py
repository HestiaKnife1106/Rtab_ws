import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class FixedMarkerNode(Node):
    def __init__(self):
        super().__init__('fixed_marker_node')
        # 建立 Publisher
        self.publisher_ = self.create_publisher(Marker, 'visualization_marker', 10)
        
        # 設定一個 Timer 定時發送 Marker (RViz 需要持續收到或是收到 duration 夠長的 marker)
        self.timer = self.create_timer(1.0, self.publish_marker)
        self.get_logger().info("Marker Node has been started.")

        self.target_points = [ 
            (19.8, -1.0), 
            (21.0, -1.0), 
            (22.8, -1.0)
        ]
        self.target_points_color = [
            (1.0, 0.0, 0.0),  # Red
            (0.0, 1.0, 0.0),  # Green
            (0.0, 0.0, 1.0)   # Blue
        ]

    def publish_marker(self):
        # 使用迴圈，針對每一個座標發送一個 Marker
        for index, (x, y) in enumerate(self.target_points):
            marker = Marker()
            
            # 重要：Frame ID 必須設為 'map'，這樣標記才會固定在你的 RTAB-Map 地圖座標系上
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            
            # 設定 namespace 和 id (如果你有多個標記，id 不能重複)
            marker.ns = "my_points"
            marker.id = index
            
            # 設定形狀 (SPHERE=球, CUBE=方塊, ARROW=箭頭, TEXT_VIEW_FACING=文字)
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            # --- 設定位置 (這裡輸入你想要 Mark 的特定座標) ---
            marker.pose.position.x = float(x)
            marker.pose.position.y = float(y)
            marker.pose.position.z = 0.0
        
        
            # 設定姿態 (Orientation)，球體沒差，若是箭頭則有差
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0
        
            # 設定大小 (公尺)
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            
            # 設定顏色 (R,G,B,A) 0.0 ~ 1.0，A是透明度，必須非0才會顯示
            marker.color.r = self.target_points_color[index][0]
            marker.color.g = self.target_points_color[index][1]
            marker.color.b = self.target_points_color[index][2]
            marker.color.a = 1.0 # 不透明
        
            # 設定這個標記會持續多久 (0表示永遠)
            marker.lifetime.sec = 0
        
            self.publisher_.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = FixedMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()