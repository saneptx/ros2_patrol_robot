from numpy import integer
import rclpy
from geometry_msgs.msg import PoseStamped,Pose
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from tf2_ros import TransformListener, Buffer # 坐标监听器和缓存
from tf_transformations import euler_from_quaternion, quaternion_from_euler # 四元数欧拉角
from autopatrol_interfaces.srv import SpeechText
from sensor_msgs.msg import Image # 消息接口
from cv_bridge import CvBridge # 转换图像格式
import cv2 # 保存图像

class PatrolNode(BasicNavigator):
    def __init__(self, node_name='patrol_node'):
        super().__init__(node_name)
        # 导航相关定义
        self.declare_parameter('initial_point',[0.0, 0.0, 0.0])
        self.declare_parameter('target_points',[0.0, 0.0, 0.0, 1.0, 1.0, 1.57])
        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points_ = self.get_parameter('target_points').value
        # 实时位置获取 TF 相关定义
        self.buffer_ = Buffer()
        self.broadcaster_ = TransformListener(self.buffer_, self)
        self.speech_client_ = self.create_client(SpeechText,'speech_text')
        # 订阅与保存图像相关定义
        self.declare_parameter('image_save_path', '')
        self.image_save_path = self.get_parameter('image_save_path').value
        self.bridge = CvBridge()
        self.latest_image = None
        self.subscription_image = self.create_subscription(
            Image, '/camera_sensor/image_raw', self.image_callback, 10)



    def image_callback(self, msg):
        """
        将最新的消息放到 latest_image 中
        """
        self.latest_image = msg

    def record_image(self):
        """
        记录图像
        """
        if self.latest_image is not None:
          pose = self.get_current_pose()
          cv_image = self.bridge.imgmsg_to_cv2(self.latest_image)
          cv2.imwrite(f'{self.image_save_path}image_{pose.translation.x:3.2f}_{pose.translation.y:3.2f}.png', cv_image)



    def get_pose_by_xyyaw(self, x, y, yaw):
        '''
        return PoseStamped对象
        '''
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        # 返回xyzw
        quat = quaternion_from_euler(0,0,yaw) # 由欧拉角得到四元数
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
        return pose

    def init_robot_pose(self):
        '''
        初始化机器人的位姿
        '''
        self.init_point_ = self.get_parameter('initial_point').value
        init_pose = self.get_pose_by_xyyaw(self.init_point_[0],self.init_point_[1],self.init_point_[2])
        self.setInitialPose(init_pose)
        self.waitUntilNav2Active() # 等待导航激活

    def get_target_points(self):
        '''
        通过参数值获取目标点的集合
        '''
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        for index in range(int(len(self.target_points_)/3)):
            x = self.target_points_[index*3]
            y = self.target_points_[index*3+1]
            yaw = self.target_points_[index*3+2]
            points.append([x,y,yaw])
            self.get_logger().info(f'获取目标点{index}->{x},{y},{yaw}')
        return points

    def nav_to_pose(self,target_point):
        '''
        导航到目标点
        '''
        self.goToPose(target_point)
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            self.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
            # nav.cancelTask()av.
        result = self.getResult()
        self.get_logger().info(f'导航结果：{result}')

    def get_current_pose(self):
        '''
        获取机器人当前的位置 
        '''
        while rclpy.ok():
            try:
                result = self.buffer_.lookup_transform('map',
                                                    'base_footprint',
                                                    rclpy.time.Time(seconds=0.0),
                                                    rclpy.time.Duration(seconds=1.0))
                transform = result.transform
                self.get_logger().info(f'平移:{transform.translation}')
                return transform
            except Exception as e:
                self.get_logger().error(f'获取坐标变换失败:{e}')

    def speech_text(self, text):
        '''
        调用服务合成语音
        '''
        while not self.speech_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语音合成服务为上线，等待中...')
        request = SpeechText.Request()
        request.text = text
        future = self.speech_client_.call_async(request)
        rclpy.spin_until_future_complete(self,future)
        if future.result() is not None:
            response = future.result()
            if response.result:
                self.get_logger().info(f'语音合成成功{text}')
            else:
                self.get_logger().info(f'语音合成失败{text}')
        else:
            self.get_logger().info(f'语音合成服务响应失败')
            

def main():
    rclpy.init()
    patrol = PatrolNode() # 节点
    patrol.init_robot_pose()
    patrol.speech_text("位置初始化完成")

    while rclpy.ok():
        points = patrol.get_target_points()
        for point in points:
            x,y,yaw = point[0],point[1],point[2]
            target_pose = patrol.get_pose_by_xyyaw(x,y,yaw)
            patrol.speech_text(f'正在准备前往{x},{y}目标点')
            patrol.nav_to_pose(target_pose)
            patrol.speech_text(f'已经到达{x},{y}目标点，正在准备记录图像')
            patrol.record_image()
            patrol.speech_text(f'图像记录完成')
            
    rclpy.shutdown()
