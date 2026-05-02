#!/usr/bin/env python3

import json
import os
import time
import math
import requests
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped


def euler_from_quaternion(x, y, z, w):
    """将四元数转换为欧拉角"""
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class EmbodiedAIController(Node):
    """核心控制节点：集成里程计定位、LLM推理、Nav2导航、动作执行"""

    def __init__(self):
        super().__init__('embodied_ai_controller')

        # 参数声明
        self.declare_parameter('api_key', os.environ.get('SILICONFLOW_API_KEY', ''))
        self.declare_parameter('model', 'Qwen/Qwen2.5-VL-72B-Instruct')
        self.declare_parameter('api_url', 'https://api.siliconflow.cn/v1/chat/completions')
        self.declare_parameter('prompt_file', '/home/inory/ackermann_ws/src/ackermann_v2/PROMPT_ENGINEERING.md')
        self.declare_parameter('temperature', 0.1)
        self.declare_parameter('max_tokens', 2000)
        self.declare_parameter('execution_delay', 0.1)
        self.declare_parameter('control_frequency', 50.0)
        self.declare_parameter('api_timeout', 60)

        # 获取参数
        self.api_key = self.get_parameter('api_key').value
        self.model = self.get_parameter('model').value
        self.api_url = self.get_parameter('api_url').value
        self.prompt_file = self.get_parameter('prompt_file').value
        self.temperature = self.get_parameter('temperature').value
        self.max_tokens = self.get_parameter('max_tokens').value
        self.execution_delay = self.get_parameter('execution_delay').value
        self.control_frequency = self.get_parameter('control_frequency').value
        self.api_timeout = self.get_parameter('api_timeout').value

        # 状态变量
        self.current_position = {'x': 0.0, 'y': 0.0, 'theta': 0.0}
        self.position_lock = threading.Lock()
        self.is_executing = False
        self.execution_lock = threading.Lock()

        # 加载System Prompt
        self.system_prompt = self.load_prompt()

        # 发布者
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        # Nav2 Action Client
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # 订阅里程计
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # 订阅用户指令
        self.command_sub = self.create_subscription(String, '/user_command', self.command_callback, 10)

        # 定时检查终端输入
        self.create_timer(1.0, self.check_terminal_input)

        self.get_logger().info(f'调用模型: {self.model}')
        self.get_logger().info('******** 请在终端输入指令或通过 /user_command 话题发送指令 ********')
        
    def load_prompt(self) -> str:
        """加载System Prompt"""
        with open(self.prompt_file, 'r', encoding='utf-8') as f:
            prompt = f.read()
            if prompt.strip().startswith('```markdown'):
                prompt = prompt.split('```markdown')[1].split('```')[0]
            elif prompt.strip().startswith('```'):
                prompt = prompt.split('```')[1].split('```')[0]
            return prompt.strip()

    def odom_callback(self, msg: Odometry):
        """接收里程计数据并更新当前位置"""
        try:
            x = msg.pose.pose.position.x
            y = msg.pose.pose.position.y

            orientation = msg.pose.pose.orientation
            roll, pitch, yaw = euler_from_quaternion(
                orientation.x, orientation.y, orientation.z, orientation.w
            )

            with self.position_lock:
                self.current_position = {'x': x, 'y': y, 'theta': yaw}

        except Exception as e:
            self.get_logger().error(f'里程计处理失败: {e}')

    def command_callback(self, msg: String):
        """接收用户指令"""
        command = msg.data.strip()
        if command and not command.startswith('#'):
            self.get_logger().info(f'收到指令: {command}')
            threading.Thread(target=self.process_command, args=(command,), daemon=True).start()

    def check_terminal_input(self):
        """检查终端输入"""
        if not self.is_executing:
            try:
                import sys
                import select
                if select.select([sys.stdin], [], [], 0)[0]:
                    command = sys.stdin.readline().strip()
                    if command:
                        self.command_callback(String(data=command))
            except:
                pass

    def process_command(self, command: str):
        """处理用户指令的完整流程"""
        with self.execution_lock:
            self.is_executing = True

        try:
            # 获取当前位置
            with self.position_lock:
                current_pos = self.current_position.copy()

            # 调用LLM API
            self.get_logger().info('正在调用大模型API...')
            json_actions = self.call_llm_api(command, current_pos)

            # 执行动作序列
            self.get_logger().info('开始执行动作序列...')
            self.execute_actions(json_actions)

            self.get_logger().info('指令执行完成')

        except Exception as e:
            self.get_logger().error(f'指令执行失败: {e}')
            import traceback
            traceback.print_exc()

        finally:
            with self.execution_lock:
                self.is_executing = False

    def clean_json_response(self, json_text: str) -> str:
        """清理JSON响应"""
        if "```json" in json_text:
            json_text = json_text.split("```json")[1].split("```")[0].strip()
        elif "```" in json_text:
            json_text = json_text.split("```")[1].split("```")[0].strip()

        lines = json_text.split('\n')
        cleaned_lines = []
        for line in lines:
            if '//' in line:
                line = line.split('//')[0]
            cleaned_lines.append(line)

        return '\n'.join(cleaned_lines).strip()

    def call_llm_api(self, command: str, current_pos: dict) -> list:
        """调用LLM API获取动作序列"""
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json"
        }

        user_content = [
            {
                "type": "text",
                "text": f"""当前位置: ({current_pos['x']:.3f}, {current_pos['y']:.3f}, {current_pos['theta']:.3f})
其中 theta 是偏航角（弧度），范围 [-π, π]

用户指令: {command}

请基于当前位置和指令生成动作序列。"""
            }
        ]

        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": self.system_prompt},
                {"role": "user", "content": user_content}
            ],
            "temperature": self.temperature,
            "max_tokens": self.max_tokens
        }

        try:
            self.get_logger().info('发送API请求...')
            response = requests.post(
                self.api_url,
                headers=headers,
                json=payload,
                timeout=self.api_timeout
            )
            response.raise_for_status()

            result = response.json()
            json_text = result['choices'][0]['message']['content']

            self.get_logger().info('收到API响应')

            json_text = self.clean_json_response(json_text)
            actions = json.loads(json_text)

            return actions

        except requests.exceptions.Timeout:
            self.get_logger().error(f'API请求超时（{self.api_timeout}秒）')
            raise
        except requests.exceptions.RequestException as e:
            self.get_logger().error(f'API请求失败: {e}')
            raise
        except json.JSONDecodeError as e:
            self.get_logger().error(f'JSON解析失败: {e}')
            self.get_logger().error(f'原始响应: {json_text}')
            raise

    def execute_actions(self, actions: list):
        """执行JSON动作序列"""
        if not isinstance(actions, list):
            self.get_logger().error('动作序列格式错误')
            return

        for i, action in enumerate(actions):
            if action.get('type') == 'header':
                self.get_logger().info('========== 开始执行 ==========')
                continue
            if action.get('type') == 'footer':
                self.get_logger().info('========== 执行完成 ==========')
                break
            if action.get('type') == 'action':
                try:
                    self.execute_single_action(action)
                except Exception as e:
                    self.get_logger().error(f'动作 {i+1} 执行失败: {e}')

    def execute_single_action(self, action: dict):
        """执行单个动作"""
        action_id = action.get('id')
        params = action.get('params', {})

        if action_id == 1:
            duration = action.get('duration', 0.0)
            self.execute_velocity_control(params, duration)
        elif action_id == 2:
            self.execute_goal_navigation(params)
        else:
            self.get_logger().warn(f'未知动作ID: {action_id}')

        delay = action.get('delay_after', 0.5)
        time.sleep(delay)

    def execute_velocity_control(self, params: dict, duration: float):
        """执行速度控制（ID=1）- 运动控制任务"""
        linear_x = params.get('linear_x', 0.0)
        angular_z = params.get('angular_z', 0.0)

        # 限制参数范围
        linear_x = max(-1.5, min(1.5, linear_x))
        angular_z = max(-1.0, min(1.0, angular_z))

        self.get_logger().info(
            f'速度控制: linear_x={linear_x:.2f} m/s, angular_z={angular_z:.2f} rad/s, duration={duration:.2f}s'
        )

        freq = int(self.control_frequency)
        total_steps = int(duration * freq)
        step_duration = duration / total_steps if total_steps > 0 else 0.1

        for step in range(total_steps):
            twist = Twist()
            twist.linear.x = linear_x
            twist.linear.y = 0.0
            twist.angular.z = angular_z
            self.cmd_vel_pub.publish(twist)
            time.sleep(step_duration)

        self.stop_robot()

    def execute_goal_navigation(self, params: dict):
        """执行目标点导航（ID=2）- 使用Nav2导航栈"""
        target_x = params.get('x', 0.0)
        target_y = params.get('y', 0.0)

        # 限制目标范围
        target_x = max(-5.0, min(5.0, target_x))
        target_y = max(-5.0, min(5.0, target_y))

        self.get_logger().info(f'Nav2导航到目标点: ({target_x:.2f}, {target_y:.2f})')

        # 等待Nav2 Action Server可用
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 Action Server不可用，请确保Nav2已启动')
            return

        # 构建导航目标
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = target_x
        goal.pose.pose.position.y = target_y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.w = 1.0

        navigation_done = threading.Event()
        result_holder = {'status': None, 'result': None}

        def goal_response_callback(future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error('导航目标被Nav2拒绝')
                navigation_done.set()
                return

            self.get_logger().info('导航目标已接受，正在导航...')

            def result_callback(future):
                result_holder['result'] = future.result()
                result_holder['status'] = future.result().status
                navigation_done.set()

            get_result_future = goal_handle.get_result_async()
            get_result_future.add_done_callback(result_callback)

        # 发送导航目标
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal)
        send_goal_future.add_done_callback(goal_response_callback)

        # 等待导航完成
        if navigation_done.wait(timeout=60.0):
            status = result_holder['status']
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('导航成功到达目标')
            else:
                self.get_logger().warn(f'导航未完成，状态码: {status}')
        else:
            self.get_logger().error('导航超时')

    def stop_robot(self):
        """停止机器人"""
        twist = Twist()
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = EmbodiedAIController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()