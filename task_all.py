#!/usr/bin/env python3
import time
from threading import Thread
import sys
from lcmt.robot_control_cmd_lcmt import robot_control_cmd_lcmt
import rclpy
from rclpy.executors import MultiThreadedExecutor
from move.follow import LineFollower
from detect.ball import BallDetector
from detect.lidar import LidarDistanceReader
from detect.yellowline import YellowLineDetector
from detect.imu import ImuReader
from detect.gray_bar import GrayBarDetector
from detect.lidar_bar import LidarBarDetector
from detect.blue_block import BlueBlockDetector
from detect.dashed_line import DashedLineDetector
from detect.black_cylinder import BlackCylinderDetector
from runner import Cyberdog_Runner

rclpy.init()

# 全局共享 Runner，保证任务之间的指令连续发送
_SHARED_RUNNER = None
_CHAIN_MODE = False
CHAIN_MODE_DEFAULT = True

def _get_runner():
	global _SHARED_RUNNER
	if _SHARED_RUNNER is None:
		_SHARED_RUNNER = Cyberdog_Runner()
	return _SHARED_RUNNER

def _stop_runner():
	global _SHARED_RUNNER
	if _SHARED_RUNNER is not None:
		_SHARED_RUNNER.stop()
		_SHARED_RUNNER = None

def _should_stop_after(task_name):
	# 链式运行时，仅最后一个任务停止
	if not _CHAIN_MODE:
		return True
	return task_name == "task4"

def _should_exit_after():
	# 链式运行时不退出进程
	return not _CHAIN_MODE

def _start_executor(nodes):
	executor = MultiThreadedExecutor()
	for node in nodes:
		executor.add_node(node)
	spin_thread = Thread(target=executor.spin)
	spin_thread.start()
	return executor, spin_thread

def _shutdown_executor(executor, spin_thread):
	if executor is not None:
		executor.shutdown()
	if spin_thread is not None:
		spin_thread.join()

def send_vel(runner, msg, vx, vy, vyaw, duration=None):
	msg.vel_des = [vx, vy, vyaw]
	msg.life_count = (msg.life_count + 1) % 127
	runner.send_cmd(msg)
	if duration:
		time.sleep(duration)

NORMAL_BODY_HEIGHT = 0.235
LOW_BODY_HEIGHT = 0.15

def move_with_pose(runner, msg, mode=11, gait_id=27, vx=0.0, vy=0.0, vyaw=0.0, height=NORMAL_BODY_HEIGHT, pitch=0.0, duration=None, loop_dt=0.05):
	msg.mode = mode
	msg.gait_id = gait_id
	msg.duration = 2000
	msg.value = 0 
	if height is not None:
		msg.pos_des[2] = height
	if pitch is not None:
		msg.rpy_des[1] = pitch
	send_vel(runner, msg, vx, vy, vyaw, duration=duration)
	time.sleep(loop_dt)

def _stand_init(step_height=0.06, duration=2.0):
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()
	msg.mode = 12
	msg.gait_id = 0
	msg.step_height[0] = step_height
	msg.step_height[1] = step_height
	msg.life_count = 1
	runner.send_cmd(msg)
	time.sleep(duration)

def rotate_with_imu(
	imu,
	runner,
	msg,
	angle_deg,
	loop_dt,
	kp=1.5,
	kd=0.2,
	max_rate=0.6,
	min_rate=0.05,
	timeout=10.0,
):
	start_time = time.time()
	while time.time() - start_time < timeout:
		vyaw = imu.turn_to(
			angle_deg,
			kp=kp,
			kd=kd,
			max_rate=max_rate,
			min_rate=min_rate,
		)
		if vyaw is None:
			send_vel(runner, msg, 0.0, 0.0, 0.0)
			time.sleep(loop_dt)
			continue
		send_vel(runner, msg, 0.0, 0.0, vyaw)
		if vyaw == 0.0:
			break
		time.sleep(loop_dt)
	else:
		imu.set_target_yaw(None)
	send_vel(runner, msg, 0.0, 0.0, 0.0, 0.2)

def _finalize_task(task_name, runner, msg, executor=None, spin_thread=None, set_stand=False):
	stop_after = _should_stop_after(task_name)
	if stop_after:
		if set_stand:
			msg.mode = 12
			msg.gait_id = 0
		msg.vel_des = [0.0, 0.0, 0.0]
		msg.life_count = (msg.life_count + 1) % 127
		runner.send_cmd(msg)

	_shutdown_executor(executor, spin_thread)
	if not _CHAIN_MODE:
		time.sleep(1)
	if stop_after:
		_stop_runner()
	if _should_exit_after():
		sys.exit(0)

def task1():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()
    
	print("初始化运动模式并开始抬腿以准备爬坡和跨石板...")
    
	# === 创建检测节点：黄线循迹、蓝球检测、雷达距离读取 ===
	follower = LineFollower()
	ball_detector = BallDetector()
	lidar_reader = LidarDistanceReader()
    
	# 使用多线程执行器来管理三个 ROS 2 节点
	executor, spin_thread = _start_executor([follower, ball_detector, lidar_reader])

	# 模式11: 慢跑/连续迈步步态 以应对坡道和石板
	msg.mode = 11  
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1
	msg.step_height[0] = 0.1   # 维持高抬腿，跨越障碍
	msg.step_height[1] = 0.1
    
	print("正在通过石板和坡道路段，进入视觉循迹模式...")
	time.sleep(1)  # 让节点初始化
    
	try:
		while True:
			# 1. 查询是否看到了蓝球
			blue_ball, orange_ball = ball_detector.get_ball_status()
            
			# 只有当蓝球出现在视野中央 ROI 时才开始靠近
			if blue_ball.get('found') and abs(blue_ball.get('x', 0) - 320) <= 120:
				# 【看见中心蓝球】：获取雷达距离并判断是否停止
				distance = lidar_reader.get_distance_to_ball()
				error_x = 320 - blue_ball['x']
                
				print(f"[BALL] Found at x={blue_ball['x']}, y={blue_ball['y']}, r={blue_ball['r']}, distance={distance}m")
                
				# 停止条件：球在视野中央 + 距离 <= 0.2m (2dm)
				if abs(error_x) < 10 and distance is not None and 0.05 < distance <= 0.3:
					print(f"[STOP] Ball at center with distance {distance:.3f}m! Task 1 complete")
					break
                
				# 让球体在视野(左右)中央：偏航 PD 控制
				vyaw = error_x * 0.005
                
				# 根据距离分级减速
				if distance > 0.5:
				   vx = 0.4
				elif distance > 0.4:
				   vx = 0.2
				elif distance > 0.3:
				   vx = 0.1
				else:
				   vx = 0.0
				vy = 0.0
			else:
				# 未满足"中心蓝球"条件：继续黄线循迹
				vx, vy, vyaw = follower.get_velocity()
            
			# 更新速度指令
			send_vel(runner, msg, vx, vy, vyaw)
			time.sleep(0.05)   # 20Hz 更新控制
            
	except KeyboardInterrupt:
		pass
	finally:
		print("成功跨越，停止运动...")
		_finalize_task("task1", runner, msg, executor, spin_thread, set_stand=True)

def task1_2():
	"""
	任务1_2：
	1. 朝向140度
	2. 前进1.5s
	3. 朝向0度
	4. 向左平移寻找蓝球
	5. 当全视野中出现蓝色球体时，开始调整
	6. 使球体位于视野竖直中央时停止
	"""
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()
    
	print("\n========== Task 1_2: 横向搜索蓝球 ==========")
    
	
	msg.mode = 11
	msg.gait_id = 27
	# send_vel(runner, msg, 0.0, 0.1, 0.0, 0.5)  # 向左平移以调整位置

	print("Step 0: 初始化ROS2节点进行蓝球检测与IMU...")
	# === 创建检测节点：蓝球检测、IMU ===
	ball_detector = BallDetector()
	lidar_reader = LidarDistanceReader()
	imu = ImuReader()

	# 使用多线程执行器来管理ROS 2 节点
	executor, spin_thread = _start_executor([ball_detector, lidar_reader, imu])

	loop_dt = 0.05
	time.sleep(1)  # 让节点初始化

	print("Step 1: 朝向140度...")
	rotate_with_imu(imu, runner, msg, 140, loop_dt, max_rate=0.8)

	print("Step 2: 前进1.5s...")
	send_vel(runner, msg, 0.4, 0.0, 0.0, 1.5)  # 前进

	print("Step 3: 朝向0度...")
	rotate_with_imu(imu, runner, msg, 0, loop_dt, max_rate=0.8)

	print("Step 4: 向左平移寻找蓝球...")
	msg.mode = 11
	msg.gait_id = 27
    
	try:
		while True:
			# 查询蓝球状态
			blue_ball, orange_ball = ball_detector.get_ball_status()
                
			# 只有当已看到球，且球在视野竖直中央时才停止
			if blue_ball.get('found'):
				error_x = 320 - blue_ball['x']
				print(f"[BALL_SPOTTED] Found at x={blue_ball['x']}, y={blue_ball['y']}, r={blue_ball['r']}")
				print(f"[BALL_TRACKING] x={blue_ball['x']}, error_x={error_x}")
                
				# 停止条件：球在竖直中央（error_x接近0）
				if abs(error_x) < 5:  # 允许±10像素误差
					print(f"[STOP_TASK1_2] Ball centered at x={blue_ball['x']}. Task 1_2 complete!")
					break
                
				# 让球体在视野(左右)中央：PD 控制
				vy = error_x * 0.005
                
				vx = 0.0  # 不前进
				vyaw = 0.0  # 不转动
			else:
				vx = 0.0
				vy = 0.4
				vyaw = 0.0
            
			# 更新速度指令
			send_vel(runner, msg, vx, vy, vyaw)
			time.sleep(0.05)  # 20Hz 更新控制
            
	except KeyboardInterrupt:
		pass
	finally:
		print("任务1_2完成，停止运动...")
		_finalize_task("task1_2", runner, msg, executor, spin_thread, set_stand=True)

def task2():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始准备识别球...")

	# === 创建检测节点：蓝球检测、雷达距离读取 ===
	ball_detector = BallDetector()
	lidar_reader = LidarDistanceReader()
	imu = ImuReader()

	# 使用多线程执行器来管理2个 ROS 2 节点
	executor, spin_thread = _start_executor([ball_detector, lidar_reader, imu])

	roi_center = 320
	roi_half_width = 150
	scan_vy = 0.4
	loop_dt = 0.05
	no_ball_reset_frames = 8
	hit_vx = 0.4
	hit_time = 1.0
	back_time = 1.0
	adjust_vx = 0.3
	adjust_time = 0.6
	too_close_dist = 0.2
	too_far_dist = 0.4
	rotate_time = 4.6
	special_left_time = 2
	special_forward_time = 6

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11  
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1
	
	print("正在通过视觉识别...")
	time.sleep(1)  # 让节点初始化

	def in_roi(ball):
		return ball.get('found') and abs(ball.get('x', 0) - roi_center) <= roi_half_width

	def hit_orange_ball():
		start_time = time.time()
		while time.time() - start_time < 1.0:
			_, orange = ball_detector.get_ball_status()
			if not orange.get('found'):
				break
			error_x = roi_center - orange['x']
			if abs(error_x) < 10:
				break
			vy = max(-0.3, min(0.3, error_x * 0.004))
			send_vel(runner, msg, 0.0, vy, 0.0)
			time.sleep(loop_dt)

		send_vel(runner, msg, hit_vx, 0.0, 0.0, hit_time)
		send_vel(runner, msg, -hit_vx, 0.0, 0.0, back_time)

	ball_num = 0
	orange_count = 0
	ball_locked = False
	no_ball_frames = 0
	require_close_ball = False
	ball_frame = 0

	try:
		while True:
			blue_ball, orange_ball = ball_detector.get_ball_status()
			distance = lidar_reader.get_distance_to_ball()
			if distance is not None and distance < 0.01:
				distance = None
			distance_ok = distance is not None and 0.05 <= distance <= 0.5

			blue_in_roi = in_roi(blue_ball)
			orange_in_roi = in_roi(orange_ball)
			base_valid = distance_ok and (blue_in_roi or orange_in_roi)
			if base_valid:
				ball_frame += 1
			else:
				ball_frame = 0
			valid_ball = ball_frame >= 3  # 连续3帧满足条件才认为是有效球，避免偶尔的误检
			if base_valid:
				ball_color = "orange" if orange_in_roi else "blue"
			else:
				ball_color = None

			if require_close_ball:
				if valid_ball:
					require_close_ball = False
				else:
					valid_ball = False
					ball_color = None

			if valid_ball and not ball_locked:
				ball_num += 1
				ball_locked = True
				no_ball_frames = 0
				distance_text = "n/a" if distance is None else f"{distance:.3f}m"
				print(f"[BALL] count={ball_num}, color={ball_color}, distance={distance_text}")

				if distance is not None:
					if distance < too_close_dist:
						send_vel(runner, msg, -adjust_vx, 0.0, 0.0, adjust_time)
					elif distance > too_far_dist:
						send_vel(runner, msg, adjust_vx, 0.0, 0.0, adjust_time)

				if ball_color == "orange":
					orange_count += 1
					print("[ACTION] Hit orange ball")
					hit_orange_ball()
					# send_vel(runner, msg, 0.0, 0.4, 0.0, 1.0)
					if orange_count >= 4:
						print("[DONE] 4 orange balls processed")
						break

				if ball_num in (4, 12):
					print("[ACTION] Rotate 180 after ball count")
					send_vel(runner, msg, 0.0, scan_vy, 0.0, special_left_time)
					rotate_with_imu(imu, runner, msg, 180, loop_dt, max_rate=0.8)

				elif ball_num == 8:
					print("[ACTION] Reposition after 8th ball")
					send_vel(runner, msg, 0.0, scan_vy, 0.0, special_left_time)
					send_vel(runner, msg, 0.4, 0.0, 0.0, special_forward_time)
					rotate_with_imu(imu, runner, msg, 0, loop_dt, max_rate=0.8)
					require_close_ball = True

				elif ball_num >= 16:
					print("[DONE] 16 balls processed")
					break
			else:
				if not valid_ball:
					no_ball_frames += 1
					if no_ball_frames >= no_ball_reset_frames:
						ball_locked = False

			send_vel(runner, msg, 0.0, scan_vy, 0.0)
			time.sleep(loop_dt)
            
	except KeyboardInterrupt:
		pass
	finally:
		print("成功跨越，停止运动...")
		_finalize_task("task2", runner, msg, executor, spin_thread, set_stand=False)

def task2_3():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始黄线识别流程...")

	# === 创建检测节点：黄线检测、IMU ===
	line_detector = YellowLineDetector()
	imu = ImuReader()

	# 使用多线程执行器来管理 ROS 2 节点
	executor, spin_thread = _start_executor([line_detector, imu])

	forward_vx = 0.3
	loop_dt = 0.05
	line_trigger_ratio = 0.75
	line_close_ratio = 0.90

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1

	try:
		print("Step 1: 朝向90度...")
		rotate_with_imu(imu, runner, msg, 90, loop_dt, max_rate=0.8)

		print("Step 2: 前进直到黄线到屏幕下3/4...")
		while True:
			status = line_detector.get_line_status()
			if status.get('roi_found') and status.get('image_h', 0) > 0:
				line_y = status['roi_mid_y']
				if line_y >= status['image_h'] * line_trigger_ratio:
					break
			send_vel(runner, msg, forward_vx, 0.0, 0.0)
			time.sleep(loop_dt)
		send_vel(runner, msg, 0.0, 0.0, 0.0, 0.2)

		print("Step 3: 朝向150度...")
		rotate_with_imu(imu, runner, msg, 150, loop_dt, max_rate=0.8)

		print("Step 4: 前进1.5s或黄线靠下...")
		start_time = time.time()
		while time.time() - start_time < 1.5:
			status = line_detector.get_line_status()
			if status.get('roi_found') and status.get('image_h', 0) > 0:
				line_y = status['roi_mid_y']
				if line_y >= status['image_h'] * line_close_ratio:
					break
			send_vel(runner, msg, forward_vx, 0.0, 0.0)
			time.sleep(loop_dt)
		send_vel(runner, msg, 0.0, 0.0, 0.0, 0.2)

		print("Step 5: 朝向90度结束...")
		rotate_with_imu(imu, runner, msg, 90, loop_dt, max_rate=0.8)

	except KeyboardInterrupt:
		pass
	finally:
		print("任务2_3完成，停止运动...")
		_finalize_task("task2_3", runner, msg, executor, spin_thread, set_stand=True)

def task3():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始视觉循迹...")

	# === 创建检测节点：黄线循迹 ===
	follower = LineFollower()

	# 使用多线程执行器来管理 ROS 2 节点
	executor, spin_thread = _start_executor([follower])

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1

	loop_dt = 0.05
	duration = 16		
	start_time = time.time()

	try:
		while time.time() - start_time < duration:
			vx, vy, vyaw = follower.get_velocity()
			send_vel(runner, msg, vx, vy, vyaw)
			time.sleep(loop_dt)
	finally:
		print("任务3完成，停止运动...")
		_finalize_task("task3", runner, msg, executor, spin_thread, set_stand=True)

def task3_4():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始黄线定位...")

	# === 创建检测节点：黄线检测、IMU ===
	line_detector = YellowLineDetector()
	imu = ImuReader()

	# 使用多线程执行器来管理 ROS 2 节点
	executor, spin_thread = _start_executor([line_detector, imu])

	forward_vx = 0.4  # 前进速度
	loop_dt = 0.05  # 控制周期
	line_trigger_ratio = 0.75  # 黄线到达屏幕高度比例阈值

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1

	try:
		print("Step 1: 朝向180度...")
		send_vel(runner, msg, 0.0, 0.3, 0.0, 1.0) # 向左平移，避免踩线
		rotate_with_imu(imu, runner, msg, 180, loop_dt, max_rate=0.8)
		print("Step 2: 前行直到黄线到屏幕下3/4...")
		while True:
			status = line_detector.get_line_status()
			if status.get('found') and status.get('image_h', 0) > 0:
				line_y = status['mid_y']
				if line_y >= status['image_h'] * line_trigger_ratio:
					break
			send_vel(runner, msg, forward_vx, 0.0, 0.0)
			time.sleep(loop_dt)
		send_vel(runner, msg, 0.0, 0.0, 0.0, 0.2)

		print("Step 3: 朝向90度...")
		rotate_with_imu(imu, runner, msg, 90, loop_dt, max_rate=0.8)

	except KeyboardInterrupt:
		pass
	finally:
		print("任务3_4完成，停止运动...")
		_finalize_task("task3_4", runner, msg, executor, spin_thread, set_stand=True)

def task4():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始三通道障碍任务...")

	# === 创建检测节点：目标物、黄线、限高杆、蓝方块、虚线、IMU、雷达 ===
	ball_detector = BallDetector()
	black_cylinder = BlackCylinderDetector()
	gray_bar = GrayBarDetector()
	blue_blocks = BlueBlockDetector()
	dashed_line = DashedLineDetector()
	lidar_reader = LidarDistanceReader()
	line_detector = YellowLineDetector()
	imu = ImuReader()

	# 使用多线程执行器来管理 ROS 2 节点
	executor, spin_thread = _start_executor([
		ball_detector,
		black_cylinder,
		gray_bar,
		blue_blocks,
		dashed_line,
		lidar_reader,
		line_detector,
		imu,
	])

	channel_count = 3  # 通道数量：需要依次处理的通道个数
	loop_dt = 0.05  # 控制循环周期（秒），用于 time.sleep 的步长
	forward_vx = 0.35  # 前进速度（m/s），常规靠近目标时的纵向速度
	right_shift_vx = 0.35  # 右移速度（m/s），用于横向平移进入下一个通道
	hit_vx = 0.30  # 撞击目标时的推进速度（m/s）
	back_vx = -0.25  # 撞击后后退速度（m/s），负值表示向后
	hit_time = 0.75  # 撞击持续时间（秒）
	back_time = 0.65  # 后退持续时间（秒）
	line_trigger_ratio = 0.75  # 黄线触发阈值（相对图像高度比例），到达下侧的比例即判定进入/退出
	line_hold_frames = 3  # 连续帧数窗口，用于稳定判定黄线出现（帧数）
	target_frames_required = 2  # 连续帧数窗口，用于稳定判定前方目标（帧数）
	front_distance_limit = 0.5  # 雷达判断前方目标的最大距离（米），超出视为不在前方近处
	front_center_tolerance = 140  # 目标在图像水平中心的像素容忍度（px），用于判断是否居中
	blue_bypass_vy = 0.4  # 绕行蓝色方块时的侧移速度（m/s），正值向左，负值向右
	gray_pass_time = 1.0  # 限高杆蹲下并前行的持续时间（秒）
	blue_bypass_time = 1.2  # 绕行蓝方块的侧移持续时间（秒）

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11
	msg.gait_id = 27
	msg.life_count += 1
	move_with_pose(runner, msg, height=NORMAL_BODY_HEIGHT, pitch=0.0)

	def _target_centered(target, default_center_x=320):
		if not target or not target.get('found'):
			return False
		center_x = target.get('image_w', default_center_x * 2) * 0.5
		return abs(target.get('x', center_x) - center_x) <= front_center_tolerance

	def _detect_front_target():
		distance = lidar_reader.get_distance_to_ball()
		if distance is None or distance > front_distance_limit:
			return None, distance

		blue_ball, _, white_ball = ball_detector.get_all_balls()
		cylinder = black_cylinder.get_cylinder_status()

		if _target_centered(cylinder):
			return "black_cylinder", distance
		if _target_centered(blue_ball):
			return "blue_ball", distance
		if _target_centered(white_ball):
			return "white_ball", distance
		return None, distance

	def _hit_target(target_name, channel_label):
		if target_name == "white_ball":
			print(f"{channel_label} [WHITE BALL] lower body and hit")
			move_with_pose(runner, msg, height=LOW_BODY_HEIGHT, pitch=-0.1,duration=0.2)
		else:
			print(f"{channel_label} [{target_name.upper()}] hit")
			move_with_pose(runner, msg, height=NORMAL_BODY_HEIGHT, pitch=0.0,duration=0.1)

		send_vel(runner, msg, hit_vx, 0.0, 0.0, hit_time)
		send_vel(runner, msg, back_vx, 0.0, 0.0, back_time)
		move_with_pose(runner, msg, height=NORMAL_BODY_HEIGHT, pitch=0.0,duration=0.1)

	def _choose_blue_bypass_vy(dashed_status):
		left_dashed = dashed_status.get('left_dashed', False)
		right_dashed = dashed_status.get('right_dashed', False)
		left_count = dashed_status.get('left_count', 0)
		right_count = dashed_status.get('right_count', 0)

		if left_dashed:
			return blue_bypass_vy
		elif right_dashed:
			return -blue_bypass_vy
		if left_count > right_count:
			return blue_bypass_vy
		if right_count > left_count:
			return -blue_bypass_vy
		return blue_bypass_vy

	def _avoid_channel_obstacle(channel_label, phase_label, obstacle_kind):
		gray_status = gray_bar.get_bar_status()
		blue_status = blue_blocks.get_blocks_status()
		dashed_status = dashed_line.get_dashed_status()

		if gray_status.get('found'):
			if obstacle_kind != 'gray_bar':
				print(f"{channel_label} {phase_label} 发现限高杆，蹲下前行")
			move_with_pose(runner, msg, height=LOW_BODY_HEIGHT, pitch=0.0, duration=1.0)
			# 返回含持续时间的指令，确保机器人在蹲姿下前行足够时间通过限高杆
			return 'gray_bar', (forward_vx, 0.0, 0.0, gray_pass_time)
		if obstacle_kind == 'gray_bar':
			print(f"{channel_label} {phase_label} 限高杆通过，恢复正常高度")
			move_with_pose(runner, msg, height=NORMAL_BODY_HEIGHT, pitch=0.0, duration=1.0)
			obstacle_kind = None

		blue_count = blue_status.get('count', 0)
		if blue_count >= 2:
			bypass_vy = _choose_blue_bypass_vy(dashed_status)
			if obstacle_kind != 'blue_block':
				side_text = '左' if bypass_vy > 0 else '右'
				print(f"{channel_label} {phase_label} 发现蓝色方块，向{side_text}侧虚线绕行")
			move_with_pose(runner, msg, height=NORMAL_BODY_HEIGHT, pitch=0.0, duration=blue_bypass_time)
			# 返回含持续时间的侧移指令，侧移持续一定时间以绕过方块
			return 'blue_block', (0.0, bypass_vy, 0.0, blue_bypass_time)
		if obstacle_kind == 'blue_block':
			print(f"{channel_label} {phase_label} 蓝色方块通过")
			obstacle_kind = None

		return obstacle_kind, None

	try:
		for channel_idx in range(channel_count):
			channel_label = f"[TASK4][CH{channel_idx + 1}]"
			print(f"{channel_label} 进入通道")

			# 先识别并撞击通道中的目标物，完成后置 acc=True。
			acc = False
			obstacle_kind = None
			target_name = None
			target_frames = 0
			while not acc:
				obstacle_kind, obstacle_cmd = _avoid_channel_obstacle(channel_label, "进通道", obstacle_kind)
				if obstacle_cmd is not None:
					# obstacle_cmd may include an optional duration as the 4th element
					if len(obstacle_cmd) >= 4:
						send_vel(runner, msg, obstacle_cmd[0], obstacle_cmd[1], obstacle_cmd[2], obstacle_cmd[3])
					else:
						send_vel(runner, msg, obstacle_cmd[0], obstacle_cmd[1], obstacle_cmd[2])
					time.sleep(loop_dt)
					continue

				candidate_name, _ = _detect_front_target()
				if candidate_name is None:
					target_name = None
					target_frames = 0
				elif candidate_name == target_name:
					target_frames += 1
				else:
					target_name = candidate_name
					target_frames = 1

				if target_name is not None and target_frames >= target_frames_required:
					_hit_target(target_name, channel_label)
					acc = True
					break

				send_vel(runner, msg, forward_vx, 0.0, 0.0)
				time.sleep(loop_dt)

			if not acc:
				continue

			print(f"{channel_label} acc=true, 朝向-90度")
			rotate_with_imu(imu, runner, msg, -90, loop_dt, max_rate=0.8)

			# 继续前进，直到黄线出现在视野下侧 3/4 附近。
			ch_fi = False
			obstacle_kind = None
			line_frames = 0
			while not ch_fi:
				obstacle_kind, obstacle_cmd = _avoid_channel_obstacle(channel_label, "返程", obstacle_kind)
				if obstacle_cmd is not None:
					# obstacle_cmd may include an optional duration as the 4th element
					if len(obstacle_cmd) >= 4:
						send_vel(runner, msg, obstacle_cmd[0], obstacle_cmd[1], obstacle_cmd[2], obstacle_cmd[3])
					else:
						send_vel(runner, msg, obstacle_cmd[0], obstacle_cmd[1], obstacle_cmd[2])
					time.sleep(loop_dt)
					continue

				status = line_detector.get_line_status()
				image_h = status.get('image_h', 0)
				line_y = status.get('mid_y', 0.0)

				if status.get('found') and image_h > 0 and line_y >= image_h * line_trigger_ratio:
					line_frames += 1
				else:
					line_frames = 0

				if line_frames >= line_hold_frames:
					ch_fi = True
					break

				send_vel(runner, msg, forward_vx, 0.0, 0.0)
				time.sleep(loop_dt)

			print(f"{channel_label} ch_fi=true, 朝向90度")
			rotate_with_imu(imu, runner, msg, 90, loop_dt, max_rate=0.8)

			# 右移进入下一个通道。
			if channel_idx < channel_count - 1:
				print(f"{channel_label} 右移进入下一个通道")
				send_vel(runner, msg, 0.0, right_shift_vx, 0.0, 1.2)
				send_vel(runner, msg, 0.0, 0.0, 0.0, 0.2)

		print("[TASK4] 三个通道流程完成")

	except KeyboardInterrupt:
		pass
	finally:
		print("任务4完成，停止运动...")
		_finalize_task("task4", runner, msg, executor, spin_thread, set_stand=True)

def task5():
	runner = _get_runner()
	msg = robot_control_cmd_lcmt()

	print("初始化运动模式并开始视觉循迹...")

	# === 创建检测节点：黄线循迹 ===
	follower = LineFollower()
	imu = ImuReader()

	# 使用多线程执行器来管理 ROS 2 节点
	executor, spin_thread = _start_executor([follower, imu])

	time.sleep(3)

	# 模式11: 慢跑/连续迈步步态
	msg.mode = 11
	msg.gait_id = 27 # 对应行进控制(举例步态)
	msg.life_count += 1
	

	loop_dt = 0.05
	duration = 14
	duration2 = 53
	start_time = time.time()

	try:
		msg.step_height[0] = 0.1
		msg.step_height[1] = 0.1
		send_vel(runner, msg, 0.4, 0.0, 0.0, 1.0)  # 先前进一段，确保进入状态
		msg.step_height[0] = 0.06
		msg.step_height[1] = 0.06
		while time.time() - start_time < duration:
			vx, vy, vyaw = follower.get_velocity()
			send_vel(runner, msg, vx, vy, vyaw)
			time.sleep(loop_dt)
		rotate_with_imu(imu, runner, msg, 180, loop_dt, max_rate=0.8)
		while time.time() - start_time < duration2:
			vx, vy, vyaw = follower.get_velocity()
			send_vel(runner, msg, vx, vy, vyaw)
			time.sleep(loop_dt)
		msg.mode = 16
		msg.gait_id = 3
		send_vel(runner, msg, 0.0, 0.0, 0.0, 1.0)
		msg.mode = 16
		msg.gait_id = 1
		send_vel(runner, msg, 0.0, 0.0, 0.0, 1.0)
	finally:
		print("任务5完成，停止运动...")
		_finalize_task("task5", runner, msg, executor, spin_thread, set_stand=True)


def run_all(chain_mode=CHAIN_MODE_DEFAULT):
	global _CHAIN_MODE
	# 链式运行时不停止中间任务
	_CHAIN_MODE = chain_mode
	_stand_init()
	try:
		# task1()
		# task1_2()
		# task2()
		# task2_3()
		# task3()
		# task3_4()
		# task4()
		task5()
	finally:
		_CHAIN_MODE = False
		_stop_runner()

if __name__ == '__main__':
	run_all()
