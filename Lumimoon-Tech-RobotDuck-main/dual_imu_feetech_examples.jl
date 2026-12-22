# 逐行运行示例：先加载函数，再按需运行连接、标定和一种控制入口。
# 控制入口会打开窗口；点击“开始控制”后才开始跟踪。不要一次运行整份文件。
# 新固件默认二进制 IMU 输出：先重新烧录 esp32_dual_imu_feetech_bridge.ino，
# 再重新加载下面的函数文件并连接。旧 ASCII 固件也能读取，控制函数调用不变。
include(joinpath(@__DIR__, "dual_imu_feetech_test.jl"))

# ESP32 串口默认取第二个 COM；如不一致，修改函数文件中的 ESP32_PORT_OVERRIDE。
controller = open_controller()
imu_data = read_imu_pair!(controller; seconds=2.0)

# 当前轴向角偏差排查的第一步：只画两只 IMU 上报的绝对姿态。
# 选中并运行下一行；转动 IMU 或机械臂时观察 RGB 三轴是否按实物变化。
# 此入口不发送舵机命令，不做滤波、对齐、轴映射或 PCC 拟合。
raw_orientation_test = pcc_imu_raw_orientation_test!(controller)
# 观察完成后点击窗口中的“停止读取”，再继续运行其他测试。

# 独立手动拟合测试，不需要运行下面的弯曲标定或轨迹控制入口。
# 打开窗口即读取 IMU 并开始拟合，不驱动电机；启动姿态会被当成拟合零位。
# 最好在两段回直、轴向中位时打开；若要重新设零位，点击窗口中的重设按钮。
# 拖动四个滑轨，实时比较橙色 PCC 臂形与样机；结束或紧急停止后再运行其他控制入口。
manual_fit = pcc_imu_manual_fit_test!(controller)

# 第一段：弯曲电机 1 / IMU1；第二段：弯曲电机 2 / IMU2。
# 标定会点动弯曲电机。启动圆轨迹前先运行这两行。
# 标定点动及回程速度 20 RPM；每程至少允许 10 s，低速大行程会自动延长。
first_calibration = calibrate_imu_servo!(controller; servo_id=1, imu_id=1, speed_rpm=1.0, move_timeout_s=20.0)
second_calibration = calibrate_imu_servo!(controller; servo_id=2, imu_id=2, relative_to_imu_id=1, speed_rpm=3.0, move_timeout_s=20.0)

# 双段固定角度反馈，仅控制两台弯曲电机；轴向关节保持固定。
dual_tracking = dual_imu_feedback!(controller, first_calibration, second_calibration; first_target_deg=0.0, second_target_deg=0.0, speed_rpm=(100.0, 20.0), max_step_ticks=(800, 800), max_excursion_ticks=7*TICKS_PER_TURN, kp=(0.1, 0.08), ki=(0.001, 0.001), kd=(0.001, 0.001), loop_pause=0.02, assume_axial_fixed=true)

# PCC 轨迹参考不打开串口、不驱动电机；窗口内可选圆形、矩形或空间波浪圆。
# 空间波浪圆沿 Y 方向起伏 15 mm；三种轨迹均用 30 秒接近、4 秒停留、120 秒跟踪。
# 目标角使用连续速度插值；矩形在角点减速到零再转向，圆形平滑启停。
circle_reference = make_circle_reference(bend_sides=(-1, -1), wave_height_mm=15.0)

# 实时绘图版本：窗口中可选三种轨迹或输入两段固定角度；也可结束、紧急停止和回中回直。
# 固定角度控制与回中回直可直接启动；轨迹跟踪前需在直态记录四元数。
# 弯曲默认启用动态位置/速度：speed_rpm 为上限，不是每次固定速度。
# 调节参数可加到下面的调用：bend_motion_time_s=0.10（越大越柔和、滞后可能更大），
# bend_speed_slew_rpm_s=150.0（速度上限每秒变化量），
# bend_position_correction_s=0.15（编码器校正时间常数），bend_feedforward_gain=1.0。
# 位置仍每 0.25 s 查询；max_step_ticks 同时限制目标领先最近编码器反馈的距离。
# 对照旧版时传入 bend_dynamic_motion=false；不要同时运行两个控制窗口。
# 轴向轨迹默认动态速度/时间：axial_dynamic_motion=true，
# axial_lookahead_s=0.10，axial_catchup_s=0.20，
# axial_max_speed_deg_s=60.0，axial_acceleration_deg_s2=180.0。
# 日志会显示两段轴向插补速度及每条指令时间（不是实测速度）。
# axial_manual_move_ms 仅用于手动/回中及 axial_dynamic_motion=false 的旧模式。
circle_tracking = pcc_circle_feedback!(controller, first_calibration, second_calibration; circle_reference, axial_signs=(1, 1), speed_rpm=(30.0, 50.0), max_step_ticks=(300, 500), max_excursion_ticks=7*TICKS_PER_TURN, kp=(0.2, 0.2), ki=(0.01, 0.01), kd=(0.003, 0.003), approach_kp=(0.18, 0.2), approach_ki=(0.008, 0.008), approach_kd=(0.003, 0.003), gain_blend_s=0.8, loop_pause=0.001, axial_manual_move_ms=50, axial_acceleration_deg_s2=20.0)

# 离线绘图版本：轨迹跟踪时只采样与控制，结束后在同一窗口一次性绘制结果。
# 与上面的实时版本二选一，不要同时启动两个窗口。
offline_circle_tracking = pcc_circle_feedback_offline!(controller, first_calibration, second_calibration; circle_reference, axial_signs=(1, 1), speed_rpm=(30.0, 50.0), max_step_ticks=(300, 500), max_excursion_ticks=7*TICKS_PER_TURN, kp=(0.2, 0.2), ki=(0.01, 0.01), kd=(0.003, 0.003), approach_kp=(0.18, 0.2), approach_ki=(0.008, 0.008), approach_kd=(0.003, 0.003), gain_blend_s=0.8, loop_pause=0.001, axial_manual_move_ms=50, axial_acceleration_deg_s2=20.0)

# 测试结束后关闭 ESP32 USB 串口。
close(controller)
