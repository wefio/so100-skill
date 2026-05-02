"""SO100 一次性校准脚本 — 需要手动移动机械臂，仅需运行一次。"""
import sys
sys.path.insert(0, "/home/ros/lerobot/src/lerobot")

from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig

if len(sys.argv) < 2:
    print("Usage: python3 calibrate_so100.py <port>", file=sys.stderr)
    print("Example: python3 calibrate_so100.py /dev/ttyACM1", file=sys.stderr)
    sys.exit(1)
port = sys.argv[1]
print(f"Port: {port}")
bot = SO100Follower(SO100FollowerConfig(port=port, id='SO100', use_degrees=True))

print("正在连接...")
bot.connect()  # 交互式校准
print(f"\n校准完成！is_calibrated={bot.is_calibrated}")
print(f"校准文件: {bot.calibration_fpath}")
bot.disconnect()
