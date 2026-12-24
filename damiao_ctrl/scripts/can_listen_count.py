"""USB-CANで線の上を流れるCANフレームを数える(聞くだけ。何も送らない)
使い方: python3 can_listen_count.py <USB-CANのポート> [秒]
USB-CANは終端抵抗を付けずにロボットのCAN線に足す。
BR独ステ4輪(中継)の調査用(2026-12-24)。CAN IDごとに1秒あたりの数を出す。"""
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dm_usbcan_param import UsbCan  # noqa: E402

port = sys.argv[1]
sec = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
bus = UsbCan(port)
bus.recv(0.2)  # 古い受信を捨てる
frames = bus.recv(sec)
count = Counter(can_id for can_id, _ in frames)


def name(i):
    if 0x380 <= i < 0x3C0:
        return f"中継の帰還 ノード番号{(i - 0x380) // 8} {(i - 0x380) % 8}通目"
    if 0x300 <= i < 0x340:
        return f"中継の指令 ノード番号{(i - 0x300) // 8} {(i - 0x300) % 8}通目"
    if 0x021 <= i <= 0x028:
        return f"ESC {i - 0x20} の返事"
    if 0x001 <= i <= 0x008:
        return f"ESC {i} への脱力・有効化など"
    if 0x101 <= i <= 0x108:
        return f"ESC {i - 0x100} への角度の指令"
    if 0x201 <= i <= 0x208:
        return f"ESC {i - 0x200} への速度の指令"
    if i == 0x7FF:
        return "ESCの設定の読み書き"
    return "?"


print(f"{sec:.1f}秒で {len(frames)} 通(1秒あたり {len(frames) / sec:.0f} 通)")
for i in sorted(count):
    print(f"  0x{i:03X}: {count[i] / sec:6.1f} 通/秒  {name(i)}")
