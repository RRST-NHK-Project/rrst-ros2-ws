"""ESP32のUSBを直接読んで、DEVICE_IDごとのフレームの数を数える(読むだけ。何も送らない)
使い方: python3 usb_frame_count.py <ESP32のポート> [秒]
BR独ステ4輪(中継)の調査用(2026-12-24)。ros2canを止めてから使う。"""
import os
import sys
import time
from collections import Counter

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "ros2can"))
from ros2can.frame_codec import FrameParser  # noqa: E402

port = sys.argv[1]
sec = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
ser = serial.Serial(port, 115200, timeout=0.01)
time.sleep(0.5)
ser.reset_input_buffer()
parser = FrameParser()
count = Counter()
nbytes = 0
end = time.monotonic() + sec
while time.monotonic() < end:
    data = ser.read(4096)
    nbytes += len(data)
    if data:
        parser.feed(data)
        while True:
            f = parser.pop_frame()
            if f is None:
                break
            count[f[0]] += 1
ser.close()
print(f"{sec:.1f}秒で {nbytes} バイト({nbytes / sec / 1000:.1f} kB/秒)、チェックサム不一致 {parser.checksum_errors}、"
      f"捨てたバイト {parser.dropped_bytes}")
for i in sorted(count):
    print(f"  DEVICE_ID {i}: {count[i] / sec:6.1f} 個/秒")
