#!/usr/bin/env python3
"""独立测试：环内ROI+数字缓存放置，YOLO抓回；默认连接ttyACM0，--preview只预览。"""
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from agv_vision.ring_process_task import main

if __name__=='__main__':
    main()
