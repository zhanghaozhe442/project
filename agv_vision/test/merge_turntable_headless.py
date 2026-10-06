#!/usr/bin/env python3
"""顺序闭环TensorRT无窗口入口，默认视频8080；--seq '123+321'。"""
from headless_tools import headless_main

if __name__ == '__main__':
    headless_main('merge_turntable')
