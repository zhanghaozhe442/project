# 视觉系统状态
std_msgs/Header header
string mode             # 当前模式: idle/qr_scan/ring_detect/color_detect
bool qr_done            # 二维码扫描完成
bool qr_success         # 二维码扫描成功
string qr_data          # 二维码数据
bool ring_locked        # 圆环锁定(稳定检测)
float64 fps             # 当前帧率
string status_msg       # 状态描述
