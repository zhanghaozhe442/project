# 同心圆环检测结果
std_msgs/Header header
bool detected           # 是否检测到圆环
float64 center_x        # 圆心X像素坐标
float64 center_y        # 圆心Y像素坐标
float64 radius          # 圆环半径(像素)
float64 offset_x        # 圆心相对画面中心X偏移(像素)
float64 offset_y        # 圆心相对画面中心Y偏移(像素)
float64 distance        # 偏移距离(像素)
int32 ring_count        # 检测到的同心圆环数量
string color            # 检测到的颜色 (red/green/blue/unknown)
bool stable             # 检测结果是否稳定
float64 yaw_angle       # 基于三个圆环圆心计算的偏航角(度), 正=右偏, 负=左偏
