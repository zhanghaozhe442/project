# 二维码识别结果
std_msgs/Header header
bool detected          # 是否成功识别
string data            # 原始二维码内容 (如 "452+321+254+312")
int32[3] batch1_colors # 第一批物料颜色编号 [4,5,2]
int32[3] batch1_positions # 第一批放置位置 [3,2,1]
int32[3] batch2_colors # 第二批物料颜色编号 [2,5,4]
int32[3] batch2_positions # 第二批放置位置 [3,1,2]
bool parse_ok          # 解析是否成功
float64 confidence     # 识别置信度
