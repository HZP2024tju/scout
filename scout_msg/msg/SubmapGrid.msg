uint32 id
uint32 width          # 列数
uint32 lenth         # 行数
float32 resolution    # 米/格
int32 min_x           # 裁剪后左下角格子 x（原栅格坐标）
int32 min_y           # 裁剪后左下角格子 y
int8[] data           # 占用 0~100，扁平化栅格  这里是按从左上到右下的规定存储来减小主机开销