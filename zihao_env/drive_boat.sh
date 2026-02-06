#!/bin/bash
# 让船匀速前进的简单脚本
# 使用 gz topic 直接向 Gazebo 发送推进器命令

echo "=== 船只匀速前进控制 ==="
echo "按 Ctrl+C 停止"
echo ""

# 推进器推力值 (范围大约 -1000 到 1000)
# 500 = 慢速前进, 1000 = 中速前进, 2000 = 快速前进
THRUST=${1:-1000}  # 可以通过参数设置推力，默认1000

echo "推力值: $THRUST"
echo "用法: $0 [推力值]"
echo "  例如: $0 500   # 慢速"
echo "  例如: $0 2000  # 快速"
echo ""
echo "开始发送推力命令..."

COUNT=0
while true; do
    # 左推进器
    gz topic -t /wamv/thrusters/left/thrust -m gz.msgs.Double -p "data: $THRUST" 2>/dev/null
    # 右推进器  
    gz topic -t /wamv/thrusters/right/thrust -m gz.msgs.Double -p "data: $THRUST" 2>/dev/null
    
    COUNT=$((COUNT + 1))
    if [ $((COUNT % 50)) -eq 0 ]; then
        echo "已发送 $COUNT 次推力命令 (推力=$THRUST)"
    fi
    
    sleep 0.1
done
