#!/bin/bash

# LCM代码重新生成脚本
# 使用方法：./regenerate_lcm.sh [specific_file.lcm] 或 ./regenerate_lcm.sh (重新生成所有)

echo "=== LCM代码重新生成脚本 ==="

# 检查lcm-gen是否已安装
if ! command -v lcm-gen &> /dev/null; then
    echo "错误: lcm-gen 未安装！请先安装LCM工具包"
    exit 1
fi

# 进入lcm_types目录
cd "$(dirname "$0")"

# 如果指定了特定文件，只重新生成该文件
if [ $# -eq 1 ]; then
    LCM_FILE="$1"
    if [ -f "$LCM_FILE" ]; then
        echo "重新生成: $LCM_FILE"
        
        # 生成C++头文件
        lcm-gen -x "$LCM_FILE"
        echo "  ✓ 生成C++文件: ${LCM_FILE%.lcm}.hpp"
        
        # 生成Python文件
        lcm-gen -p "$LCM_FILE"
        echo "  ✓ 生成Python文件: ${LCM_FILE%.lcm}.py"
    else
        echo "错误: 文件 $LCM_FILE 不存在"
        exit 1
    fi
else
    # 重新生成所有LCM文件
    echo "重新生成所有LCM文件..."
    
    for lcm_file in *.lcm; do
        if [ -f "$lcm_file" ]; then
            echo "处理: $lcm_file"
            
            # 生成C++头文件
            lcm-gen -x "$lcm_file"
            echo "  ✓ C++: ${lcm_file%.lcm}.hpp"
            
            # 生成Python文件
            lcm-gen -p "$lcm_file"
            echo "  ✓ Python: ${lcm_file%.lcm}.py"
        fi
    done
fi

echo "=== LCM代码重新生成完成 ==="
echo ""
echo "接下来的步骤:"
echo "1. 检查生成的文件是否正确"
echo "2. 重新编译C++项目: cd ../unitree_legged_sdk_bin && ./make.sh"
echo "3. 重启Python程序以使用新的LCM定义"
