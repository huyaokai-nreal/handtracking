import re
import json
import numpy as np
from collections import defaultdict

def extract_function_data(line):
    # 检查必要字段
    if "Name" not in line or "Line" not in line or "fun" not in line or "cost" not in line:
        return None, None
    
    # 排除特定函数
    if "Calculator::Process" in line:
        return None, None
    
    # 提取函数名（使用更健壮的正则）
    fun_match = re.search(r'\[fun:"?([^"\]]+)"?\]', line)
    if not fun_match:
        return None, None
    function_name = fun_match.group(1)
    
    # 提取时间字符串（带单位处理）
    time_match = re.search(r'\[cost:([\d.]+)([a-zA-Z]+)?\]', line)
    if not time_match:
        return None, None
    
    try:
        time_val = float(time_match.group(1))
        unit = time_match.group(2).lower()
        
        # 单位转换
        if unit in ['s']:  # 秒转毫秒
            time_val *= 1000
        elif unit in ['us', 'µs']:  # 微秒转毫秒
            time_val /= 1000
        elif unit in ['ns']:  # 纳秒转毫秒
            time_val /= 1000000
        # 其他情况（ms或无单位）默认毫秒
        return function_name, time_val
    except ValueError:
        return None, None

# 其余函数保持不变
def process_log_file(file_path):
    function_data = defaultdict(list)
    with open(file_path, 'r') as file:
        for line in file:
            function_name, execution_time = extract_function_data(line)
            if function_name is not None and execution_time is not None:
                function_data[function_name].append(execution_time)
    return function_data

def calculate_statistics(time_list):
    if not time_list:
        return {}
    time_array = np.array(time_list)
    return {
        'mean': round(float(np.mean(time_array)), 3),
        'std': round(float(np.std(time_array)), 3),
        'min': round(float(np.min(time_array)), 3),
        'max': round(float(np.max(time_array)), 3),
        '95per': round(float(np.percentile(time_array, 95)), 3)
    }

def generate_output_json(function_data):
    result = {"calculators": {}}
    for function_name, time_list in function_data.items():
        stats = calculate_statistics(time_list)
        if stats:
            result["calculators"][function_name] = stats
    return result

def main():
    import sys
    if len(sys.argv) < 2:
        print("Usage: python script.py <log_file_path>")
        return
    file_path = sys.argv[1]
    function_data = process_log_file(file_path)
    output_json = generate_output_json(function_data)
    print(json.dumps(output_json, indent=4))

if __name__ == "__main__":
    main()