import json
from collections import defaultdict

import click
import matplotlib.pyplot as plt
import numpy as np


def extract_function_data(line):
    if '[fun:' in line and '[cost:' in line:
        function_name = line.split('[fun:')[1].split(']')[0]
        execution_time = float(line.split('[cost:')[1].split('ms]')[0])
        return function_name, execution_time
    return None, None


def calculate_execution_time_state(file_path):
    function_data = defaultdict(lambda: {'time': [], 'count': 0})

    with open(file_path, 'r') as file:
        for line in file:
            function_name, execution_time = extract_function_data(line)
            if function_name is not None and execution_time is not None:
                function_data[function_name]['time'].append(execution_time)
                function_data[function_name]['count'] += 1

    return function_data


def process(file_path, json_path, figure_path=''):
    data_times = calculate_execution_time_state(file_path)
    graph_time = data_times['XGraph::inference']['time']
    data_size = len(graph_time)
    bottom = np.zeros(data_size)
    if figure_path:
        x = np.linspace(0, data_size, data_size)
        plt.figure()
        plt.plot(x[::10], graph_time[::10], label='graph_time')
    result = dict(
        calculators=dict(),
        graph_time=dict(),
        graph_delta=dict(),
        calculator_sum=dict())
    result['graph_time']['mean'] = float(np.mean(graph_time))
    result['graph_time']['std'] = float(np.std(graph_time))
    result['graph_time']['min'] = float(np.min(graph_time))
    result['graph_time']['max'] = float(np.max(graph_time))
    result['graph_time']['95per'] = float(np.percentile(graph_time, 95))
    for function_name, time_data in data_times.items():
        func_data = dict()
        time_data = np.array(time_data['time'])[:data_size]
        if function_name.endswith('Calculator::Process'):
            if figure_path:
                x = np.linspace(0, data_size, data_size)[:time_data.shape[0]]
                plt.bar(
                    x,
                    time_data,
                    bottom=bottom[:time_data.shape[0]],
                    label=function_name)
            bottom[:time_data.shape[0]] += time_data
            func_data['mean'] = round(float(np.mean(time_data)), 3)
            func_data['std'] = round(float(np.std(time_data)), 3)
            func_data['min'] = round(float(np.min(time_data)), 3)
            func_data['max'] = round(float(np.max(time_data)), 3)
            func_data['95per'] = round(float(np.percentile(time_data, 95)), 3)
            result['calculators'][function_name] = func_data
    time_data = bottom
    result['calculator_sum']['mean'] = round(float(np.mean(time_data)), 3)
    result['calculator_sum']['std'] = round(float(np.std(time_data)), 3)
    result['calculator_sum']['min'] = round(float(np.min(time_data)), 3)
    result['calculator_sum']['max'] = round(float(np.max(time_data)), 3)
    result['calculator_sum']['95per'] = round(float(np.percentile(time_data, 95)), 3)
    graph_cost = graph_time - bottom
    time_data = graph_cost
    result['graph_delta']['mean'] = round(float(np.mean(time_data)), 3)
    result['graph_delta']['std'] = round(float(np.std(time_data)), 3)
    result['graph_delta']['min'] = round(float(np.min(time_data)), 3)
    result['graph_delta']['max'] = round(float(np.max(time_data)), 3)
    result['graph_delta']['95per'] = round(float(np.percentile(time_data, 95)), 3)
    if figure_path:
        plt.legend()
        plt.title('time cost')
        plt.xlabel('time')
        plt.ylabel('ms')
        plt.savefig(figure_path)
    print(json.dumps(result, indent=4))
    with open(json_path, 'w') as f:
        json.dump(result, f)


@click.command()
@click.argument('log_path')
@click.option(
    '--output-path',
    '-o',
    type=str,
    default='aisdk_time_cost.json',
    help='结果文件路径')
@click.option(
    '--figure-path', '-fp', type=str, default='', help='图像输出地址, 非空才绘制')
def main(log_path, output_path, figure_path):
    process(log_path, output_path, figure_path)


if __name__ == '__main__':
    main()
