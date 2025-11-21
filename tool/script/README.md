# 说明：tool/script目录下存放aisdk中常用的脚本文件

## 1.time_cost.py
- **Cmd**: python time_cost.py aisdk.log
- **Description**: 计算单个函数或者代码片段耗时的工具。
- **Usage**: 在{}内第一行，定义类似于TIMER_ONCE_WITH_TAG("xxx");这样的代码，"xxx"不能和其他TIMER_ONCE_WITH_TAG("")代码里面的TAG重复，必须是独一无二的。之后重新编译代码，获取log(aisdk.log)，执行脚本即可。执行结果中会显示{}里面函数的平均耗时。

## 2.pipeline_time_cost.py
- **Cmd**: python pipeline_time_cost.py aisdk.log
- **Description**: 专门计算pipeline耗时的工具，计算每个节点的平均耗时和pipeline总耗时。
- **Usage**: 设置aisdk/CmakeList.txt中ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME和ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME为ON，之后重新编译代码，获取log（aisdk.log），执行脚本即可。

## 3.eval_aisdk_times.py
- **Usage**: python eval_aisdk_times.py aisdk.log
- **Description**: 计算耗时的工具（老工具，现在基本不使用）aisdk.log是获取到的日志文件。

