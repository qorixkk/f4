/**
 * @file alg_fuzzy.c
 * @brief 双输入、多输出零阶 Sugeno 模糊推理器 (纯 C 移植自 H7_BSP)
 *
 * 推理流程：
 *   1. 初始化阶段（ALG_Fuzzy_Sugeno_Init）：
 *      校验双轴节点严格递增且有限、规则表总长度一致、全部规则值非 NaN/Inf；
 *   2. 在线推理阶段（ALG_Fuzzy_Sugeno_Calculate）：
 *      a) 对 input_1 / input_2 分别做 O(log N) 二分查找，定位所在区间 [nodes[idx], nodes[idx+1]]
 *         并计算右端点隶属度 ratio ∈ [0, 1]（左端点隶属度自然为 1 - ratio）；
 *      b) 根据 2×2 激活网格索引取出 4 条规则后件 rule_00 / rule_01 / rule_10 / rule_11；
 *      c) 对每个输出通道执行二维双线性插值（等价于乘积推理 + 归一化加权平均解模糊）。
 */

#include "alg_fuzzy.h"

/**
 * @brief 校验单轴隶属函数节点数组：非空、至少 2 个节点、全部有限且严格递增
 */
static bool fuzzy_check_nodes(const float *nodes, uint16_t count)
{
    if (nodes == NULL || count < 2U)
    {
        return false;
    }
    for (uint16_t i = 0; i < count; ++i)
    {
        if (alg_is_invalid_float(nodes[i]))
        {
            return false;
        }
        if (i > 0U)
        {
            /* 同时校验相邻区间宽度本身未发生浮点上溢且严格大于 0，避免后续插值除零 */
            const float width = nodes[i] - nodes[i - 1U];
            if (alg_is_invalid_float(width) || width <= 0.0f)
            {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief 二分查找输入值所属区间，并计算区间内归一化位置 ratio ∈ [0, 1]
 * @param nodes 严格递增的节点数组
 * @param count 节点总数（>= 2）
 * @param input 当前输入值
 * @param ratio 输出参数：右端点隶属度 (input - nodes[low]) / (nodes[low+1] - nodes[low])
 * @return      区间左端点下标 low ∈ [0, count - 2]
 */
static uint16_t fuzzy_find_interval(const float *nodes, uint16_t count, float input, float *ratio)
{
    /* 超出左边界：饱和钳位到第 0 个节点（左权重 1，右权重 0） */
    if (input <= nodes[0])
    {
        *ratio = 0.0f;
        return 0U;
    }
    /* 超出右边界：饱和钳位到最后一个节点（在末区间 [count-2, count-1] 上取右权重 1） */
    if (input >= nodes[count - 1U])
    {
        *ratio = 1.0f;
        return (uint16_t)(count - 2U);
    }

    /* 二分收缩区间，循环结束时满足 high == low + 1 且 nodes[low] <= input < nodes[high] */
    uint16_t low = 0U;
    uint16_t high = (uint16_t)(count - 1U);
    while ((uint16_t)(high - low) > 1U)
    {
        const uint16_t mid = (uint16_t)(low + (high - low) / 2U);
        if (input < nodes[mid])
        {
            high = mid;
        }
        else
        {
            low = mid;
        }
    }
    *ratio = (input - nodes[low]) / (nodes[high] - nodes[low]);
    return low;
}

/**
 * @brief 初始化零阶 Sugeno 模糊推理器并完成全量表数据合法性检查
 */
bool ALG_Fuzzy_Sugeno_Init(ALG_Fuzzy_Sugeno_t *fuzzy, const ALG_Fuzzy_Sugeno_Config_t *config)
{
    if (fuzzy == NULL || config == NULL || config->rule_table == NULL || config->output_count == 0U ||
        !fuzzy_check_nodes(config->input_1_nodes, config->input_1_count) ||
        !fuzzy_check_nodes(config->input_2_nodes, config->input_2_count))
    {
        return false;
    }

    /* 使用 uint64_t 计算期望表长，防止三数相乘在 32 位下发生整数溢出 */
    const uint64_t expected_len = (uint64_t)config->input_1_count *
                                  (uint64_t)config->input_2_count *
                                  (uint64_t)config->output_count;
    if (expected_len != (uint64_t)config->rule_table_length)
    {
        return false;
    }

    /* 启动期一次性扫描规则表，拦截任何 NaN/Inf，避免在线推理时输出污染 */
    for (uint32_t i = 0; i < config->rule_table_length; ++i)
    {
        if (alg_is_invalid_float(config->rule_table[i]))
        {
            return false;
        }
    }

    /* 拷贝配置结构体（注意：内部数组指针为浅拷贝，调用方需保证静态存储期） */
    fuzzy->config = *config;
    return true;
}

/**
 * @brief 执行双输入、多输出零阶 Sugeno 模糊推理
 */
bool ALG_Fuzzy_Sugeno_Calculate(const ALG_Fuzzy_Sugeno_t *fuzzy, float input_1, float input_2, float *out)
{
    /* 1. 入口安全检查 */
    if (fuzzy == NULL || fuzzy->config.rule_table == NULL || out == NULL ||
        alg_is_invalid_float(input_1) || alg_is_invalid_float(input_2))
    {
        return false;
    }

    /* 2. 模糊化：在两个输入轴上定位激活区间与隶属度比例 */
    float ratio_1 = 0.0f;
    float ratio_2 = 0.0f;
    const uint16_t index_1 = fuzzy_find_interval(fuzzy->config.input_1_nodes,
                                                 fuzzy->config.input_1_count, input_1, &ratio_1);
    const uint16_t index_2 = fuzzy_find_interval(fuzzy->config.input_2_nodes,
                                                 fuzzy->config.input_2_count, input_2, &ratio_2);

    /*
     * 3. 定位 2×2 激活规则在扁平规则表 [i1][i2][k] 中的首地址：
     *    - rule_00 -> [index_1    ][index_2    ]
     *    - rule_01 -> [index_1    ][index_2 + 1]
     *    - rule_10 -> [index_1 + 1][index_2    ]
     *    - rule_11 -> [index_1 + 1][index_2 + 1]
     */
    const uint32_t offset = ((uint32_t)index_1 * fuzzy->config.input_2_count + index_2) *
                            fuzzy->config.output_count;
    const uint32_t stride = (uint32_t)fuzzy->config.input_2_count * fuzzy->config.output_count;

    const float *rule_00 = fuzzy->config.rule_table + offset;
    const float *rule_01 = rule_00 + fuzzy->config.output_count;
    const float *rule_10 = rule_00 + stride;
    const float *rule_11 = rule_10 + fuzzy->config.output_count;

    /* 4. 规则聚合与解模糊：逐通道先沿 input_1 线性插值，再沿 input_2 线性插值 */
    for (uint16_t i = 0; i < fuzzy->config.output_count; ++i)
    {
        const float low = (1.0f - ratio_1) * rule_00[i] + ratio_1 * rule_10[i];
        const float high = (1.0f - ratio_1) * rule_01[i] + ratio_1 * rule_11[i];
        out[i] = (1.0f - ratio_2) * low + ratio_2 * high;
    }
    return true;
}
