/**
 * @file alg_fuzzy.cpp
 * @brief 双输入、多输出零阶 Sugeno 模糊推理器实现（纯 C++20）
 */

#include "alg_fuzzy.hpp"
#include "alg_common.hpp"

namespace alg {

/**
 * @brief 校验隶属度节点数组非空、数量 >= 2、全部有限且严格递增
 */
bool FuzzySugeno::checkNodes(const float *nodes, uint16_t count)
{
    if (nodes == nullptr || count < 2U)
    {
        return false;
    }
    for (uint16_t i = 0; i < count; ++i)
    {
        if (isInvalidFloat(nodes[i]))
        {
            return false;
        }
        if (i > 0U)
        {
            const float width = nodes[i] - nodes[i - 1U];
            if (isInvalidFloat(width) || width <= 0.0f)
            {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief 二分查找输入值所落入的相邻节点区间 [nodes[low], nodes[low+1]] 及归一化插值比例
 * @param nodes 严格递增节点数组
 * @param count 节点个数
 * @param input 当前输入值（超出端点时自动钳位到首尾区间）
 * @param ratio 输出区间内归一化位置 ∈ [0, 1]（对应相邻两三角形隶属度函数的权重）
 * @return 区间左端点索引 low
 */
uint16_t FuzzySugeno::findInterval(const float *nodes, uint16_t count, float input, float &ratio)
{
    /* 超出论域左右边界时钳位到端点，不外推 */
    if (input <= nodes[0])
    {
        ratio = 0.0f;
        return 0U;
    }
    if (input >= nodes[count - 1U])
    {
        ratio = 1.0f;
        return static_cast<uint16_t>(count - 2U);
    }

    /* 二分定位相邻节点区间 */
    uint16_t low = 0U;
    uint16_t high = static_cast<uint16_t>(count - 1U);
    while (static_cast<uint16_t>(high - low) > 1U)
    {
        const uint16_t mid = static_cast<uint16_t>(low + (high - low) / 2U);
        if (input < nodes[mid])
        {
            high = mid;
        }
        else
        {
            low = mid;
        }
    }
    ratio = (input - nodes[low]) / (nodes[high] - nodes[low]);
    return low;
}

/**
 * @brief 构造零阶 Sugeno 模糊推理器并校验规则表配置
 */
FuzzySugeno::FuzzySugeno(const Config &config)
{
    init(config);
}

/**
 * @brief 初始化并校验两路输入节点数组与扁平化规则表（维度与浮点有限性）
 * @return 配置合法返回 true
 */
bool FuzzySugeno::init(const Config &config)
{
    if (config.rule_table == nullptr || config.output_count == 0U ||
        !checkNodes(config.input_1_nodes, config.input_1_count) ||
        !checkNodes(config.input_2_nodes, config.input_2_count))
    {
        return false;
    }

    /* 使用 64 位乘法防止表长校验溢出 */
    const uint64_t expected_len = static_cast<uint64_t>(config.input_1_count) *
                                  static_cast<uint64_t>(config.input_2_count) *
                                  static_cast<uint64_t>(config.output_count);
    if (expected_len != static_cast<uint64_t>(config.rule_table_length))
    {
        return false;
    }

    for (uint32_t i = 0; i < config.rule_table_length; ++i)
    {
        if (isInvalidFloat(config.rule_table[i]))
        {
            return false;
        }
    }

    config_ = config;
    return true;
}

/**
 * @brief 执行双输入多输出零阶 Sugeno 模糊推理（等价于 4 条激活规则的双线性加权平均）
 * @param input_1 第一路输入（例如误差 e）
 * @param input_2 第二路输入（例如误差变化率 ec）
 * @param out     输出数组指针（长度须 >= output_count）
 * @return 推理成功返回 true，未初始化或输入非法返回 false
 */
bool FuzzySugeno::calculate(float input_1, float input_2, float *out) const
{
    if (config_.rule_table == nullptr || out == nullptr ||
        isInvalidFloat(input_1) || isInvalidFloat(input_2))
    {
        return false;
    }

    /* 1. 模糊化：定位两路输入所属相邻区间并计算隶属度比例 */
    float ratio_1 = 0.0f;
    float ratio_2 = 0.0f;
    const uint16_t index_1 = findInterval(config_.input_1_nodes, config_.input_1_count, input_1, ratio_1);
    const uint16_t index_2 = findInterval(config_.input_2_nodes, config_.input_2_count, input_2, ratio_2);

    /* 2. 定位 2x2 激活规则单元在扁平规则表中的 4 个角点指针 */
    const uint32_t offset = (static_cast<uint32_t>(index_1) * config_.input_2_count + index_2) *
                            config_.output_count;
    const uint32_t stride = static_cast<uint32_t>(config_.input_2_count) * config_.output_count;

    const float *rule_00 = config_.rule_table + offset;
    const float *rule_01 = rule_00 + config_.output_count;
    const float *rule_10 = rule_00 + stride;
    const float *rule_11 = rule_10 + config_.output_count;

    /* 3. 解模糊：因规范化三角隶属度权重和恒为 1，乘积推理直接化简为双线性插值 */
    for (uint16_t i = 0; i < config_.output_count; ++i)
    {
        const float low = (1.0f - ratio_1) * rule_00[i] + ratio_1 * rule_10[i];
        const float high = (1.0f - ratio_1) * rule_01[i] + ratio_1 * rule_11[i];
        out[i] = (1.0f - ratio_2) * low + ratio_2 * high;
    }
    return true;
}

} // namespace alg
