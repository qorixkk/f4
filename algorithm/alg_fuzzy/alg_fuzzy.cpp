/**
 * @file alg_fuzzy.cpp
 * @brief 双输入、多输出零阶 Sugeno 模糊推理器实现（纯 C++20）
 */

#include "alg_fuzzy.hpp"
#include "alg_common.hpp"

namespace alg {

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

uint16_t FuzzySugeno::findInterval(const float *nodes, uint16_t count, float input, float &ratio)
{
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

FuzzySugeno::FuzzySugeno(const Config &config)
{
    init(config);
}

bool FuzzySugeno::init(const Config &config)
{
    if (config.rule_table == nullptr || config.output_count == 0U ||
        !checkNodes(config.input_1_nodes, config.input_1_count) ||
        !checkNodes(config.input_2_nodes, config.input_2_count))
    {
        return false;
    }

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

bool FuzzySugeno::calculate(float input_1, float input_2, float *out) const
{
    if (config_.rule_table == nullptr || out == nullptr ||
        isInvalidFloat(input_1) || isInvalidFloat(input_2))
    {
        return false;
    }

    float ratio_1 = 0.0f;
    float ratio_2 = 0.0f;
    const uint16_t index_1 = findInterval(config_.input_1_nodes, config_.input_1_count, input_1, ratio_1);
    const uint16_t index_2 = findInterval(config_.input_2_nodes, config_.input_2_count, input_2, ratio_2);

    const uint32_t offset = (static_cast<uint32_t>(index_1) * config_.input_2_count + index_2) *
                            config_.output_count;
    const uint32_t stride = static_cast<uint32_t>(config_.input_2_count) * config_.output_count;

    const float *rule_00 = config_.rule_table + offset;
    const float *rule_01 = rule_00 + config_.output_count;
    const float *rule_10 = rule_00 + stride;
    const float *rule_11 = rule_10 + config_.output_count;

    for (uint16_t i = 0; i < config_.output_count; ++i)
    {
        const float low = (1.0f - ratio_1) * rule_00[i] + ratio_1 * rule_10[i];
        const float high = (1.0f - ratio_1) * rule_01[i] + ratio_1 * rule_11[i];
        out[i] = (1.0f - ratio_2) * low + ratio_2 * high;
    }
    return true;
}

} // namespace alg
