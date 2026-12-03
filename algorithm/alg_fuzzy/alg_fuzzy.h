/**
 * @file alg_fuzzy.h
 * @brief 双输入、多输出零阶 Sugeno 模糊推理器 (纯 C 移植自 H7_BSP)
 *
 * 采用非均匀三角形隶属函数（Ruspini 划分，相邻隶属度之和恒为 1）+ 乘积 T-范数 +
 * 零阶 Sugeno 单值规则表（加权平均解模糊），在数学上等价于非均匀网格上的二维双线性插值。
 * 典型应用：模糊自适应 PID（根据误差 e 与误差变化率 ec 在线输出 dKp / dKi / dKd）。
 */

#ifndef ALG_FUZZY_H
#define ALG_FUZZY_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 零阶 Sugeno 模糊推理器配置参数
 * @note  本结构体仅保存外部数组的 const 指针（浅拷贝），调用方须保证节点数组与规则表
 *        在推理器生命周期内持续有效（推荐声明为 static const 存放于 Flash）。
 */
typedef struct
{
    const float *input_1_nodes; /**< 输入 1 的隶属函数顶点数组，须严格单调递增，长度 = input_1_count（>= 2）。 */
    const float *input_2_nodes; /**< 输入 2 的隶属函数顶点数组，须严格单调递增，长度 = input_2_count（>= 2）。 */
    const float *rule_table;    /**< 规则后件表，按行优先展开为 [input1_idx][input2_idx][output_idx]。 */
    uint16_t input_1_count;     /**< 输入 1 的模糊子集（节点）数量，至少为 2。 */
    uint16_t input_2_count;     /**< 输入 2 的模糊子集（节点）数量，至少为 2。 */
    uint16_t output_count;      /**< 输出通道数（例如模糊 PID 同时输出 dKp/dKi/dKd 时为 3），至少为 1。 */
    uint32_t rule_table_length; /**< 规则表总元素个数，须严格等于 input_1_count * input_2_count * output_count。 */
} ALG_Fuzzy_Sugeno_Config_t;

/**
 * @brief 零阶 Sugeno 模糊推理器实例
 * @note  推理过程完全无内部可变状态，初始化完成后可被多任务并发只读调用。
 */
typedef struct
{
    ALG_Fuzzy_Sugeno_Config_t config; /**< 经合法性校验并生效的配置副本。 */
} ALG_Fuzzy_Sugeno_t;

/**
 * @brief 校验配置并初始化零阶 Sugeno 模糊推理器
 * @param fuzzy  推理器实例指针
 * @param config 配置结构体指针
 * @return true  初始化成功；false 参数为空、节点非严格递增、表长不匹配或含 NaN/Inf
 */
bool ALG_Fuzzy_Sugeno_Init(ALG_Fuzzy_Sugeno_t *fuzzy, const ALG_Fuzzy_Sugeno_Config_t *config);

/**
 * @brief 执行一次双输入、多输出零阶 Sugeno 模糊推理
 * @param fuzzy   已初始化的推理器实例（只读）
 * @param input_1 输入 1（如误差 e），超出首尾节点范围时自动饱和钳位至端点
 * @param input_2 输入 2（如误差变化率 ec），超出首尾节点范围时自动饱和钳位至端点
 * @param out     输出数组缓冲区，调用方须保证长度不少于 config.output_count
 * @return true   推理成功并写入 out；false 实例未初始化、指针为空或输入含 NaN/Inf
 */
bool ALG_Fuzzy_Sugeno_Calculate(const ALG_Fuzzy_Sugeno_t *fuzzy, float input_1, float input_2, float *out);

#ifdef __cplusplus
}
#endif

#endif /* ALG_FUZZY_H */
