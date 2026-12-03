/**
 ******************************************************************************
 * @file    user_lib.h
 * @author  Wang Hongxi
 * @version V1.0.0
 * @date    2021/2/18
 * @brief   通用基础数学、限幅、向量运算、CMSIS-DSP 矩阵封装及内存分配工具库头文件
 ******************************************************************************
 * @attention
 *  本头文件统一封装了 ARM CMSIS-DSP 的浮点三角函数与矩阵运算接口、常用限幅/角度归一化宏、
 *  三维向量代数运算、滑窗均值滤波与清零内存分配工具函数。
 ******************************************************************************
 */
#ifndef _USER_LIB_H
#define _USER_LIB_H

#include "stdint.h"
#include "main.h"
#include "cmsis_os.h"
#include "stm32f407xx.h"
#include "arm_math.h"


/* 动态内存分配宏：启用 CMSIS-OS / FreeRTOS 时自动映射为 pvPortMalloc，否则使用标准 malloc */
#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

/* 基于 ARM CMSIS-DSP 查表+插值的快速单精度正/余弦函数（输入单位：弧度） */
#define msin(x) (arm_sin_f32(x))
#define mcos(x) (arm_cos_f32(x))

/* CMSIS-DSP 单精度浮点矩阵类型与基础运算别名 */
typedef arm_matrix_instance_f32 mat;
// 若运算速度不够,可以使用q31代替f32,但是精度会降低
#define MatAdd arm_mat_add_f32           /**< 矩阵加法 */
#define MatSubtract arm_mat_sub_f32      /**< 矩阵减法 */
#define MatMultiply arm_mat_mult_f32     /**< 矩阵乘法 */
#define MatTranspose arm_mat_trans_f32   /**< 矩阵转置 */
#define MatInverse arm_mat_inverse_f32   /**< 矩阵求逆 */

/**
 * @brief  初始化矩阵维度并动态分配清零后的浮点数据缓冲区
 * @param  m   矩阵实例指针
 * @param  row 行数
 * @param  col 列数
 */
void MatInit(mat *m, uint8_t row, uint8_t col);

/* 布尔常量定义 */
#ifndef TRUE
#define TRUE 1 /**< 布尔真 */
#endif

#ifndef FALSE
#define FALSE 0 /**< 布尔假 */
#endif

/* 圆周率常量 */
#ifndef PI
#define PI 3.14159265354f
#endif

/**
 * @brief 原地区间限幅宏：将变量 val 限制在 [min, max] 范围内
 * @note  val 必须是可修改的左值；min/max 表达式避免带副作用
 */
#define VAL_LIMIT(val, min, max) \
    do                           \
    {                            \
        if ((val) <= (min))      \
        {                        \
            (val) = (min);       \
        }                        \
        else if ((val) >= (max)) \
        {                        \
            (val) = (max);       \
        }                        \
    } while (0)

/**
 * @brief 将角度（度）按 360° 取模，保留小数部分，结果写入 val
 * @note  对于正角度，结果位于 [0, 360)；负角度时 C 语言 % 运算保留负号，结果位于 (-360, 0]
 */
#define ANGLE_LIMIT_360(val, angle)     \
    do                                  \
    {                                   \
        (val) = (angle) - (int)(angle); \
        (val) += (int)(angle) % 360;    \
    } while (0)

/**
 * @brief 将 [0, 360] 范围内的角度原地映射到 (-180, 180]
 */
#define ANGLE_LIMIT_360_TO_180(val) \
    do                              \
    {                               \
        if ((val) > 180)            \
            (val) -= 360;           \
    } while (0)

/** @brief 取两数较小值（注意参数避免带副作用的表达式） */
#define VAL_MIN(a, b) ((a) < (b) ? (a) : (b))
/** @brief 取两数较大值（注意参数避免带副作用的表达式） */
#define VAL_MAX(a, b) ((a) > (b) ? (a) : (b))

/**
 * @brief  分配一块已清零的内存，返回指针仍需按目标类型强制转换
 * @param  size 需要分配的字节数
 * @return void* 指向已清零内存块的首地址
 */
void *zmalloc(size_t size);

/**
 * @brief  快速牛顿迭代开方（相对误差约 0.1%，x <= 0 时返回 0）
 * @param  x 待开方数
 * @return float 平方根近似值
 */
float Sqrt(float x);

/**
 * @brief  对称绝对值限幅：将 num 限制在 [-Limit, +Limit] 区间内
 * @param  num   输入值
 * @param  Limit 正幅值上限
 * @return float 限幅后的结果
 */
float abs_limit(float num, float Limit);

/**
 * @brief  符号函数：value >= 0 返回 1.0f，value < 0 返回 -1.0f
 * @param  value 输入浮点数
 * @return float 符号值（1.0f 或 -1.0f）
 */
float sign(float value);

/**
 * @brief  浮点死区处理：若 Value 严格位于开区间 (minValue, maxValue) 内则置 0，否则原样返回
 * @param  Value    输入值
 * @param  minValue 死区下限
 * @param  maxValue 死区上限
 * @return float    死区处理后的结果
 */
float float_deadband(float Value, float minValue, float maxValue);

/**
 * @brief  单精度浮点区间限幅：将 Value 限制在 [minValue, maxValue]
 * @param  Value    输入值
 * @param  minValue 下限
 * @param  maxValue 上限
 * @return float    限幅结果
 */
float float_constrain(float Value, float minValue, float maxValue);

/**
 * @brief  16 位有符号整数区间限幅：将 Value 限制在 [minValue, maxValue]
 * @param  Value    输入值
 * @param  minValue 下限
 * @param  maxValue 上限
 * @return int16_t  限幅结果
 */
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);

/**
 * @brief  循环区间归一化（周期折叠）：将 Input 按周期 (maxValue - minValue) 折叠到 [minValue, maxValue]
 * @param  Input    输入值（如连续累积的角度或弧度）
 * @param  minValue 周期区间下界
 * @param  maxValue 周期区间上界（须满足 maxValue >= minValue）
 * @return float    归一化后的值
 */
float loop_float_constrain(float Input, float minValue, float maxValue);

/**
 * @brief  角度归一化到 [-180°, 180°]
 * @param  Ang 输入角度（单位：度）
 * @return float 归一化后的角度（单位：度）
 */
float theta_format(float Ang);

/**
 * @brief  浮点取整（对正数实现四舍五入）
 * @param  raw 输入浮点数
 * @return int 取整结果
 * @note   内部使用了 static 局部变量，非线程安全；对负数仅向零截断
 */
int float_rounding(float raw);

/**
 * @brief  三维向量原地单位化（归一化为模长为 1 的单位向量）
 * @param  v 长度为 3 的浮点数组（原地修改）
 * @return float* 返回传入的向量指针 v
 */
float *Norm3d(float *v);

/**
 * @brief  计算三维向量的欧几里得模长（2-范数）
 * @param  v 长度为 3 的浮点数组
 * @return float 向量模长
 */
float NormOf3d(float *v);

/**
 * @brief  三维向量叉乘：res = v1 × v2
 * @param  v1  左操作数（长度 3）
 * @param  v2  右操作数（长度 3）
 * @param  res 结果输出数组（长度 3，不可与 v1/v2 指向同一内存）
 */
void Cross3d(float *v1, float *v2, float *res);

/**
 * @brief  三维向量点乘：v1 · v2
 * @param  v1 向量 1（长度 3）
 * @param  v2 向量 2（长度 3）
 * @return float 点积标量结果
 */
float Dot3d(float *v1, float *v2);

/**
 * @brief  滑动窗口均值滤波：丢弃 buf[0] 最旧元素，整体前移并写入 new_data 到 buf[len-1]，返回窗口均值
 * @param  new_data 本次新采样值
 * @param  buf      外部维护的滑窗缓冲区（长度须 >= len）
 * @param  len      窗口长度（须 >= 1）
 * @return float    当前窗口内所有元素的算术平均值
 */
float AverageFilter(float new_data, float *buf, uint8_t len);

/** @brief 弧度归一化到 [-PI, PI] */
#define rad_format(Ang) loop_float_constrain((Ang), -PI, PI)

#endif
