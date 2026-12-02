/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define ADC_SAMPLE_TIME ADC_SAMPLETIME_3CYCLES /* ADC采样周期 */
#define ADC_WAIT_MS 10 /* 单次转换最长等待，ms */
#define ADC_CALIBRATION_SAMPLES 200 /* 校准平均次数，当前uint8_t循环计数须<=255 */
#define ADC_RETRIES 3 /* 校准采样最多尝试次数，当前uint8_t计数 */
#define ADC_RETRY_MS 1 /* 重试间隔，ms */
#define ADC_VREF_V 1.2f /* 参考电压标定值，V */
#define ADC_DEFAULT_V_PER_COUNT 8.0586080586080586080586080586081e-4f /* 初始比例，V/count，校准后被覆盖 */
#define ADC_TEMP_V25 0.76f /* 25度时传感器电压，V */
#define ADC_TEMP_C_PER_V 400.0f /* 温度比例，摄氏度/V */
#define ADC_BATTERY_DIVIDER 10.090909090909090909090909090909f /* 实际电阻分压倍率 */
#define ADC_TEMP_REF_C 25.0f /* 温度参考点，摄氏度 */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "bsp_adc.h"
#include "main.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc3;

/* 内部参考电压校准系数 — 上电后由 init_vrefint_reciprocal() 计算 */
volatile float voltage_vrefint_proportion = ADC_DEFAULT_V_PER_COUNT;

/**
  * @brief  读取 ADC 指定通道的单次采样值
  * @param  ADCx: ADC 句柄指针
  * @param  ch: ADC 通道号
  * @retval 12-bit ADC 原始值
  */
static uint16_t adcx_get_chx_value(ADC_HandleTypeDef *ADCx, uint32_t ch)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = ch;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLE_TIME;

    if (HAL_ADC_ConfigChannel(ADCx, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(ADCx);
    if (HAL_ADC_PollForConversion(ADCx, ADC_WAIT_MS) != HAL_OK)
    {
        return 0;  /* 超时/错误时返回 0，由调用方判零跳过 */
    }
    return (uint16_t)HAL_ADC_GetValue(ADCx);
}

/**
  * @brief  利用内部 VREFINT (1.2V) 校准 ADC 比例系数
  * @note   取 200 次平均值，提高校准精度
  * @retval 无
  */
void init_vrefint_reciprocal(void)
{
    uint8_t i;
    uint16_t adc_val;
    uint32_t total_adc = 0U;
    uint8_t retry;

    for (i = 0; i < ADC_CALIBRATION_SAMPLES; i++)
    {
        /* 单次 ADC 读取 + 超时重试（最多 3 次）*/
        for (retry = 0; retry < ADC_RETRIES; retry++)
        {
            adc_val = adcx_get_chx_value(&hadc1, ADC_CHANNEL_VREFINT);
            if (adc_val > 0) break;
            HAL_Delay(ADC_RETRY_MS);
        }
        total_adc += adc_val;
    }

    if (total_adc > 0)
    {
        voltage_vrefint_proportion = (float)(ADC_CALIBRATION_SAMPLES) * ADC_VREF_V / (float)total_adc;
    }
    /* else: 保留默认值，避免除零 */
}

/**
  * @brief  获取芯片内部温度
  * @retval 温度值 (°C)
  */
float get_temperature(void)
{
    float temperate;
    uint16_t adcx = adcx_get_chx_value(&hadc1, ADC_CHANNEL_TEMPSENSOR);
    temperate = (float)adcx * voltage_vrefint_proportion;
    temperate = (temperate - ADC_TEMP_V25) * ADC_TEMP_C_PER_V + ADC_TEMP_REF_C;
    return temperate;
}

/**
  * @brief  获取电池电压 (通过 ADC3_IN8, PF10)
  * @note   电压分压比: (22K + 200K) / 22K ≈ 10.0909
  * @retval 电池电压值 (V)
  */
float get_battery_voltage(void)
{
    float voltage;
    uint16_t adcx = adcx_get_chx_value(&hadc3, ADC_CHANNEL_8);
    voltage = (float)adcx * voltage_vrefint_proportion * ADC_BATTERY_DIVIDER;
    return voltage;
}
