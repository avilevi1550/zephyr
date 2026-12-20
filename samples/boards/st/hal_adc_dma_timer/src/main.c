/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * TIM3-triggered ADC1 sequence (IN0 + VREFINT) into a circular DMA buffer,
 * configured with STM32Cube HAL on STM32C071.
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <stm32c0xx_hal.h>
#include <stm32c0xx_ll_adc.h>
#include <stm32c0xx_ll_gpio.h>
#include <stm32c0xx_ll_rcc.h>

/* Channels per sequence: IN0 (rank 0), VREFINT (rank 10), scanned forward */
#define SEQ_LEN      2U
#define SEQ_PER_HALF 32U
#define BUF_LEN      (2U * SEQ_PER_HALF * SEQ_LEN)

#define TIM_CNT_HZ 1000000U
#define TRIGGER_HZ 1000U

#define VREFINT_TYP_MV 1212U

#define CHECK_AFTER_S 5U
#define RATE_TOL_PCT  2U

#define IRQ_PRIO 1U

static ADC_HandleTypeDef hadc;
static DMA_HandleTypeDef hdma_adc;
static TIM_HandleTypeDef htim;

static uint16_t adc_buf[BUF_LEN];

/* Written by the DMA/ADC ISRs, read by main() under irq_lock() */
static volatile uint32_t half_count;
static volatile int64_t half_ticks;
static volatile uint16_t last_in0;
static volatile uint16_t last_vrefint;
static volatile uint32_t err_count;
static volatile uint32_t err_code;

static void take_latest(const uint16_t *half)
{
	last_in0 = half[(SEQ_PER_HALF - 1U) * SEQ_LEN];
	last_vrefint = half[(SEQ_PER_HALF - 1U) * SEQ_LEN + 1U];
	half_count++;
	half_ticks = k_uptime_ticks();
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h)
{
	ARG_UNUSED(h);
	take_latest(&adc_buf[0]);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
	ARG_UNUSED(h);
	take_latest(&adc_buf[BUF_LEN / 2U]);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h)
{
	err_count++;
	err_code |= h->ErrorCode;
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *h)
{
	__HAL_RCC_ADC_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_DMA1_CLK_ENABLE();

	/* PA0 = ADC1_IN0 */
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_0, LL_GPIO_PULL_NO);
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_0, LL_GPIO_MODE_ANALOG);

	hdma_adc.Instance = DMA1_Channel1;
	hdma_adc.Init.Request = DMA_REQUEST_ADC1;
	hdma_adc.Init.Direction = DMA_PERIPH_TO_MEMORY;
	hdma_adc.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_adc.Init.MemInc = DMA_MINC_ENABLE;
	hdma_adc.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
	hdma_adc.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
	hdma_adc.Init.Mode = DMA_CIRCULAR;
	hdma_adc.Init.Priority = DMA_PRIORITY_HIGH;
	if (HAL_DMA_Init(&hdma_adc) != HAL_OK) {
		printk("HAL_DMA_Init failed\n");
	}

	__HAL_LINKDMA(h, DMA_Handle, hdma_adc);
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *h)
{
	ARG_UNUSED(h);
	__HAL_RCC_TIM3_CLK_ENABLE();
}

static void dma1_ch1_isr(const void *arg)
{
	ARG_UNUSED(arg);
	HAL_DMA_IRQHandler(&hdma_adc);
}

static void adc1_isr(const void *arg)
{
	ARG_UNUSED(arg);
	HAL_ADC_IRQHandler(&hadc);
}

/* TIM3 kernel clock: PCLK, doubled when the APB prescaler is not 1 */
static uint32_t tim3_clock_hz(void)
{
	uint32_t pclk = HAL_RCC_GetPCLK1Freq();

	if (LL_RCC_GetAPB1Prescaler() != LL_RCC_APB1_DIV_1) {
		pclk *= 2U;
	}

	return pclk;
}

static int tim3_init(void)
{
	TIM_MasterConfigTypeDef master = {0};
	uint32_t tim_clk = tim3_clock_hz();

	if ((tim_clk % TIM_CNT_HZ) != 0U) {
		printk("TIM3 clock %u Hz is not a multiple of %u Hz\n", tim_clk, TIM_CNT_HZ);
		return -EINVAL;
	}

	/* 48 MHz / (47 + 1) = 1 MHz counter, 1 MHz / (999 + 1) = 1 kHz update */
	htim.Instance = TIM3;
	htim.Init.Prescaler = (tim_clk / TIM_CNT_HZ) - 1U;
	htim.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim.Init.Period = (TIM_CNT_HZ / TRIGGER_HZ) - 1U;
	htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim.Init.RepetitionCounter = 0U;
	htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim) != HAL_OK) {
		return -EIO;
	}

	master.MasterOutputTrigger = TIM_TRGO_UPDATE;
	master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim, &master) != HAL_OK) {
		return -EIO;
	}

	printk("TIM3: clk %u Hz, PSC %u, ARR %u -> %u Hz TRGO\n", tim_clk, htim.Init.Prescaler,
	       htim.Init.Period, tim_clk / (htim.Init.Prescaler + 1U) / (htim.Init.Period + 1U));

	return 0;
}

/* Wait for the sequencer to accept a CHSELR/CFGR1 change (RM0490 CCRDY) */
static bool wait_ccrdy(void)
{
	int64_t end = k_uptime_get() + 10;

	while (LL_ADC_IsActiveFlag_CCRDY(ADC1) == 0UL) {
		if (k_uptime_get() > end) {
			return false;
		}
	}
	LL_ADC_ClearFlag_CCRDY(ADC1);

	return true;
}

static int adc_config_channel(uint32_t channel)
{
	ADC_ChannelConfTypeDef ch = {0};

	ch.Channel = channel;
	ch.Rank = ADC_RANK_CHANNEL_NUMBER;
	ch.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

	LL_ADC_ClearFlag_CCRDY(ADC1);
	if (HAL_ADC_ConfigChannel(&hadc, &ch) != HAL_OK) {
		return -EIO;
	}
	if (!wait_ccrdy()) {
		printk("warning: CCRDY not set after adding channel 0x%08x\n", channel);
	}

	return 0;
}

static int adc_init(void)
{
	hadc.Instance = ADC1;
	/* PCLK / 2 = 24 MHz synchronous clock: no RCC kernel clock mux involved */
	hadc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
	hadc.Init.Resolution = ADC_RESOLUTION_12B;
	hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
	hadc.Init.EOCSelection = ADC_EOC_SEQ_CONV;
	hadc.Init.LowPowerAutoWait = DISABLE;
	hadc.Init.LowPowerAutoPowerOff = DISABLE;
	hadc.Init.NbrOfConversion = SEQ_LEN;
	hadc.Init.DiscontinuousConvMode = DISABLE;
	hadc.Init.DMAContinuousRequests = ENABLE;
	/* With DMA every overrun is reported as an error anyway; keep newest data */
	hadc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
	/* 160.5 cycles at 24 MHz = 6.7 us, above tS_vrefint (4 us min) */
	hadc.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;
	hadc.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
	hadc.Init.OversamplingMode = DISABLE;

	if (IS_ENABLED(CONFIG_APP_ADC_FREE_RUNNING)) {
		hadc.Init.ContinuousConvMode = ENABLE;
		hadc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
		hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
		hadc.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
	} else {
		hadc.Init.ContinuousConvMode = DISABLE;
		hadc.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
		hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
		/* 1 ms between triggers exceeds tIDLE: insert rearm cycles */
		hadc.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_LOW;
	}

	if (HAL_ADC_Init(&hadc) != HAL_OK) {
		printk("HAL_ADC_Init failed\n");
		return -EIO;
	}

	if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK) {
		printk("HAL_ADCEx_Calibration_Start failed\n");
		return -EIO;
	}
	printk("ADC calibration factor: %u\n", LL_ADC_GetCalibrationFactor(ADC1));

	if (adc_config_channel(ADC_CHANNEL_0) != 0) {
		return -EIO;
	}
	if (adc_config_channel(ADC_CHANNEL_VREFINT) != 0) {
		return -EIO;
	}
	/* HAL sets VREFEN without waiting for the reference to settle */
	k_busy_wait(LL_ADC_DELAY_VREFINT_STAB_US);

	return 0;
}

static uint32_t vdda_mv(uint16_t vrefint_raw, bool *typ)
{
	uint16_t cal = *VREFINT_CAL_ADDR;

	if (vrefint_raw == 0U) {
		*typ = false;
		return 0U;
	}

	if ((cal == 0U) || (cal == 0xFFFFU)) {
		*typ = true;
		return (VREFINT_TYP_MV * 4095U) / vrefint_raw;
	}

	*typ = false;
	return __HAL_ADC_CALC_VREFANALOG_VOLTAGE(vrefint_raw, ADC_RESOLUTION_12B);
}

struct snapshot {
	uint32_t halves;
	int64_t ticks;
	uint16_t in0;
	uint16_t vrefint;
	uint32_t errors;
	uint32_t err_code;
};

static void take_snapshot(struct snapshot *s)
{
	unsigned int key = irq_lock();

	s->halves = half_count;
	s->ticks = half_ticks;
	s->in0 = last_in0;
	s->vrefint = last_vrefint;
	s->errors = err_count;
	s->err_code = err_code;
	irq_unlock(key);
}

/* Sequences per second x 10 between two half-buffer completions */
static uint32_t rate_x10(const struct snapshot *a, const struct snapshot *b)
{
	int64_t dt = b->ticks - a->ticks;
	uint64_t seq = (uint64_t)(b->halves - a->halves) * SEQ_PER_HALF;

	if ((dt <= 0) || (b->halves == a->halves)) {
		return 0U;
	}

	return (uint32_t)((seq * 10U * CONFIG_SYS_CLOCK_TICKS_PER_SEC) / (uint64_t)dt);
}

static void self_check(const struct snapshot *first, const struct snapshot *prev,
		       const struct snapshot *now)
{
	uint32_t rate = rate_x10(first, now);
	const uint32_t lo = TRIGGER_HZ * 10U * (100U - RATE_TOL_PCT) / 100U;
	const uint32_t hi = TRIGGER_HZ * 10U * (100U + RATE_TOL_PCT) / 100U;

	if (now->halves == prev->halves) {
		printk("HAL ADC TEST FAIL: DMA half-buffers stopped completing\n");
	} else if (now->errors != 0U) {
		printk("HAL ADC TEST FAIL: %u ADC/DMA error callbacks, ErrorCode 0x%x\n",
		       now->errors, now->err_code);
	} else if (!IS_ENABLED(CONFIG_APP_ADC_FREE_RUNNING) && ((rate < lo) || (rate > hi))) {
		printk("HAL ADC TEST FAIL: sequence rate %u.%u/s, expected %u/s +-%u%%\n",
		       rate / 10U, rate % 10U, TRIGGER_HZ, RATE_TOL_PCT);
	} else if ((now->vrefint < 1000U) || (now->vrefint > 2000U)) {
		printk("HAL ADC TEST FAIL: VREFINT raw %u outside 1000..2000\n", now->vrefint);
	} else {
		printk("HAL ADC TEST PASS\n");
	}
}

int main(void)
{
	struct snapshot first = {0};
	struct snapshot prev = {0};
	struct snapshot now;
	uint16_t cal = *VREFINT_CAL_ADDR;
	bool cal_typ = (cal == 0U) || (cal == 0xFFFFU);

	printk("STM32C071 HAL ADC + DMA + TIM3 demo (%s)\n",
	       IS_ENABLED(CONFIG_APP_ADC_FREE_RUNNING) ? "free-running" : "TIM3 TRGO 1 kHz");
	printk("SystemCoreClock %u Hz, PCLK %u Hz, VREFINT_CAL %u%s\n", SystemCoreClock,
	       HAL_RCC_GetPCLK1Freq(), cal,
	       cal_typ ? " (not programmed, using typical 1212 mV)" : "");

	IRQ_CONNECT(DMA1_Channel1_IRQn, IRQ_PRIO, dma1_ch1_isr, NULL, 0);
	IRQ_CONNECT(ADC1_IRQn, IRQ_PRIO, adc1_isr, NULL, 0);

	if (adc_init() != 0) {
		printk("HAL ADC TEST FAIL: ADC init\n");
		return 0;
	}

	if (!IS_ENABLED(CONFIG_APP_ADC_FREE_RUNNING) && (tim3_init() != 0)) {
		printk("HAL ADC TEST FAIL: TIM3 init\n");
		return 0;
	}

	irq_enable(DMA1_Channel1_IRQn);
	irq_enable(ADC1_IRQn);

	if (HAL_ADC_Start_DMA(&hadc, (uint32_t *)adc_buf, BUF_LEN) != HAL_OK) {
		printk("HAL ADC TEST FAIL: HAL_ADC_Start_DMA, ErrorCode 0x%x\n", hadc.ErrorCode);
		return 0;
	}

	/* Triggers only start once the ADC and its DMA channel are armed */
	if (!IS_ENABLED(CONFIG_APP_ADC_FREE_RUNNING) && (HAL_TIM_Base_Start(&htim) != HAL_OK)) {
		printk("HAL ADC TEST FAIL: HAL_TIM_Base_Start\n");
		return 0;
	}

	for (uint32_t sec = 1U;; sec++) {
		bool typ;
		uint32_t vdda;
		uint32_t in0_mv;
		uint32_t rate;

		k_sleep(K_SECONDS(1));
		take_snapshot(&now);

		vdda = vdda_mv(now.vrefint, &typ);
		in0_mv = __HAL_ADC_CALC_DATA_TO_VOLTAGE(vdda, now.in0, ADC_RESOLUTION_12B);
		rate = rate_x10(&prev, &now);

		printk("t=%us halves=%u rate=%u.%u seq/s IN0=%u (%u mV) VREFINT=%u VDDA=%u mV%s"
		       " err=%u\n",
		       sec, now.halves, rate / 10U, rate % 10U, now.in0, in0_mv, now.vrefint, vdda,
		       typ ? " (typ VREFINT)" : "", now.errors);

		/* Rate reference taken after the first second to skip start-up */
		if (sec == 1U) {
			first = now;
		}
		if (sec == CHECK_AFTER_S) {
			self_check(&first, &prev, &now);
		}
		prev = now;
	}

	return 0;
}
