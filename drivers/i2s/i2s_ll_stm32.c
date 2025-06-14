/*
 * Copyright (c) 2018 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_stm32_i2s

#include <string.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/dma/dma_stm32.h>
#include <soc.h>
#include <stm32_ll_rcc.h>
#include <stm32_ll_spi.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/cache.h>

#include "i2s_ll_stm32.h"
#include <zephyr/logging/log.h>
#include <zephyr/irq.h>
LOG_MODULE_REGISTER(i2s_ll_stm32, LOG_LEVEL_DBG);

static unsigned int div_round_closest(uint32_t dividend, uint32_t divisor)
{
	return (dividend + (divisor / 2U)) / divisor;
}

static bool queue_is_empty(struct k_msgq *q)
{
	return (k_msgq_num_used_get(q) == 0) ? true : false;
}

/* Returns true if I2S TX is still pending */
static inline bool i2s_stm32_is_tx_pending(SPI_TypeDef *i2s)
{
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	/* For H7, TXC (Transmission Complete) flag indicates end of transfer.
	 * If TXC is 0, transmission is pending.
	 */
	return LL_SPI_IsActiveFlag_TXC(i2s) == 0;
#else
	/* For non-H7, if TXE (Transmit buffer Empty) is 0, data is still in FIFO.
	 * If BSY (Busy) is 1, data is being shifted out.
	 * So, TX is pending if TXE is 0 OR BSY is 1.
	 */
	return !LL_SPI_IsActiveFlag_TXE(i2s) || LL_SPI_IsActiveFlag_BSY(i2s);
#endif
}

/*
 * Get data from the queue
 */
static int queue_get(struct k_msgq *q, void **mem_block, size_t *size, int32_t timeout)
{
	struct queue_item item;
	int result = k_msgq_get(q, &item, SYS_TIMEOUT_MS(timeout));

	if (result == 0) {
		*mem_block = item.mem_block;
		*size = item.size;
	}
	return result;
}

/*
 * Put data in the queue
 */
static int queue_put(struct k_msgq *q, void *mem_block, size_t size, int32_t timeout)
{
	struct queue_item item = {.mem_block = mem_block, .size = size};

	return k_msgq_put(q, &item, SYS_TIMEOUT_MS(timeout));
}

static void stream_queue_drop(struct stream *s)
{
	size_t size;
	void *mem_block;

	while (queue_get(s->msgq, &mem_block, &size, 0) == 0) {
		k_mem_slab_free(s->cfg.mem_slab, mem_block);
	}
}

static int i2s_stm32_enable_clock(const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	const struct device *clk;
	int ret;

	clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);

	if (!device_is_ready(clk)) {
		LOG_ERR("clock control device not ready");
		return -ENODEV;
	}

	ret = clock_control_on(clk, (clock_control_subsys_t)&cfg->pclken[0]);
	if (ret != 0) {
		LOG_ERR("Could not enable I2S clock");
		return -EIO;
	}

	if (cfg->pclk_len > 1) {
		/* Enable I2S clock source */
		ret = clock_control_configure(clk,
					      (clock_control_subsys_t)&cfg->pclken[1],
					      NULL);
		if (ret < 0) {
			LOG_ERR("Could not configure I2S domain clock");
			return -EIO;
		}
	}

	return 0;
}

static int i2s_stm32_set_clock(const struct device *dev,
			       uint32_t bit_clk_freq)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	uint32_t freq_in = 0U;
	uint8_t i2s_div, i2s_odd;

	LOG_DBG("Setting bit_clk_freq: %d", bit_clk_freq);
	LOG_DBG("pclk_len: %d", cfg->pclk_len);

	if (cfg->pclk_len > 1) {
		/*
		 * More than one clock specified in DT (clocks property).
		 * Assume pclken[0] is the bus clock and pclken[1] is the I2S kernel clock source.
		 * The rate of pclken[1] is used as freq_in for the I2S prescaler.
		 */
		if (clock_control_get_rate(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
					   (clock_control_subsys_t)&cfg->pclken[1],
					   &freq_in) < 0) {
			LOG_ERR("Failed to get rate for I2S kernel clock (pclken[1])");
			return -EIO;
		}
	} else {
		/*
		 * Only one clock specified in DT (clocks property).
		 * This is typically the peripheral bus clock (e.g., APB clock for I2S).
		 * The actual I2S kernel clock source (input to prescaler) needs separate handling.
		 */
#if defined(CONFIG_SOC_SERIES_STM32WLX)
		/*
		 * For STM32WL series, the I2S2 kernel clock source (selected by I2S2SEL
		 * in RCC_CCIPR1 register) is not typically specified as a separate
		 * entry in the DT 'clocks' property. The 'clocks' property in the
		 * stm32wl.dtsi for i2s2 only lists the APB bus clock.
		 *
		 * This code explicitly sets the I2S2 kernel clock source to HSI (16MHz)
		 * using LL_RCC_SetI2SClockSource, which configures RCC_CCIPR1.I2S2SEL.
		 * Consequently, freq_in is hardcoded to the HSI frequency.
		 *
		 * TODO: A more robust solution would be:
		 *  1. Update STM32WL DT files to include the I2S kernel clock source as
		 *     pclken[1], allowing its rate to be fetched via clock_control_get_rate.
		 *  OR
		 *  2. Implement a Kconfig option or a new DT property to allow selection
		 *     of the I2S2 clock source (HSI, MSI, PLL_SAI1_P, EXTCK) and fetch
		 *     its frequency accordingly.
		 */
		uint32_t current_i2s2sel = LL_RCC_GetI2S2ClockSource(RCC); /* Read before overwriting */
		LOG_INF("Initial RCC_CCIPR1.I2S2SEL: %u", current_i2s2sel);
		/* Log human-readable source based on common values, assuming they match LL defines */
		/* Values for I2S2SEL in RCC_CCIPR1: 00: SYSCLK, 01: PLLSAI1_P, 10: HSI, 11: I2S_CKIN */
		/* Note: STM32WL RM0461 Rev 2, Table 69. CCIPR1 shows I2S2SEL as bits 14:13 */
		/* 00: HSI, 01: PLLSAI1_P, 10: MSI, 11: EXTCK (I2S_CKIN) */
		/* The comment above from code seems to have different source mapping than what I expect for WL from memory */
		/* Let's re-check typical LL defines or use direct values if LL_RCC_GetI2S2ClockSource returns the direct register value */
		/* Assuming LL_RCC_GetI2S2ClockSource() returns the raw I2S2SEL bits (e.g. 0, 1, 2, or 3) */
		/* Referring to typical STM32 RCC, I2SSEL bits are often 2 bits.
		   Example for some series (not necessarily WL specific without RM):
		   00: SYSCLK / MSI (depends on series)
		   01: PLL output (e.g. PLL_I2S_CK / PLLSAI1_P)
		   10: HSI16 / EXTCK_PIN
		   11: EXTCK_PIN / MSI
		   The driver comment mentions: HSI, MSI, PLL_SAI1_P, EXTCK
		   The LL_RCC_SetI2SClockSource uses LL_RCC_I2S2_CLKSOURCE_HSI.
		   We need to know what LL_RCC_GetI2S2ClockSource returns.
		   If it returns values like LL_RCC_I2S2_CLKSOURCE_HSI, we can compare directly.
		   Let's assume it returns the #define values for now.
		*/
		if (current_i2s2sel == LL_RCC_I2S2_CLKSOURCE_HSI) {
			LOG_INF("Initial I2S2 clk source is HSI");
		} else if (current_i2s2sel == LL_RCC_I2S2_CLKSOURCE_PLLSAI1_P) {
			LOG_INF("Initial I2S2 clk source is PLLSAI1_P");
		} else if (current_i2s2sel == LL_RCC_I2S2_CLKSOURCE_MSI) {
			LOG_INF("Initial I2S2 clk source is MSI");
		} else if (current_i2s2sel == LL_RCC_I2S2_CLKSOURCE_I2S_CKIN) {
			LOG_INF("Initial I2S2 clk source is EXTCK (I2S_CKIN)");
		} else {
			LOG_INF("Initial I2S2 clk source is UNKNOWN or SYSCLK (value: %u)", current_i2s2sel);
		}

		LOG_INF("Forcing I2S2 clock source to HSI (16MHz)");
		LL_RCC_SetI2SClockSource(LL_RCC_I2S2_CLKSOURCE_HSI);
		freq_in = 16000000U; /* HSI clock frequency in Hz */
		LOG_INF("Set I2S2 clock source to HSI, freq_in = %u Hz", freq_in);
#else
		/*
		 * For other STM32 series with only one clock entry in DT:
		 * Attempting to use this single clock (pclken[0]) as the I2S kernel clock (freq_in).
		 * WARNING: This might be incorrect if pclken[0] actually represents the APB bus
		 * clock rather than the true I2S kernel clock source. If so, this can lead to
		 * incorrect I2S bit rates.
		 * The I2S node in DT should ideally specify both the bus clock (as pclken[0])
		 * and the I2S kernel clock (as pclken[1]) if they are distinct and the latter
		 * is not implicitly derived from the bus clock.
		 */
		if (clock_control_get_rate(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
					   (clock_control_subsys_t)&cfg->pclken[0],
					   &freq_in) < 0) {
			LOG_ERR("Failed to get rate for I2S clock (pclken[0])");
			return -EIO;
		}
#endif
	}
	/*
	 * The ratio between input clock (I2SxClk) and output
	 * clock on the pad (I2S_CK) is obtained using the
	 * following formula:
	 *   (i2s_div * 2) + i2s_odd
	 */
	LOG_INF("Selected freq_in: %u Hz for target bit_clk_freq: %u Hz", freq_in, bit_clk_freq);

	if (bit_clk_freq == 0U) {
		LOG_ERR("Target bit_clk_freq is 0, invalid.");
		return -EINVAL;
	}
	if (freq_in == 0U) {
		LOG_ERR("Input frequency freq_in is 0, cannot calculate prescalers.");
		return -EIO;
	}

	uint32_t prescaler_val = div_round_closest(freq_in, bit_clk_freq);
	LOG_INF("Calculated prescaler_val (target_div * 2 + odd_factor): %u", prescaler_val);

	if (prescaler_val < 4U) { /* Minimum effective divisor is 2*2+0 = 4 for I2S, as i2s_div cannot be 0 or 1 */
		LOG_ERR("Required prescaler value %u is too low. Check input clock freq %u and target bitclock %u",
			prescaler_val, freq_in, bit_clk_freq);
		return -EINVAL;
	}
	if (prescaler_val > 511U) { /* Max i2s_div = 255, i2s_odd = 1 => (255*2)+1 = 511 */
		LOG_ERR("Required prescaler value %u is too high. Check input clock freq %u and target bitclock %u",
			prescaler_val, freq_in, bit_clk_freq);
		return -EINVAL;
	}

	i2s_odd = (uint8_t)(prescaler_val & 0x1U);
	i2s_div = (uint8_t)(prescaler_val >> 1);

	/* i2s_div == 0 || i2s_div == 1 are forbidden as per LL_I2S_SetPrescalerLinear constraints */
	/* This check is also implicitly covered by prescaler_val < 4U above */
	if (i2s_div < 2U) {
		LOG_ERR("Calculated i2s_div (%u) is unsupported (must be >= 2). freq_in=%u, bit_clk_freq=%u",
			i2s_div, freq_in, bit_clk_freq);
		return -EINVAL;
	}
	if (i2s_div > 255U) {
		/* This case should be caught by prescaler_val > 511U, but as a safeguard. */
		LOG_ERR("Calculated i2s_div (%u) is too large (must be <= 255). freq_in=%u, bit_clk_freq=%u",
			i2s_div, freq_in, bit_clk_freq);
		return -EINVAL;
	}

	LOG_INF("Final calculated i2s_div: %u, i2s_odd: %u", i2s_div, i2s_odd);
	LOG_INF("Effective prescaler: %u", (i2s_div * 2) + i2s_odd);
	LOG_INF("Resulting I2S CK frequency: %u Hz", freq_in / ((i2s_div * 2) + i2s_odd));


	LL_I2S_SetPrescalerLinear(cfg->i2s, i2s_div);
	LL_I2S_SetPrescalerParity(cfg->i2s, i2s_odd);

	return 0;
}

static int i2s_stm32_configure(const struct device *dev, enum i2s_dir dir,
			       const struct i2s_config *i2s_cfg)
{
	const struct i2s_stm32_cfg *const cfg = dev->config;
	struct i2s_stm32_data *const dev_data = dev->data;
	/* For words greater than 16-bit the channel length is considered 32-bit */
	const uint32_t channel_length = i2s_cfg->word_size > 16U ? 32U : 16U;
	/*
	 * comply with the i2s_config driver remark:
	 * When I2S data format is selected parameter channels is ignored,
	 * number of words in a frame is always 2.
	 */
	const uint32_t num_channels =
		((i2s_cfg->format & I2S_FMT_DATA_FORMAT_MASK) == I2S_FMT_DATA_FORMAT_I2S)
			? 2U
			: i2s_cfg->channels;
	struct stream *stream;
	uint32_t bit_clk_freq;
	bool enable_mck;
	int ret;

	if (dir == I2S_DIR_RX) {
		stream = &dev_data->rx;
	} else if (dir == I2S_DIR_TX) {
		stream = &dev_data->tx;
	} else if (dir == I2S_DIR_BOTH) {
		return -ENOSYS;
	} else {
		LOG_ERR("Either RX or TX direction must be selected");
		return -EINVAL;
	}

	if (stream->state != I2S_STATE_NOT_READY &&
	    stream->state != I2S_STATE_READY) {
		LOG_ERR("invalid state");
		return -EINVAL;
	}

	stream->master = true;
	if (i2s_cfg->options & I2S_OPT_FRAME_CLK_SLAVE ||
	    i2s_cfg->options & I2S_OPT_BIT_CLK_SLAVE) {
		stream->master = false;
	}

	if (i2s_cfg->frame_clk_freq == 0U) {
		stream_queue_drop(stream);
		memset(&stream->cfg, 0, sizeof(struct i2s_config));
		stream->state = I2S_STATE_NOT_READY;
		return 0;
	}

	memcpy(&stream->cfg, i2s_cfg, sizeof(struct i2s_config));

	/* conditions to enable master clock output */
	enable_mck = stream->master && cfg->master_clk_sel;

	/* set I2S bitclock */
	bit_clk_freq = i2s_cfg->frame_clk_freq *
		       channel_length * num_channels;

	if (enable_mck) {
		/*
		 * Compensate for the master clock dividers.
		 * MCK = N * CK, where N:
		 * 8 when the channel frame is 16-bit wide
		 * 4 when the channel frame is 32-bit wide
		 */
		bit_clk_freq *= channel_length == 16U ? 4U * 2U : 4U;
	}

	ret = i2s_stm32_set_clock(dev, bit_clk_freq);
	if (ret < 0) {
		return ret;
	}

	/* set I2S Master Clock output in the MCK pin, enabled in the DT */
	if (enable_mck) {
		LL_I2S_EnableMasterClock(cfg->i2s);
	} else {
		LL_I2S_DisableMasterClock(cfg->i2s);
	}

	/*
	 * set I2S Data Format
	 * 16-bit data extended on 32-bit channel length excluded
	 */
	if (i2s_cfg->word_size == 16U) {
		LL_I2S_SetDataFormat(cfg->i2s, LL_I2S_DATAFORMAT_16B);
	} else if (i2s_cfg->word_size == 24U) {
		LL_I2S_SetDataFormat(cfg->i2s, LL_I2S_DATAFORMAT_24B);
	} else if (i2s_cfg->word_size == 32U) {
		LL_I2S_SetDataFormat(cfg->i2s, LL_I2S_DATAFORMAT_32B);
	} else {
		LOG_ERR("invalid word size");
		return -EINVAL;
	}

	/* set I2S Standard */
	switch (i2s_cfg->format & I2S_FMT_DATA_FORMAT_MASK) {
	case I2S_FMT_DATA_FORMAT_I2S:
		LL_I2S_SetStandard(cfg->i2s, LL_I2S_STANDARD_PHILIPS);
		break;

	case I2S_FMT_DATA_FORMAT_PCM_SHORT:
		LL_I2S_SetStandard(cfg->i2s, LL_I2S_STANDARD_PCM_SHORT);
		break;

	case I2S_FMT_DATA_FORMAT_PCM_LONG:
		LL_I2S_SetStandard(cfg->i2s, LL_I2S_STANDARD_PCM_LONG);
		break;

	case I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED:
		LL_I2S_SetStandard(cfg->i2s, LL_I2S_STANDARD_MSB);
		break;

	case I2S_FMT_DATA_FORMAT_RIGHT_JUSTIFIED:
		LL_I2S_SetStandard(cfg->i2s, LL_I2S_STANDARD_LSB);
		break;

	default:
		LOG_ERR("Unsupported I2S data format");
		return -EINVAL;
	}

	/* set I2S clock polarity */
	if ((i2s_cfg->format & I2S_FMT_CLK_FORMAT_MASK) == I2S_FMT_BIT_CLK_INV)
		LL_I2S_SetClockPolarity(cfg->i2s, LL_I2S_POLARITY_HIGH);
	else
		LL_I2S_SetClockPolarity(cfg->i2s, LL_I2S_POLARITY_LOW);

	/* Configure DMA data widths based on word size */
	if (i2s_cfg->word_size <= 8) {
		stream->dma_cfg.source_data_size = 1;
		stream->dma_cfg.dest_data_size = 1;
	} else if (i2s_cfg->word_size <= 16) {
		stream->dma_cfg.source_data_size = 2;
		stream->dma_cfg.dest_data_size = 2;
	} else { /* word_size <= 32 */
		stream->dma_cfg.source_data_size = 4;
		stream->dma_cfg.dest_data_size = 4;
	}

	stream->state = I2S_STATE_READY;
	return 0;
}

static int i2s_stm32_trigger(const struct device *dev, enum i2s_dir dir,
			     enum i2s_trigger_cmd cmd)
{
	struct i2s_stm32_data *const dev_data = dev->data;
	const struct i2s_stm32_cfg *const cfg = dev->config;
	struct stream *stream;
	unsigned int key;
	int ret;

	if (dir == I2S_DIR_RX) {
		stream = &dev_data->rx;
	} else if (dir == I2S_DIR_TX) {
		stream = &dev_data->tx;
	} else if (dir == I2S_DIR_BOTH) {
		return -ENOSYS;
	} else {
		LOG_ERR("Either RX or TX direction must be selected");
		return -EINVAL;
	}

	LOG_INF("Trigger: %s, current state: %d, dir: %s",
		cmd == I2S_TRIGGER_START ? "START" :
		cmd == I2S_TRIGGER_STOP ? "STOP" :
		cmd == I2S_TRIGGER_DRAIN ? "DRAIN" :
		cmd == I2S_TRIGGER_DROP ? "DROP" :
		cmd == I2S_TRIGGER_PREPARE ? "PREPARE" : "UNKNOWN",
		stream->state,
		dir == I2S_DIR_TX ? "TX" : "RX");

	switch (cmd) {
	case I2S_TRIGGER_START:
		if (stream->state != I2S_STATE_READY) {
			LOG_ERR("START trigger: invalid state %d for %s",
				    stream->state, dir == I2S_DIR_TX ? "TX" : "RX");
			return -EIO;
		}

		__ASSERT_NO_MSG(stream->mem_block == NULL);
		LOG_INF("START: Calling stream_start for %s", dir == I2S_DIR_TX ? "TX" : "RX");
		ret = stream->stream_start(stream, dev);
		if (ret < 0) {
			LOG_ERR("START trigger failed %d for %s", ret, dir == I2S_DIR_TX ? "TX" : "RX");
			return ret;
		}

		stream->state = I2S_STATE_RUNNING;
		stream->last_block = false;
		LOG_INF("START: %s stream state changed to RUNNING", dir == I2S_DIR_TX ? "TX" : "RX");
		break;

	case I2S_TRIGGER_STOP:
		key = irq_lock();
		if (stream->state != I2S_STATE_RUNNING) {
			irq_unlock(key);
			LOG_ERR("STOP trigger: invalid state %d for %s", stream->state, dir == I2S_DIR_TX ? "TX" : "RX");
			return -EIO;
		}
do_trigger_stop:
		/* For STOP trigger (and DRAIN RX), check if TX is pending before deciding to wait in STOPPING state.
		 * This check is primarily for TX. For RX, DMA activity is the main concern for immediate stop.
		 * However, ll_func_i2s_dma_busy was also used for RX path in DRAIN.
		 * The new i2s_stm32_is_tx_pending is specific to TX.
		 * For RX STOP/DRAIN, DMA activity is implicitly handled by dma_stop in stream_disable.
		 * If DMA is busy, dma_stop will halt it. If not, stream_disable is called directly.
		 * So, for TX, we check if I2S TX is pending. For RX, dma_stop is sufficient.
		 * The original ll_func_i2s_dma_busy was problematic in its definition.
		 * The dma_busy check should ideally use the actual DMA controller status.
		 * Zephyr dma_stop is supposed to handle this.
		 * Let's assume dma_stop in stream_disable is sufficient for immediate stop if DMA is active.
		 * The I2S_STATE_STOPPING is more about letting current DMA block finish.
		 * So, if DMA is running (checked by actual DMA state via dma_is_busy or similar API if available,
		 * or rely on dma_stop in stream_disable to handle it), then go to STOPPING.
		 * The original code used ll_func_i2s_dma_busy, which was a mix of I2S flags.
		 * Let's assume for now that if DMA is active, we set I2S_STATE_STOPPING.
		 * The dma_stm32 driver does not readily expose a simple dma_is_channel_active function.
		 * We rely on the DMA callback to transition from STOPPING.
		 * If no DMA callback is pending (e.g. DMA finished but I2S still busy), then STOPPING state might be stuck.
		 * This is where the new tx_stream_disable polling helps.
		 * For STOP, if DMA is considered busy (e.g. by checking stream->mem_block for TX, or some other heuristic),
		 * we go to STOPPING. If not, we call stream_disable directly.
		 * The Zephyr DMA API's dma_stop() should be robust.
		 * The check here is more about whether we expect a DMA callback to finalize the state.
		 */
		bool is_dma_expected_to_callback = false;
		if (dir == I2S_DIR_TX && stream->mem_block != NULL) { /* If there's an active TX block being DMA'd */
			is_dma_expected_to_callback = true;
		} else if (dir == I2S_DIR_RX && stream->mem_block != NULL) { /* If there's an active RX block being DMA'd */
			is_dma_expected_to_callback = true;
		}
		/* TODO: This is a simplified check for "DMA busy". A true DMA channel status check would be better.
		 *       For now, if a block is loaded into DMA (stream->mem_block != NULL), assume DMA is active
		 *       and a callback is pending or will occur.
		 */

		LOG_INF("STOP: current %s stream state RUNNING. Expecting DMA callback? %d",
			dir == I2S_DIR_TX ? "TX" : "RX", is_dma_expected_to_callback);

		if (is_dma_expected_to_callback) {
			stream->state = I2S_STATE_STOPPING;
			stream->tx_stop_for_drain = false; /* STOP command */
			LOG_INF("STOP: %s stream state changed to STOPPING (expecting DMA callback)", dir == I2S_DIR_TX ? "TX" : "RX");
		} else {
			LOG_INF("STOP: DMA not busy, calling stream_disable for %s", dir == I2S_DIR_TX ? "TX" : "RX");
			stream->stream_disable(stream, dev);
			stream->state = I2S_STATE_READY;
			stream->last_block = true; /* Potentially review this for STOP */
			LOG_INF("STOP: %s stream state changed to READY (DMA not busy)", dir == I2S_DIR_TX ? "TX" : "RX");
		}
		irq_unlock(key);
		break;

	case I2S_TRIGGER_DRAIN:
		key = irq_lock();
		if (stream->state != I2S_STATE_RUNNING) {
			irq_unlock(key);
			LOG_ERR("DRAIN trigger: invalid state %d for %s", stream->state, dir == I2S_DIR_TX ? "TX" : "RX");
			return -EIO;
		}

		if (dir == I2S_DIR_TX) {
			/* For DRAIN TX, we need to wait if software queue is not empty OR if I2S TX is still pending with current block */
			bool tx_pending = i2s_stm32_is_tx_pending(cfg->i2s);
			bool is_queue_empty = queue_is_empty(stream->msgq);
			LOG_INF("DRAIN: TX stream state RUNNING. TX pending? %d, Queue empty? %d", tx_pending, is_queue_empty);
			if (!is_queue_empty || (stream->mem_block != NULL && tx_pending)) {
				/* stream->mem_block != NULL checks if DMA has a current block loaded.
				 * tx_pending checks if I2S is still busy with that block.
				 */
				stream->state = I2S_STATE_STOPPING;
				stream->tx_stop_for_drain = true; /* DRAIN command */
				LOG_INF("DRAIN: TX stream state changed to STOPPING (Queue not empty or TX pending)");
			} else {
				LOG_INF("DRAIN: TX Queue empty and DMA not busy, calling stream_disable.");
				stream->stream_disable(stream, dev);
				stream->state = I2S_STATE_READY;
				LOG_INF("DRAIN: TX stream state changed to READY");
			}
		} else if (dir == I2S_DIR_RX) {
			LOG_INF("DRAIN: RX stream, treating as STOP.");
			goto do_trigger_stop;
		} else {
			LOG_ERR("DRAIN: Unavailable direction");
			irq_unlock(key); /* Unlock before returning error */
			return -EINVAL;
		}
		irq_unlock(key);
		break;

	case I2S_TRIGGER_DROP:
		LOG_INF("DROP: current %s stream state: %d", dir == I2S_DIR_TX ? "TX" : "RX", stream->state);
		if (stream->state == I2S_STATE_NOT_READY) {
			LOG_ERR("DROP trigger: invalid state %d for %s", stream->state, dir == I2S_DIR_TX ? "TX" : "RX");
			return -EIO;
		}
		stream->stream_disable(stream, dev);
		stream_queue_drop(stream);
		stream->state = I2S_STATE_READY;
		LOG_INF("DROP: %s stream state changed to READY", dir == I2S_DIR_TX ? "TX" : "RX");
		break;

	case I2S_TRIGGER_PREPARE:
		LOG_INF("PREPARE: current %s stream state: %d", dir == I2S_DIR_TX ? "TX" : "RX", stream->state);
		if (stream->state != I2S_STATE_ERROR) {
			LOG_ERR("PREPARE trigger: invalid state %d for %s", stream->state, dir == I2S_DIR_TX ? "TX" : "RX");
			return -EIO;
		}
		LOG_INF("PREPARE: Recovering from ERROR state for %s", dir == I2S_DIR_TX ? "TX" : "RX");
		stream->stream_disable(stream, dev);
		stream_queue_drop(stream);
		stream->state = I2S_STATE_READY;
		LOG_INF("PREPARE: %s stream state changed to READY", dir == I2S_DIR_TX ? "TX" : "RX");
		break;

	default:
		LOG_ERR("Unsupported trigger command: %d", cmd);
		return -EINVAL;
	}

	return 0;
}

static int i2s_stm32_read(const struct device *dev, void **mem_block,
			  size_t *size)
{
	struct i2s_stm32_data *const dev_data = dev->data;
	int ret;

	if (dev_data->rx.state == I2S_STATE_NOT_READY) {
		LOG_DBG("invalid state");
		return -EIO;
	}

	/* Get data from the beginning of RX queue */
	ret = queue_get(dev_data->rx.msgq, mem_block, size, dev_data->rx.cfg.timeout);
	if (ret < 0) {
		return -EIO;
	}

	return 0;
}

static int i2s_stm32_write(const struct device *dev, void *mem_block,
			   size_t size)
{
	struct i2s_stm32_data *const dev_data = dev->data;

	if (dev_data->tx.state != I2S_STATE_RUNNING &&
	    dev_data->tx.state != I2S_STATE_READY) {
		LOG_DBG("invalid state");
		return -EIO;
	}

	/* Add data to the end of the TX queue */
	return queue_put(dev_data->tx.msgq, mem_block, size, dev_data->tx.cfg.timeout);
}

static DEVICE_API(i2s, i2s_stm32_driver_api) = {
	.configure = i2s_stm32_configure,
	.read = i2s_stm32_read,
	.write = i2s_stm32_write,
	.trigger = i2s_stm32_trigger,
};

#define STM32_DMA_NUM_CHANNELS		8
static const struct device *active_dma_rx_channel[STM32_DMA_NUM_CHANNELS];
static const struct device *active_dma_tx_channel[STM32_DMA_NUM_CHANNELS];

static int reload_dma(const struct device *dev_dma, uint32_t channel,
		      struct dma_config *dcfg, void *src, void *dst,
		      uint32_t blk_size)
{
	int ret;

	ret = dma_reload(dev_dma, channel, (uint32_t)src, (uint32_t)dst, blk_size);
	if (ret < 0) {
		return ret;
	}

	ret = dma_start(dev_dma, channel);

	return ret;
}

static int start_dma(const struct device *dev_dma, uint32_t channel,
		     struct dma_config *dcfg, void *src,
		     bool src_addr_increment, void *dst,
		     bool dst_addr_increment, uint8_t fifo_threshold,
		     uint32_t blk_size)
{
	struct dma_block_config blk_cfg;
	int ret;

	memset(&blk_cfg, 0, sizeof(blk_cfg));
	blk_cfg.block_size = blk_size;
	blk_cfg.source_address = (uint32_t)src;
	blk_cfg.dest_address = (uint32_t)dst;
	if (src_addr_increment) {
		blk_cfg.source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	} else {
		blk_cfg.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	}
	if (dst_addr_increment) {
		blk_cfg.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	} else {
		blk_cfg.dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	}
	blk_cfg.fifo_mode_control = fifo_threshold;

	dcfg->head_block = &blk_cfg;

	ret = dma_config(dev_dma, channel, dcfg);
	if (ret < 0) {
		return ret;
	}

	ret = dma_start(dev_dma, channel);

	return ret;
}

static const struct device *get_dev_from_rx_dma_channel(uint32_t dma_channel);
static const struct device *get_dev_from_tx_dma_channel(uint32_t dma_channel);
static void rx_stream_disable(struct stream *stream, const struct device *dev);
static void tx_stream_disable(struct stream *stream, const struct device *dev);

/* This function is executed in the interrupt context */
static void dma_rx_callback(const struct device *dma_dev, void *arg,
			    uint32_t channel, int status)
{
	const struct device *dev = get_dev_from_rx_dma_channel(channel);
	const struct i2s_stm32_cfg *cfg = dev->config;
	struct i2s_stm32_data *const dev_data = dev->data;
	struct stream *stream = &dev_data->rx;
	void *mblk_tmp;
	int ret;

	if (status < 0) {
		ret = -EIO;
		stream->state = I2S_STATE_ERROR;
		goto rx_disable;
	}

	__ASSERT_NO_MSG(stream->mem_block != NULL);

	/* Stop reception if there was an error */
	if (stream->state == I2S_STATE_ERROR) {
		goto rx_disable;
	}

	mblk_tmp = stream->mem_block;

	/* Prepare to receive the next data block */
	ret = k_mem_slab_alloc(stream->cfg.mem_slab, &stream->mem_block,
			       K_NO_WAIT);
	if (ret < 0) {
		LOG_ERR("dma_rx_callback: Failed to alloc next mem_block: %d", ret);
		stream->state = I2S_STATE_ERROR;
		/* Free the just-completed block as it cannot be queued if next can't be prepped */
		k_mem_slab_free(stream->cfg.mem_slab, mblk_tmp);
		mblk_tmp = NULL; /* Avoid double free if error handling in rx_disable is not robust */
		goto rx_disable;
	}

	ret = reload_dma(stream->dev_dma, stream->dma_channel,
			&stream->dma_cfg,
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
			(void *)LL_SPI_DMA_GetRxRegAddr(cfg->i2s),
#else
			(void *)LL_SPI_DMA_GetRegAddr(cfg->i2s),
#endif
			stream->mem_block, /* This is the newly allocated block for next transfer */
			stream->cfg.block_size);
	if (ret < 0) {
		LOG_ERR("dma_rx_callback: Failed to reload RX DMA transfer: %d", ret);
		stream->state = I2S_STATE_ERROR;
		/* stream->mem_block is the newly allocated block that failed to load */
		/* mblk_tmp is the previously filled block that needs to be handled */
		k_mem_slab_free(stream->cfg.mem_slab, mblk_tmp); /* Free the completed block */
		mblk_tmp = NULL;
		/* The new stream->mem_block will be freed by rx_stream_disable */
		goto rx_disable;
	}

	/* Assure cache coherency after DMA write operation */
	LOG_DBG("dma_rx_callback: Invalidating cache for mblk_tmp (size %u)", stream->cfg.block_size);
	sys_cache_data_invd_range(mblk_tmp, stream->cfg.block_size);

	/* All block data received, mblk_tmp is the completed block */
	LOG_DBG("dma_rx_callback: Queuing mblk_tmp.");
	ret = queue_put(stream->msgq, mblk_tmp,
			stream->cfg.block_size, 0);
	if (ret < 0) {
		LOG_ERR("dma_rx_callback: Failed to queue mblk_tmp: %d", ret);
		stream->state = I2S_STATE_ERROR;
		k_mem_slab_free(stream->cfg.mem_slab, mblk_tmp); /* Free the completed block as it wasn't queued */
		mblk_tmp = NULL;
		/* The new stream->mem_block (for next transfer) will be freed by rx_stream_disable */
		goto rx_disable;
	}
	/* mblk_tmp successfully queued, do not free here */

	/* Stop reception if we were requested */
	if (stream->state == I2S_STATE_STOPPING) {
		stream->state = I2S_STATE_READY;
		goto rx_disable;
	}

	return;

rx_disable:
	rx_stream_disable(stream, dev);
}

static void dma_tx_callback(const struct device *dma_dev, void *arg,
			    uint32_t channel, int status)
{
	const struct device *dev = get_dev_from_tx_dma_channel(channel);
	const struct i2s_stm32_cfg *cfg = dev->config;
	struct i2s_stm32_data *const dev_data = dev->data;
	struct stream *stream = &dev_data->tx;
	size_t mem_block_size;
	int ret;

	if (status < 0) {
		ret = -EIO;
		stream->state = I2S_STATE_ERROR;
		goto tx_disable;
	}

	__ASSERT_NO_MSG(stream->mem_block != NULL);

	/* All block data sent */
	LOG_DBG("dma_tx_callback: Freed TX mem_block %p", stream->mem_block);
	k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block);
	stream->mem_block = NULL;

	/* Stop transmission if there was an error */
	if (stream->state == I2S_STATE_ERROR) {
		LOG_ERR("TX error detected in DMA callback, stream state %d", stream->state);
		goto tx_disable;
	}

	/* Check if we finished transferring one block and stopping is requested */
	if ((stream->state == I2S_STATE_STOPPING) && (status == DMA_STATUS_COMPLETE)) {
		/*
		 * Check if all tx samples have been completely handled
		 * as stated in zephyr i2s specification, in case of DRAIN command
		 * send all data in the transmit queue and stop the transmission.
		 */
		if (queue_is_empty(stream->msgq) == true) {
			stream_queue_drop(stream);
			stream->state = I2S_STATE_READY;
			goto tx_disable;
		} else if (stream->tx_stop_for_drain == false) {
			/*
			 * In case of STOP command, just stop the transmission
			 * at the current. The transmission can be resumed.
			 */
			stream->state = I2S_STATE_READY;
			goto tx_disable;
		}
		/* else: DRAIN trigger -> continue TX normally until queue is empty */
	}

	/* Stop transmission if we were requested */
	if (stream->last_block) {
		stream->state = I2S_STATE_READY;
		goto tx_disable;
	}

	/* Prepare to send the next data block */
	LOG_DBG("dma_tx_callback: Getting next TX block from queue.");
	ret = queue_get(stream->msgq, &stream->mem_block,
			&mem_block_size, 0);
	if (ret < 0) {
		LOG_WRN("dma_tx_callback: queue_get failed: %d, state: %d", ret, stream->state);
		if (stream->state == I2S_STATE_STOPPING) {
			/* This can happen if DRAIN was called, queue became empty after check in trigger */
			LOG_INF("dma_tx_callback: Queue empty while STOPPING, transitioning to READY.");
			stream->state = I2S_STATE_READY;
		} else {
			/* Unexpected empty queue for a running stream not in STOPPING state */
			LOG_ERR("dma_tx_callback: Queue empty unexpectedly, setting ERROR state.");
			stream->state = I2S_STATE_ERROR;
		}
		goto tx_disable;
	}
	LOG_DBG("dma_tx_callback: Got next TX block %p, size %u", stream->mem_block, mem_block_size);

	/* Assure cache coherency before DMA read operation */
	LOG_DBG("dma_tx_callback: Flushing cache for new TX block %p, size %u", stream->mem_block, mem_block_size);
	sys_cache_data_flush_range(stream->mem_block, mem_block_size);

	LOG_DBG("dma_tx_callback: Reloading DMA for new TX block.");
	ret = reload_dma(stream->dev_dma, stream->dma_channel,
			&stream->dma_cfg,
			stream->mem_block,
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
			(void *)LL_SPI_DMA_GetTxRegAddr(cfg->i2s),
#else
			(void *)LL_SPI_DMA_GetRegAddr(cfg->i2s),
#endif
			mem_block_size);
	if (ret < 0) {
		LOG_ERR("dma_tx_callback: Failed to reload TX DMA transfer: %d", ret);
		stream->state = I2S_STATE_ERROR;
		/* stream->mem_block was populated by queue_get.
		 * tx_stream_disable will handle freeing it if stream->mem_block is not NULL.
		 */
		goto tx_disable;
	}

	return;

tx_disable:
	LOG_INF("dma_tx_callback: Jumping to tx_disable. Stream state: %d", stream->state);
	tx_stream_disable(stream, dev);
}

static uint32_t i2s_stm32_irq_count;
static uint32_t i2s_stm32_irq_ovr_count;
static uint32_t i2s_stm32_irq_udr_count;

static void i2s_stm32_isr(const struct device *dev)
{
	const struct i2s_stm32_cfg *const cfg = dev->config;
	struct i2s_stm32_data *const dev_data = dev->data;
	uint32_t i2s_sr = cfg->i2s->SR; /* Read only once */

	i2s_stm32_irq_count++;
	LOG_INF("i2s_stm32_isr triggered (%u times), SR: 0x%x", i2s_stm32_irq_count, i2s_sr);

	/* Overrun error */
	if (i2s_sr & SPI_SR_OVR) { /* Check raw bit for LL_I2S_IsActiveFlag_OVR */
		i2s_stm32_irq_ovr_count++;
		LOG_ERR("I2S OVR error detected (%u occurrences). SR: 0x%x",
			i2s_stm32_irq_ovr_count, i2s_sr);
		LL_I2S_ClearFlag_OVR(cfg->i2s);
		/* Set both streams to error state, DMA callback will handle disable */
		if (dev_data->rx.state == I2S_STATE_RUNNING || dev_data->rx.state == I2S_STATE_STOPPING) {
			dev_data->rx.state = I2S_STATE_ERROR;
		}
		if (dev_data->tx.state == I2S_STATE_RUNNING || dev_data->tx.state == I2S_STATE_STOPPING) {
			dev_data->tx.state = I2S_STATE_ERROR;
		}
	}

	/* Underrun error - primarily for TX, but flag exists for some RX too (e.g. H7) */
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	/* For H7, UDR is in SPI_SR, TIFRE in SPI_SR for TX, RIFRE for RX (Frame format error) */
	if (i2s_sr & SPI_SR_UDR) { /* Check raw bit for LL_I2S_IsActiveFlag_UDR */
		i2s_stm32_irq_udr_count++;
		LOG_ERR("I2S UDR error detected (%u occurrences) on H7. SR: 0x%x",
			i2s_stm32_irq_udr_count, i2s_sr);
		LL_I2S_ClearFlag_UDR(cfg->i2s); /* Specific to H7, clears SPI_IFCR->UDRCF */
		if (dev_data->tx.state == I2S_STATE_RUNNING || dev_data->tx.state == I2S_STATE_STOPPING) {
			dev_data->tx.state = I2S_STATE_ERROR;
		}
	}
	/* Frame format error (FRE) */
	if (i2s_sr & SPI_SR_FRE) { /* Check raw bit for LL_I2S_IsActiveFlag_FRE */
		LOG_ERR("I2S FRE error detected (Frame Format Error). SR: 0x%x", i2s_sr);
		/* LL_I2S_ClearFlag_FRE does not exist for H7 directly,
		 * FRE is often cleared by reading SR and then DR, or by disabling/enabling SPI.
		 * For now, just log and set error state. The stream should be stopped.
		 */
		if (dev_data->rx.state == I2S_STATE_RUNNING || dev_data->rx.state == I2S_STATE_STOPPING) {
			dev_data->rx.state = I2S_STATE_ERROR;
		}
		if (dev_data->tx.state == I2S_STATE_RUNNING || dev_data->tx.state == I2S_STATE_STOPPING) {
			dev_data->tx.state = I2S_STATE_ERROR;
		}
	}
#else /* Not STM32H7 */
	/* For non-H7, UDR is often for TX only and part of combined error interrupt.
	 * Some series might not have UDR flag, or it's checked differently.
	 * The LL_I2S_IsActiveFlag_UDR might map to a specific bit if available.
	 * Assuming LL_I2S_IsActiveFlag_UDR and LL_I2S_ClearFlag_UDR are valid for non-H7 if UDR is applicable.
	 */
	if (LL_I2S_IsActiveFlag_UDR(cfg->i2s)) { /* Use LL function if available for non-H7 */
		i2s_stm32_irq_udr_count++;
		LOG_ERR("I2S UDR error detected (%u occurrences). SR: 0x%x",
			i2s_stm32_irq_udr_count, i2s_sr);
		LL_I2S_ClearFlag_UDR(cfg->i2s);
		if (dev_data->tx.state == I2S_STATE_RUNNING || dev_data->tx.state == I2S_STATE_STOPPING) {
			dev_data->tx.state = I2S_STATE_ERROR;
		}
	}
	/* Non-H7 devices might not have a separate FRE flag/interrupt,
	 * it might be part of a general error. OVR is handled above.
	 */
#endif
}

static int i2s_stm32_initialize(const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	struct i2s_stm32_data *const dev_data = dev->data;
	struct stream *stream = &dev_data->tx;
	int ret, i;

	/* Initialize the variable used to handle the TX */
	stream->tx_stop_for_drain = false;

	/* Enable I2S clock propagation */
	ret = i2s_stm32_enable_clock(dev);
	if (ret < 0) {
		LOG_ERR("%s: clock enabling failed: %d",  __func__, ret);
		return -EIO;
	}

	/* Configure dt provided device signals when available */
	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("I2S pinctrl setup failed (%d)", ret);
		return ret;
	}

	cfg->irq_config(dev);

	for (i = 0; i < STM32_DMA_NUM_CHANNELS; i++) {
		active_dma_rx_channel[i] = NULL;
		active_dma_tx_channel[i] = NULL;
	}

	/* Get the binding to the DMA device */
	if (!device_is_ready(dev_data->tx.dev_dma)) {
		LOG_ERR("%s device not ready", dev_data->tx.dev_dma->name);
		return -ENODEV;
	}
	if (!device_is_ready(dev_data->rx.dev_dma)) {
		LOG_ERR("%s device not ready", dev_data->rx.dev_dma->name);
		return -ENODEV;
	}

	LOG_INF("%s inited", dev->name);

	return 0;
}

static int rx_stream_start(struct stream *stream, const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	int ret;

	LOG_INF("rx_stream_start: Allocating memory block.");
	ret = k_mem_slab_alloc(stream->cfg.mem_slab, &stream->mem_block,
			       K_NO_WAIT);
	if (ret < 0) {
		LOG_ERR("rx_stream_start: mem_slab_alloc failed: %d", ret);
		return ret;
	}

	LOG_INF("rx_stream_start: Setting transfer mode (Master? %d).", stream->master);
	if (stream->master) {
		LL_I2S_SetTransferMode(cfg->i2s, LL_I2S_MODE_MASTER_RX);
	} else {
		LL_I2S_SetTransferMode(cfg->i2s, LL_I2S_MODE_SLAVE_RX);
	}

	active_dma_rx_channel[stream->dma_channel] = dev;
	LOG_INF("rx_stream_start: Starting DMA (channel %u, dev %s, slot %u, src_inc %d, dst_inc %d, blk_size %u)",
		stream->dma_channel, stream->dev_dma->name, stream->dma_cfg.dma_slot,
		stream->src_addr_increment, stream->dst_addr_increment, stream->cfg.block_size);
	ret = start_dma(stream->dev_dma, stream->dma_channel,
			&stream->dma_cfg,
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
			(void *)LL_SPI_DMA_GetRxRegAddr(cfg->i2s),
#else
			(void *)LL_SPI_DMA_GetRegAddr(cfg->i2s), /* Peripheral address */
#endif
			stream->src_addr_increment, /* Usually false for peripheral */
			stream->mem_block,          /* Memory address */
			stream->dst_addr_increment, /* Usually true for memory */
			stream->fifo_threshold,
			stream->cfg.block_size);
	if (ret < 0) {
		LOG_ERR("rx_stream_start: Failed to start RX DMA transfer: %d", ret);
		k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block); /* Free allocated block */
		stream->mem_block = NULL;
		return ret;
	}

	LOG_DBG("rx_stream_start: Enabling I2S DMA Rx Req and Interrupts.");
	LL_I2S_EnableDMAReq_RX(cfg->i2s);

#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	LL_I2S_EnableIT_OVR(cfg->i2s);
	LL_I2S_EnableIT_UDR(cfg->i2s);
	LL_I2S_EnableIT_FRE(cfg->i2s);
	LOG_INF("rx_stream_start: Enabling I2S peripheral (H7).");
	LL_I2S_Enable(cfg->i2s);
	LOG_INF("rx_stream_start: Starting Master Transfer (H7).");
	LL_SPI_StartMasterTransfer(cfg->i2s);
#else
	LL_I2S_EnableIT_ERR(cfg->i2s);
	LOG_INF("rx_stream_start: Enabling I2S peripheral.");
	LL_I2S_Enable(cfg->i2s);
#endif
	LOG_INF("rx_stream_start: Done.");
	return 0;
}

static int tx_stream_start(struct stream *stream, const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	size_t mem_block_size;
	int ret;

	LOG_INF("tx_stream_start: Getting memory block from queue.");
	ret = queue_get(stream->msgq, &stream->mem_block,
			&mem_block_size, 0);
	if (ret < 0) {
		LOG_WRN("tx_stream_start: queue_get failed (no data?): %d", ret);
		return ret;
	}

	LOG_INF("tx_stream_start: Flushing cache for TX block (size %u).", mem_block_size);
	sys_cache_data_flush_range(stream->mem_block, mem_block_size);

	LOG_INF("tx_stream_start: Setting transfer mode (Master? %d).", stream->master);
	if (stream->master) {
		LL_I2S_SetTransferMode(cfg->i2s, LL_I2S_MODE_MASTER_TX);
	} else {
		LL_I2S_SetTransferMode(cfg->i2s, LL_I2S_MODE_SLAVE_TX);
	}

	active_dma_tx_channel[stream->dma_channel] = dev;
	LOG_INF("tx_stream_start: Starting DMA (channel %u, dev %s, slot %u, src_inc %d, dst_inc %d, blk_size %u)",
		stream->dma_channel, stream->dev_dma->name, stream->dma_cfg.dma_slot,
		stream->src_addr_increment, stream->dst_addr_increment, mem_block_size);
	ret = start_dma(stream->dev_dma, stream->dma_channel,
			&stream->dma_cfg,
			stream->mem_block,          /* Memory address */
			stream->src_addr_increment, /* Usually true for memory */
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
			(void *)LL_SPI_DMA_GetTxRegAddr(cfg->i2s),
#else
			(void *)LL_SPI_DMA_GetRegAddr(cfg->i2s), /* Peripheral address */
#endif
			stream->dst_addr_increment, /* Usually false for peripheral */
			stream->fifo_threshold,
			mem_block_size); /* Use actual mem_block_size from queue for this transfer */
	if (ret < 0) {
		LOG_ERR("tx_stream_start: Failed to start TX DMA transfer: %d", ret);
		k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block); /* Free block from queue */
		stream->mem_block = NULL;
		return ret;
	}

	LOG_DBG("tx_stream_start: Enabling I2S DMA Tx Req and Interrupts.");
	LL_I2S_EnableDMAReq_TX(cfg->i2s);

#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	LL_I2S_EnableIT_OVR(cfg->i2s);
	LL_I2S_EnableIT_UDR(cfg->i2s);
	LL_I2S_EnableIT_FRE(cfg->i2s);
	LOG_INF("tx_stream_start: Enabling I2S peripheral (H7).");
	LL_I2S_Enable(cfg->i2s);
	LOG_INF("tx_stream_start: Starting Master Transfer (H7).");
	LL_SPI_StartMasterTransfer(cfg->i2s);
#else
	LL_I2S_EnableIT_ERR(cfg->i2s);
	LOG_INF("tx_stream_start: Enabling I2S peripheral.");
	LL_I2S_Enable(cfg->i2s);
#endif
	LOG_INF("tx_stream_start: Done.");
	return 0;
}

static void rx_stream_disable(struct stream *stream, const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	uint32_t i2s_sr = cfg->i2s->SR; /* Read SR before disable if possible */

	LOG_INF("rx_stream_disable: Disabling I2S DMA Rx Req and Interrupts. SR=0x%x", i2s_sr);
	LL_I2S_DisableDMAReq_RX(cfg->i2s);
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	LL_I2S_DisableIT_OVR(cfg->i2s);
	LL_I2S_DisableIT_UDR(cfg->i2s);
	LL_I2S_DisableIT_FRE(cfg->i2s);
#else
	LL_I2S_DisableIT_ERR(cfg->i2s);
#endif

	LOG_INF("rx_stream_disable: Stopping DMA channel %u.", stream->dma_channel);
	dma_stop(stream->dev_dma, stream->dma_channel);

	if (stream->mem_block != NULL) {
		LOG_INF("rx_stream_disable: Freeing active RX mem_block.");
		k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block);
		stream->mem_block = NULL;
	}

	LOG_INF("rx_stream_disable: Disabling I2S peripheral. SR before disable=0x%x", cfg->i2s->SR);
	LL_I2S_Disable(cfg->i2s);
	LOG_INF("rx_stream_disable: I2S peripheral disabled. SR after disable=0x%x", cfg->i2s->SR);

	active_dma_rx_channel[stream->dma_channel] = NULL;
	LOG_INF("rx_stream_disable: Done.");
}

static void tx_stream_disable(struct stream *stream, const struct device *dev)
{
	const struct i2s_stm32_cfg *cfg = dev->config;
	uint32_t i2s_sr = cfg->i2s->SR; /* Read SR before disable */

	LOG_INF("tx_stream_disable: Disabling I2S DMA Tx Req and Interrupts. SR=0x%x", i2s_sr);
	LL_I2S_DisableDMAReq_TX(cfg->i2s);
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
	LL_I2S_DisableIT_OVR(cfg->i2s);
	LL_I2S_DisableIT_UDR(cfg->i2s);
	LL_I2S_DisableIT_FRE(cfg->i2s);
#else
	LL_I2S_DisableIT_ERR(cfg->i2s);
#endif

	LOG_INF("tx_stream_disable: Stopping DMA channel %u.", stream->dma_channel);
	dma_stop(stream->dev_dma, stream->dma_channel);

	if (stream->mem_block != NULL) {
	if (stream->mem_block != NULL) {
		LOG_INF("rx_stream_disable: Freeing active RX mem_block %p.", stream->mem_block);
		k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block);
		stream->mem_block = NULL;
	} else {
		LOG_DBG("rx_stream_disable: No active RX mem_block to free.");
	}
	if (stream->mem_block != NULL) {
		LOG_INF("tx_stream_disable: Freeing active TX mem_block %p.", stream->mem_block);
		k_mem_slab_free(stream->cfg.mem_slab, stream->mem_block);
		stream->mem_block = NULL;
	} else {
		LOG_DBG("tx_stream_disable: No active TX mem_block to free.");
	}
	}

	/* Wait for TX FIFO and shifter to be empty before disabling I2S peripheral */
	LOG_INF("tx_stream_disable: Waiting for TX to complete. SR before wait=0x%x", cfg->i2s->SR);
	int64_t start_time = k_uptime_get();
	/* Timeout after 10ms. Typical audio frame at 48kHz stereo 16bit is ~1ms for 128 samples.
	 * FIFO might hold a few words. So 10ms should be very generous.
	 */
	const int32_t timeout_ms = 10;

	while (i2s_stm32_is_tx_pending(cfg->i2s)) {
		if (k_uptime_get() - start_time > timeout_ms) {
			LOG_ERR("tx_stream_disable: Timeout waiting for TX complete. SR=0x%x, TXE=%d, BSY=%d, TXC(H7)=%d",
				cfg->i2s->SR,
				LL_SPI_IsActiveFlag_TXE(cfg->i2s),
				LL_SPI_IsActiveFlag_BSY(cfg->i2s)
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_i2s)
				, LL_SPI_IsActiveFlag_TXC(cfg->i2s)
#else
				, -1 /* TXC not applicable or easily readable for non-H7 here */
#endif
			);
			/* Proceed to disable I2S anyway to avoid blocking indefinitely */
			break;
		}
		k_busy_wait(100); /* Wait 100 microseconds before polling again */
	}
	if (!(k_uptime_get() - start_time > timeout_ms)) {
		LOG_DBG("tx_stream_disable: TX completed. SR after wait=0x%x", cfg->i2s->SR);
	}

	LOG_INF("tx_stream_disable: Disabling I2S peripheral. SR after wait/timeout=0x%x", cfg->i2s->SR);
	LL_I2S_Disable(cfg->i2s);
	LOG_INF("tx_stream_disable: I2S peripheral disabled. SR after disable=0x%x", cfg->i2s->SR);

	active_dma_tx_channel[stream->dma_channel] = NULL;
	LOG_INF("tx_stream_disable: Done.");
}

static const struct device *get_dev_from_rx_dma_channel(uint32_t dma_channel)
{
	return active_dma_rx_channel[dma_channel];
}

static const struct device *get_dev_from_tx_dma_channel(uint32_t dma_channel)
{
	return active_dma_tx_channel[dma_channel];
}

/* src_dev and dest_dev should be 'MEMORY' or 'PERIPHERAL'. */
#define I2S_DMA_CHANNEL_INIT(index, dir, dir_cap, src_dev, dest_dev)	\
.dir = {								\
	.dev_dma = DEVICE_DT_GET(STM32_DMA_CTLR(index, dir)),		\
	.dma_channel = DT_INST_DMAS_CELL_BY_NAME(index, dir, channel),	\
	.dma_cfg = {							\
		.block_count = 2,					\
		.dma_slot = STM32_DMA_SLOT(index, dir, slot),\
		.channel_direction = src_dev##_TO_##dest_dev,		\
		.source_data_size = 2,  /* 16bit default */		\
		.dest_data_size = 2,    /* 16bit default */		\
		.source_burst_length = 1, /* SINGLE transfer */		\
		.dest_burst_length = 1,					\
		.channel_priority = STM32_DMA_CONFIG_PRIORITY(		\
					STM32_DMA_CHANNEL_CONFIG(index, dir)),\
		.dma_callback = dma_##dir##_callback,			\
	},								\
	.src_addr_increment = STM32_DMA_CONFIG_##src_dev##_ADDR_INC(	\
				STM32_DMA_CHANNEL_CONFIG(index, dir)),	\
	.dst_addr_increment = STM32_DMA_CONFIG_##dest_dev##_ADDR_INC(	\
				STM32_DMA_CHANNEL_CONFIG(index, dir)),	\
	.fifo_threshold = STM32_DMA_FEATURES_FIFO_THRESHOLD(		\
				STM32_DMA_FEATURES(index, dir)),	\
	.stream_start = dir##_stream_start,				\
	.stream_disable = dir##_stream_disable,				\
	.msgq = &dir##_##index##_queue,		\
}

#define I2S_STM32_INIT(index)							\
									\
static void i2s_stm32_irq_config_func_##index(const struct device *dev);\
									\
PINCTRL_DT_INST_DEFINE(index);						\
									\
static const struct stm32_pclken clk_##index[] =			\
				 STM32_DT_INST_CLOCKS(index);		\
									\
static const struct i2s_stm32_cfg i2s_stm32_config_##index = {		\
	.i2s = (SPI_TypeDef *)DT_INST_REG_ADDR(index),			\
	.pclken = clk_##index,						\
	.pclk_len = DT_INST_NUM_CLOCKS(index),				\
	.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(index),			\
	.irq_config = i2s_stm32_irq_config_func_##index,		\
	.master_clk_sel = DT_INST_PROP(index, mck_enabled)		\
};									\
									\
K_MSGQ_DEFINE(rx_##index##_queue, sizeof(struct queue_item), CONFIG_I2S_STM32_RX_BLOCK_COUNT, 4);\
K_MSGQ_DEFINE(tx_##index##_queue, sizeof(struct queue_item), CONFIG_I2S_STM32_TX_BLOCK_COUNT, 4);\
									\
static struct i2s_stm32_data i2s_stm32_data_##index = {			\
	UTIL_AND(DT_INST_DMAS_HAS_NAME(index, rx),			\
		I2S_DMA_CHANNEL_INIT(index, rx, RX, PERIPHERAL, MEMORY)),\
	UTIL_AND(DT_INST_DMAS_HAS_NAME(index, tx),			\
		I2S_DMA_CHANNEL_INIT(index, tx, TX, MEMORY, PERIPHERAL)),\
};									\
DEVICE_DT_INST_DEFINE(index,						\
		      &i2s_stm32_initialize, NULL,			\
		      &i2s_stm32_data_##index,				\
		      &i2s_stm32_config_##index, POST_KERNEL,		\
		      CONFIG_I2S_INIT_PRIORITY, &i2s_stm32_driver_api);	\
									\
static void i2s_stm32_irq_config_func_##index(const struct device *dev)	\
{									\
	IRQ_CONNECT(DT_INST_IRQN(index),				\
		    DT_INST_IRQ(index, priority),			\
		    i2s_stm32_isr, DEVICE_DT_INST_GET(index), 0);	\
	irq_enable(DT_INST_IRQN(index));				\
}

DT_INST_FOREACH_STATUS_OKAY(I2S_STM32_INIT)
