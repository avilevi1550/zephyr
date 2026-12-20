.. zephyr:code-sample:: stm32_hal_adc_dma_timer
   :name: Timer-triggered ADC with DMA using STM32Cube HAL

   Sample an ADC channel sequence at a fixed rate with a timer trigger and circular DMA,
   configured through STM32Cube HAL.

Overview
********

This sample drives ADC1, DMA1 and TIM3 of the STM32C071 directly through STM32Cube HAL;
Zephyr's ADC and DMA drivers are disabled in the board overlay.

- TIM3 counts at 1 MHz and overflows every 1 ms. Its update event is routed to TRGO.
- ADC1 (12 bit, PCLK/2, 160.5 cycles sampling time) converts the sequence IN0 (PA0,
  Arduino A0) and VREFINT on every rising edge of TIM3 TRGO.
- DMA1 channel 1, selected through the DMAMUX with request ``DMA_REQUEST_ADC1``, writes the
  results into a circular buffer of 64 sequences. The half-transfer and transfer-complete
  callbacks count completed half-buffers and keep the latest pair of values.
- Every second the sample prints the number of completed half-buffers, the measured
  sequence rate, the raw values, VDDA computed from VREFINT and the factory calibration
  value ``VREFINT_CAL``, and IN0 in mV. When ``VREFINT_CAL`` is not programmed (0 or
  0xFFFF) the typical VREFINT of 1212 mV is used and the output says so.
- After 5 seconds the sample prints ``HAL ADC TEST PASS`` if the sequence rate is within
  2% of 1000 per second, half-buffers keep completing, no ADC or DMA error was reported
  and the VREFINT value is plausible. Otherwise it prints ``HAL ADC TEST FAIL`` with the
  reason. Printing continues afterwards.

With :kconfig:option:`CONFIG_APP_ADC_FREE_RUNNING` the ADC is started by software in
continuous conversion mode instead, and the self-check does not test the sequence rate.

Requirements
************

The sample supports :zephyr:board:`nucleo_c071rb`. Apply the voltage to measure to PA0
(Arduino A0).

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/boards/st/hal_adc_dma_timer
   :board: nucleo_c071rb
   :goals: build flash
   :compact:

Sample Output
=============

The calibration values differ between devices.

.. code-block:: console

   STM32C071 HAL ADC + DMA + TIM3 demo (TIM3 TRGO 1 kHz)
   SystemCoreClock 48000000 Hz, PCLK 48000000 Hz, VREFINT_CAL 1655
   ADC calibration factor: 64
   TIM3: clk 48000000 Hz, PSC 47, ARR 999 -> 1000 Hz TRGO
   t=1s halves=31 rate=1000.0 seq/s IN0=2048 (1650 mV) VREFINT=1505 VDDA=3300 mV err=0
   ...
   HAL ADC TEST PASS
