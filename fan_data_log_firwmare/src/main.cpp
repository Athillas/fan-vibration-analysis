#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ADXL345_WE.h>
#include <atomic>
#include <inttypes.h>
#include "esp_timer.h"
#include "config.h"

namespace
{

	// ADXL345 settings. ODR_HZ must match the ADXL345_DATA_RATE_800 call in setup().
	constexpr int ODR_HZ = 800;
	constexpr int RANGE_G = 4;
	constexpr float LSB_MG = 3.9f;		   // full-resolution scale factor, all ranges
	constexpr uint8_t FIFO_WATERMARK = 16; // drain every ~20 ms; FIFO overflows after 32 (40 ms)
	constexpr int64_t SAMPLE_PERIOD_US = 1000000 / ODR_HZ;
	static_assert(ODR_HZ == 800, "setup() is hardwired to ADXL345_DATA_RATE_800");

	// DS18B20 12-bit conversion takes up to 750 ms.
	constexpr uint32_t TEMP_CONVERSION_MS = 800;
	static_assert(cfg::TEMP_PERIOD_MS > TEMP_CONVERSION_MS, "temperature period too short");

	constexpr size_t QUEUE_LEN = 512; // ~640 ms of accelerometer samples

	enum class Kind : uint8_t
	{
		Accel,
		Temp,
		Tach,
		Event
	};

	struct Record
	{
		Kind kind;
		int64_t t_us;	 // esp_timer_get_time(), us since boot
		uint32_t a;		 // Accel: seq, Tach: pulses, Event: detail
		uint32_t b;		 // Tach: interval_us
		int16_t x, y, z; // Accel: raw LSB
		float ambient, motor;
		const char *code; // Event: string literal
	};

	OneWire oneWire(cfg::PIN_ONEWIRE);
	DallasTemperature sensors(&oneWire);
	ADXL345_WE acc(&Wire, cfg::ADXL_I2C_ADDR);

	QueueHandle_t recordQueue;
	QueueHandle_t watermarkQueue; // ISR timestamps of FIFO watermark events

	std::atomic<uint32_t> queueDrops{0};
	volatile uint32_t isrMisses = 0;
	volatile uint32_t tachPulses = 0;

	void IRAM_ATTR tachIsr() { tachPulses++; }

	void IRAM_ATTR adxlWatermarkIsr()
	{
		const int64_t t = esp_timer_get_time();
		BaseType_t woken = pdFALSE;
		if (xQueueSendFromISR(watermarkQueue, &t, &woken) != pdTRUE)
			isrMisses++;
		if (woken)
			portYIELD_FROM_ISR();
	}

	void push(const Record &r)
	{
		if (xQueueSend(recordQueue, &r, 0) != pdTRUE)
			queueDrops.fetch_add(1);
	}

	void pushEvent(const char *code, uint32_t detail)
	{
		Record r = {};
		r.kind = Kind::Event;
		r.t_us = esp_timer_get_time();
		r.code = code;
		r.a = detail;
		push(r);
	}

	[[noreturn]] void fatal(const char *what)
	{
		Serial.printf("E,%" PRId64 ",FATAL_%s,0\n", esp_timer_get_time(), what);
		Serial.flush();
		for (;;)
			vTaskDelay(portMAX_DELAY);
	}

	void accelTask(void *)
	{
		int64_t tIsr;
		uint32_t seq = 0;
		for (;;)
		{
			xQueueReceive(watermarkQueue, &tIsr, portMAX_DELAY);

			// Read INT_SOURCE before draining: reading data can clear the overrun flag.
			const uint8_t src = acc.readAndClearInterrupts();
			if (acc.checkInterrupt(src, ADXL345_OVERRUN))
				pushEvent("FIFO_OVERRUN", 0);

			// At the watermark interrupt the FIFO held exactly FIFO_WATERMARK samples, oldest
			// first, and the newest one had just been written. Entries arriving while the task
			// was waiting are numbered on past the watermark.
			const uint8_t n = acc.getFifoStatus() & 0x3F; // FIFO_STATUS bits 5:0 = entry count
			for (uint8_t i = 0; i < n; i++)
			{
				xyzFloat raw;
				acc.getRawValues(&raw); // each read pops one FIFO entry
				Record r = {};
				r.kind = Kind::Accel;
				r.t_us = tIsr + (int64_t(i) - (FIFO_WATERMARK - 1)) * SAMPLE_PERIOD_US;
				r.a = seq++;
				r.x = int16_t(raw.x);
				r.y = int16_t(raw.y);
				r.z = int16_t(raw.z);
				push(r);
			}
		}
	}

	void tachTask(void *)
	{
		TickType_t wake = xTaskGetTickCount();
		uint32_t prevCount = tachPulses;
		int64_t prevT = esp_timer_get_time();
		for (;;)
		{
			vTaskDelayUntil(&wake, pdMS_TO_TICKS(cfg::TACH_WINDOW_MS));
			const uint32_t count = tachPulses;
			const int64_t t = esp_timer_get_time();
			Record r = {};
			r.kind = Kind::Tach;
			r.t_us = t;
			r.a = count - prevCount;
			r.b = uint32_t(t - prevT);
			push(r);
			prevCount = count;
			prevT = t;
		}
	}

	void tempTask(void *)
	{
		TickType_t wake = xTaskGetTickCount();
		for (;;)
		{
			const int64_t tStart = esp_timer_get_time(); // reported time = conversion start
			sensors.requestTemperatures();				 // non-blocking, see setWaitForConversion
			vTaskDelay(pdMS_TO_TICKS(TEMP_CONVERSION_MS));
			const float ambient = sensors.getTempC(cfg::ROM_AMBIENT);
			const float motor = sensors.getTempC(cfg::ROM_MOTOR);
			const bool ambientOk = ambient != DEVICE_DISCONNECTED_C;
			const bool motorOk = motor != DEVICE_DISCONNECTED_C;
			if (!ambientOk)
				pushEvent("TEMP_DISCONNECTED", 0);
			if (!motorOk)
				pushEvent("TEMP_DISCONNECTED", 1);
			if (ambientOk && motorOk)
			{
				Record r = {};
				r.kind = Kind::Temp;
				r.t_us = tStart;
				r.ambient = ambient;
				r.motor = motor;
				push(r);
			}
			vTaskDelayUntil(&wake, pdMS_TO_TICKS(cfg::TEMP_PERIOD_MS));
		}
	}

	// Longest line is an accelerometer record, about 52 bytes, so 96 always fits.
	int format(const Record &r, char *buf, size_t size)
	{
		switch (r.kind)
		{
		case Kind::Accel:
			return snprintf(buf, size, "A,%" PRIu32 ",%" PRId64 ",%d,%d,%d\n", r.a, r.t_us, r.x, r.y, r.z);
		case Kind::Temp:
			return snprintf(buf, size, "T,%" PRId64 ",%.2f,%.2f\n", r.t_us, r.ambient, r.motor);
		case Kind::Tach:
			return snprintf(buf, size, "F,%" PRId64 ",%" PRIu32 ",%" PRIu32 "\n", r.t_us, r.a, r.b);
		case Kind::Event:
			return snprintf(buf, size, "E,%" PRId64 ",%s,%" PRIu32 "\n", r.t_us, r.code, r.a);
		}
		return 0;
	}

	void writerTask(void *)
	{
		uint32_t reportedDrops = 0;
		uint32_t reportedMisses = 0;
		Record r;
		char line[96];
		for (;;)
		{
			if (xQueueReceive(recordQueue, &r, pdMS_TO_TICKS(100)) == pdTRUE)
			{
				const int n = format(r, line, sizeof line);

				if (n <= 0 || n >= sizeof(line))
				{
					continue;
				}

				const size_t written = Serial.write(
					reinterpret_cast<const uint8_t *>(line),
					size_t(n));

				if (written != size_t(n))
				{
					Serial.printf("E,%" PRId64 ",TRANSMISSION_ERROR,%" PRIu32 "\n", esp_timer_get_time(), written - size_t(n));
				}
			}
			const uint32_t drops = queueDrops.load();
			if (drops != reportedDrops)
			{
				Serial.printf("E,%" PRId64 ",QUEUE_DROP,%" PRIu32 "\n", esp_timer_get_time(), drops - reportedDrops);
				reportedDrops = drops;
			}
			const uint32_t misses = isrMisses;
			if (misses != reportedMisses)
			{
				Serial.printf("E,%" PRId64 ",ISR_MISS,%" PRIu32 "\n", esp_timer_get_time(), misses - reportedMisses);
				reportedMisses = misses;
			}
		}
	}

} // namespace

void setup()
{
	Serial.begin(cfg::BAUD);
	Serial.printf("H,fw=1,odr_hz=%d,range_g=%d,lsb_mg=%.1f,tach_window_ms=%" PRIu32 ",temp_period_ms=%" PRIu32 "\n",
				  ODR_HZ, RANGE_G, LSB_MG, cfg::TACH_WINDOW_MS, cfg::TEMP_PERIOD_MS);

	recordQueue = xQueueCreate(QUEUE_LEN, sizeof(Record));
	watermarkQueue = xQueueCreate(4, sizeof(int64_t));
	if (!recordQueue || !watermarkQueue)
		fatal("NO_MEMORY");

	sensors.begin();
	sensors.setResolution(12);
	sensors.setWaitForConversion(false);

	if (!Wire.begin(cfg::PIN_I2C_SDA, cfg::PIN_I2C_SCL))
		fatal("I2C_BEGIN");
	Wire.setClock(400000);
	if (!acc.init())
		fatal("ACCEL_INIT");
	acc.setDataRate(ADXL345_DATA_RATE_800);
	acc.setRange(ADXL345_RANGE_4G);
	acc.setFullRes(true);
	// DATA_READY cannot be disabled, so move it (and OVERRUN) off INT1: only the watermark
	// may drive the pin that is wired to the ESP32.
	acc.setInterrupt(ADXL345_DATA_READY, INT_PIN_2);
	acc.setInterrupt(ADXL345_OVERRUN, INT_PIN_2);
	acc.setInterrupt(ADXL345_WATERMARK, INT_PIN_1);
	acc.setFifoParameters(ADXL345_TRIGGER_INT_1, FIFO_WATERMARK);

	pinMode(cfg::PIN_TACH, INPUT); // external pull-up on the board
	attachInterrupt(digitalPinToInterrupt(cfg::PIN_TACH), tachIsr, FALLING);
	pinMode(cfg::PIN_ADXL_INT1, INPUT);
	attachInterrupt(digitalPinToInterrupt(cfg::PIN_ADXL_INT1), adxlWatermarkIsr, RISING);

	xTaskCreatePinnedToCore(writerTask, "writer", 4096, nullptr, 2, nullptr, 0);
	xTaskCreatePinnedToCore(accelTask, "accel", 4096, nullptr, 3, nullptr, 1);
	xTaskCreatePinnedToCore(tachTask, "tach", 2048, nullptr, 2, nullptr, 1);
	xTaskCreatePinnedToCore(tempTask, "temp", 4096, nullptr, 2, nullptr, 1);

	// Start the FIFO last: INT1 is level-triggered, so a watermark that asserted before the
	// ISR and task existed would never produce a rising edge.
	acc.readAndClearInterrupts();
	acc.setFifoMode(ADXL345_STREAM);
}

void loop() { vTaskDelete(nullptr); }