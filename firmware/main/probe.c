#include "probe.h"
#include "config.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;       // stays NULL if this chip has no calibration data
static adc_channel_t s_channel;

void probe_init(void)
{
    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(PIN_PROBE, &unit, &s_channel));

    const adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = unit};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    // 12 dB attenuation lets the ADC measure up to about 3.1 V
    const adc_oneshot_chan_cfg_t chan_cfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_channel, &chan_cfg));

    // Turns raw counts into mV, using values measured at the chip factory
    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit, .chan = s_channel, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        s_cali = NULL;
    }
}

int probe_read_mv(void)
{
    if (!s_cali) {
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(ADC_SETTLE_MS) + 1);  // +1 because the first tick may be a short one

    int sorted[ADC_SAMPLES];
    for (int i = 0; i < ADC_SAMPLES; i++) {
        int raw, mv;
        if (adc_oneshot_read(s_adc, s_channel, &raw) != ESP_OK ||
            adc_cali_raw_to_voltage(s_cali, raw, &mv) != ESP_OK) {
            return -1;
        }
        int j = i;                                 // insert it in order, smallest first
        while (j > 0 && sorted[j - 1] > mv) {
            sorted[j] = sorted[j - 1];
            j--;
        }
        sorted[j] = mv;
        vTaskDelay(pdMS_TO_TICKS(ADC_SAMPLE_GAP_MS));
    }
    return sorted[ADC_SAMPLES / 2];                // the middle one, so a few bad readings don't matter
}
