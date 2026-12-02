// USB16: no converter clock. The device clock is the EMAC's PTP clock itself
// (already disciplined by ptpv1), and the pump follows it, so there is no
// actuator; these remain for the media clock's and the telemetry's callers.
#include "mclk_hw.h"

esp_err_t mclk_hw_init(void) { return ESP_OK; }
void      mclk_hw_set_ppb(int32_t ppb) { (void)ppb; }
int32_t   mclk_hw_get_ppb(void) { return 0; }
uint32_t  mclk_hw_lsb_ppb(void) { return 0; }
