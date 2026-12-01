#include <SPI.h>

#define ICM_SCK  18
#define ICM_MISO 19
#define ICM_MOSI 23
#define ICM_CS   32

void init_accel();

float get_accel_force_g();
