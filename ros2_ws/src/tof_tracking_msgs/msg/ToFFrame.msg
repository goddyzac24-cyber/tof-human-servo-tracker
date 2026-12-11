std_msgs/Header header
uint8 rows
uint8 columns
uint8 targets_per_zone
uint32 stream_count
int16 sensor_temperature_c
string source_format

# Zone-major arrays. Empty quality arrays mean that the serial format did not provide them.
float32[] distance_mm
float32[] raw_distance_mm
uint8[] status
float32[] sigma_mm
float32[] signal_kcps_spad
float32[] reflectance_percent
float32[] ambient_kcps_spad
uint8[] target_count

# Zone-major, then target-major arrays of length rows*columns*targets_per_zone.
float32[] target_distance_mm
uint8[] target_status
float32[] target_sigma_mm
float32[] target_signal_kcps_spad
float32[] target_reflectance_percent
