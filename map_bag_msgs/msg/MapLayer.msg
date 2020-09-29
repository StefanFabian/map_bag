string name
float64 resolution

# Only set for updates
int32 update_offset_row
int32 update_offset_col

int32 rows
int32 cols

# Compression method for the data field.
uint8 compression_method 0
# Quantisation accuracy (only used when compression_method != NONE).
float32 compression_accuracy

uint8 COMPRESSION_NONE=0
uint8 COMPRESSION_ZSTD=1
uint8 COMPRESSION_PREDICTIVE_QUANTISATION=2

# When NONE: raw float32 bytes (rows * cols * 4 bytes).
# When ZSTD: zstd-compressed stream of quantised floats.
# When PREDICTIVE_QUANTISATION: encoded blob with value_offset, validity_mask, and compressed residuals.
uint8[] data
