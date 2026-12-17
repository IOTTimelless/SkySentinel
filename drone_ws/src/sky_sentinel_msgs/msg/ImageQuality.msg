# Image quality assessment result for SkySentinel perception.
string status             # OK | IMAGE_QUALITY_LOW
bool acceptable
float32 sharpness         # Laplacian variance
float32 mean_brightness   # Mean grayscale intensity [0..255]
float32 underexposed_ratio
float32 overexposed_ratio
float32 occlusion_ratio   # Estimated dark/uniform occlusion coverage [0..1]
uint32 width
uint32 height
string reason
