# VLP-32C LiDAR to Range/Intensity Image Converter

A tool for converting VLP-32C LiDAR point cloud data into Range and Intensity Images.

## Overview

The VLP-32C sensor has a **non-uniform vertical angle resolution**, unlike typical LiDAR sensors. This makes simple spherical projection methods ineffective for generating proper range images. This project solves this problem using a **ring-based mapping approach**.

## VLP-32C Characteristics

### Non-uniform Vertical Angle Resolution

Each of the 32 beams has a different vertical angle:

```
[-25, -15.64, -11.31, -8.84, -7.25, -6.15, -5.33, -4.67, -4,
 -3.67, -3.33, -3, -2.67, -2.33, -2, -1.67, -1.33, -1, -0.67,
 -0.33, 0, 0.33, 0.67, 1, 1.33, 1.67, 2.33, 3.33, 4.67, 7, 10.33, 15]
```

### Challenges

1. **Ring-Angle Mismatch**: Ring numbers do not correspond to vertical angle order
   - e.g., Ring 0 does not have the smallest vertical angle (-25°)

2. **Non-uniform Horizontal Resolution**: Ranges from 0.1° to 0.4°, irregularly distributed
   - Even within the same ring, each point has slightly different horizontal angles

3. **Variable Point Count After Filtering**: Noise removal causes each ring to have different point counts

### Solution

1. **Ring-based Sorting**: Sort rings by their vertical angle values, then map to image rows
2. **Fixed HRES**: Since most angles are spaced ~0.2° apart, use `HRES = 0.1986°`

## Project Structure

```
NaverLabsCustomPackage/
├── README.md
├── requirements.txt
├── .gitignore
├── projection.py         # Ring-based projection algorithm (intensity & range)
└── generate_images.py    # Example usage script
```

## Requirements

```bash
pip install -r requirements.txt
```

## Input Format

The input must be a CSV file with the following format:

| Column | Description | Unit |
|--------|-------------|------|
| 0 | x | meters |
| 1 | y | meters |
| 2 | z | meters |
| 3 | intensity | 0-255 |
| 4 | ring | 0-31 (beam index) |

Example CSV:
```
1.234,0.567,-0.123,128,0
1.456,0.789,-0.234,255,1
...
```

**Note**: The `ring` field is essential for this algorithm. Standard VLP-32C packet decoders provide this information.

## Usage

```python
import numpy as np
from projection import intensity_image, range_image

# Load point cloud
data = np.loadtxt('your_data.csv', delimiter=',')

HRES = 0.1986  # Horizontal resolution (degrees)

# Generate images
intensity_img = intensity_image(data, HRES)
range_img = range_image(data, HRES, max_depth=100.0)
```

Or run the example script:

```bash
python generate_images.py
```

## Algorithm Details

### Image Generation Pipeline

```
1. Load point cloud (x, y, z, intensity, ring)
                    
2. Calculate vertical angle for each point: atan2(z, sqrt(x²+y²))
                    
3. Extract vertical angle per ring → Sort by vertical angle
                    
4. Calculate horizontal angle → Quantize with HRES (0.1986°) for column index
                    
5. Map to rows in sorted ring order
                    
6. Output: 32 x 1812 Image (Intensity or Range)
```

### Core Algorithm

```python
# Extract and sort vertical angles by ring
for ring_index in range(32):
    ind = r_lidar == ring_index
    v = v_angle[ind]
    order[f'{ring_index}'] = v[0]  # vertical angle for each ring

order_by_ring = sorted(order.items(), key=lambda item:item[1])

# Map to image in sorted order
for element in enumerate(order_by_ring):
    idx = element[0]                    # image row index (0~31)
    ring_number = int(element[1][0])    # ring number for this row
    # ...
    img[31-idx, x_img_u_ring[i]-1] = value[i]  # intensity or depth
```

## Output Specification

| Parameter | Value |
|-----------|-------|
| Image Height | 32 (channels) |
| Image Width | 1812 (360° / 0.1986°) |
| Pixel Value | Intensity (0-255) or Depth (normalized 0-255) |
| Format | Grayscale PNG |


## Notes

- This implementation is specifically designed for VLP-32C and may not work with other LiDAR models.
- For sensors with different vertical angle configurations, algorithm modifications will be required.
- The `ring` field in the input data is mandatory for the algorithm to work correctly.