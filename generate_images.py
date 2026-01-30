import numpy as np
from matplotlib import pyplot as plt
from projection import intensity_image, range_image

# Load point cloud data (CSV format: x, y, z, intensity, ring)
lidar_data = 'sample.csv'
data = np.loadtxt(lidar_data, delimiter=',')

HRES = 0.1986

# Generate intensity image
intensity_img = intensity_image(data, HRES)
plt.imsave('intensity.png', intensity_img, cmap='gray')

# Generate range image
range_img = range_image(data, HRES)
plt.imsave('range.png', range_img, cmap='gray')