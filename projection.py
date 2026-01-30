from math import pi
import numpy as np

def intensity_image(pcl, h_res):

    x_lidar = pcl[:,0]
    y_lidar = pcl[:,1]
    z_lidar = pcl[:,2]
    i_lidar = pcl[:,3] # intensity
    r_lidar = pcl[:,4].astype(int) # ring
    d_lidar = np.sqrt(x_lidar**2 + y_lidar**2) # 2D depth
    v_angle = np.arctan2(z_lidar, d_lidar)*180/pi # vertical algle of the point

    h_res_rad = h_res * (pi/180)
    x_img = np.arctan2(-y_lidar, x_lidar)/ h_res_rad
    x_min = -360.0 / h_res / 2
    x_img = np.array(x_img) - x_min
    x_max = 360.0 / h_res
    x_img_u = np.round(x_img).astype(int)
    x_img_u[x_img_u<1] = 1

    img = np.zeros((int(32), int(round(x_max))), dtype=np.uint8)

    order = {}

    for ring_index in range(32):

        ind = r_lidar == ring_index
        v = v_angle[ind]
        key = f'{ring_index}'
        order[key] = v[0] # {'[ring number]': [vertical angle], ... }

    order_by_ring = sorted(order.items(), key=lambda item:item[1]) # order dictionary by vertical angle component

    for element in enumerate(order_by_ring):

        idx = element[0] # i th image row (from 0~31)
        ring_number = int(element[1][0]) # ring number correspond to the ith image row
        index = r_lidar == int(ring_number) # to filter data which have the corresponding ring number
        x_img_u_ring = x_img_u[index] # pixel position horizontally mapped in corresponding row of image
        i_ring= i_lidar[index]

        for i in range(len(x_img_u_ring)):
            img[31-idx, x_img_u_ring[i]-1]= i_ring[i]

    return img


def range_image(pcl, h_res, max_depth=100.0):

    x_lidar = pcl[:,0]
    y_lidar = pcl[:,1]
    z_lidar = pcl[:,2]
    r_lidar = pcl[:,4].astype(int) # ring
    d_lidar = np.sqrt(x_lidar**2 + y_lidar**2 + z_lidar**2) # 3D depth
    v_angle = np.arctan2(z_lidar, np.sqrt(x_lidar**2 + y_lidar**2))*180/pi # vertical angle of the point

    h_res_rad = h_res * (pi/180)
    x_img = np.arctan2(-y_lidar, x_lidar)/ h_res_rad
    x_min = -360.0 / h_res / 2
    x_img = np.array(x_img) - x_min
    x_max = 360.0 / h_res
    x_img_u = np.round(x_img).astype(int)
    x_img_u[x_img_u<1] = 1

    # normalize depth to 0-255
    d_normalized = np.clip(d_lidar / max_depth * 255, 0, 255).astype(np.uint8)

    img = np.zeros((int(32), int(round(x_max))), dtype=np.uint8)

    order = {}

    for ring_index in range(32):

        ind = r_lidar == ring_index
        v = v_angle[ind]
        key = f'{ring_index}'
        order[key] = v[0] # {'[ring number]': [vertical angle], ... }

    order_by_ring = sorted(order.items(), key=lambda item:item[1]) # order dictionary by vertical angle component

    for element in enumerate(order_by_ring):

        idx = element[0] # i th image row (from 0~31)
        ring_number = int(element[1][0]) # ring number correspond to the ith image row
        index = r_lidar == int(ring_number) # to filter data which have the corresponding ring number
        x_img_u_ring = x_img_u[index] # pixel position horizontally mapped in corresponding row of image
        d_ring = d_normalized[index]

        for i in range(len(x_img_u_ring)):
            img[31-idx, x_img_u_ring[i]-1] = d_ring[i]

    return img
