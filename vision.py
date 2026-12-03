import numpy as np
import math
import matplotlib.pyplot as plt
from machinevisiontoolbox import Image
import calibrate
import config

def find_cubes(image_file):
    full_image = Image.Read(image_file, dtype="float32")    
    gray_image = full_image.mono()
    gray_image.disp(title="gray")
    smooth = gray_image.smooth(config.BLUR_SIGMA)          # Gaussian blur
    T = smooth.otsu()
    binary_image = smooth.threshold(T)
    binary_image.disp(title="binary")
    blobs = binary_image.blobs()
    cubes = []
    for blob in blobs:
        if math.isclose(blob.circularity, np.pi/4, abs_tol=config.CIRCULARITY_TOL):
            cubes.append(blob.centroid)
    print(cubes)
    if not cubes:
        return cubes

    full_image.disp(title="full_image")
    u, v = zip(*cubes)                         # [(u, v), ...] -> (u1, u2, ...), (v1, v2, ...)
    plt.plot(u, v, "r+", markersize=15, markeredgewidth=2)

    for i, (x, y) in enumerate(cubes):         # optional: number each cube
        plt.text(x + 10, y - 10, str(i), color="red", fontsize=12)
    
    return cubes

if __name__ == "__main__":
    find_cubes("shapes.jpg")
    plt.show()              # keeps all windows open until you close them