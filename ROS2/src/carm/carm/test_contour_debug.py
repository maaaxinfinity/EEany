import cv2
import numpy as np
from utils.Polygon import get_most_rectangular_contour

# Create a simple test image with a rectangle
test_image = np.zeros((400, 600), dtype=np.uint8)
cv2.rectangle(test_image, (100, 100), (300, 200), 255, -1)

# Find contours
contours, _ = cv2.findContours(test_image, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

print(f"Found {len(contours)} contours")

# Get the most rectangular contour
rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, test_image.shape)

print(f"rectangle_contours type: {type(rectangle_contours)}")
if rectangle_contours is not None:
    print(f"rectangle_contours shape: {rectangle_contours.shape}")
    print(f"rectangle_contours dtype: {rectangle_contours.dtype}")
    print(f"rectangle_contours length: {len(rectangle_contours)}")
    
    # Check if reshaping is needed
    if len(rectangle_contours.shape) == 2 and rectangle_contours.shape[1] == 2:
        print("Reshaping contour...")
        rectangle_contours = rectangle_contours.reshape((-1, 1, 2))
        print(f"After reshape: {rectangle_contours.shape}")
    
    # Try to draw the contour
    try:
        result_image = cv2.cvtColor(test_image, cv2.COLOR_GRAY2BGR)
        cv2.drawContours(result_image, [rectangle_contours], -1, (0, 255, 0), 2)
        print("Successfully drew contour!")
        
        # Try to fill the contour
        mask = np.zeros_like(test_image)
        cv2.drawContours(mask, [rectangle_contours], -1, 255, -1)
        print("Successfully filled contour!")
        
    except Exception as e:
        print(f"Error drawing contour: {e}")

print(f"rectangle_corners type: {type(rectangle_corners)}")
if rectangle_corners is not None:
    print(f"rectangle_corners shape: {rectangle_corners.shape}")
    print(f"rectangle_corners: {rectangle_corners}") 