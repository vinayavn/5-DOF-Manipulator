import cv2
import numpy as np

def nothing(x):
    pass


cap = cv2.VideoCapture(0)


image_path = 'rgb2.png'
image = cv2.imread(image_path)
#print(image)
#ret, image = cap.read()
image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
image_hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
image_lab = cv2.cvtColor(image, cv2.COLOR_BGR2Lab)

cv2.namedWindow('image')

cv2.createTrackbar('R_low', 'image', 0, 255, nothing)
cv2.createTrackbar('G_low', 'image', 0, 255, nothing)
cv2.createTrackbar('B_low', 'image', 0, 255, nothing)
cv2.createTrackbar('R_high', 'image', 210, 255, nothing)
cv2.createTrackbar('G_high', 'image', 250, 255, nothing)
cv2.createTrackbar('B_high', 'image', 117, 255, nothing)

while True:
    r_low = cv2.getTrackbarPos('R_low', 'image')
    g_low = cv2.getTrackbarPos('G_low', 'image')
    b_low = cv2.getTrackbarPos('B_low', 'image')
    r_high = cv2.getTrackbarPos('R_high', 'image')
    g_high = cv2.getTrackbarPos('G_high', 'image')
    b_high = cv2.getTrackbarPos('B_high', 'image')

    lower_yellow_rgb = np.array([r_low, g_low, b_low])
    upper_yellow_rgb = np.array([r_high, g_high, b_high])

    mask_rgb = cv2.inRange(image_rgb, lower_yellow_rgb, upper_yellow_rgb)
    result_rgb = cv2.bitwise_and(image_rgb, image_rgb, mask=mask_rgb)

    result_bgr = cv2.cvtColor(result_rgb, cv2.COLOR_RGB2BGR)
    cv2.imshow('image', result_bgr)

    k = cv2.waitKey(1) & 0xFF
    if k == 27:  # Press 'ESC' 
        break

cap.release()
cv2.destroyAllWindows()






# HSV slidebar

cv2.namedWindow('image')

cv2.createTrackbar('H_low', 'image', 26, 255, nothing)
cv2.createTrackbar('S_low', 'image', 18, 255, nothing)
cv2.createTrackbar('V_low', 'image', 133, 255, nothing)
cv2.createTrackbar('H_high', 'image', 54, 255, nothing)
cv2.createTrackbar('S_high', 'image', 223, 255, nothing)
cv2.createTrackbar('V_high', 'image', 255, 255, nothing)

while True:
    h_low = cv2.getTrackbarPos('H_low', 'image')
    s_low = cv2.getTrackbarPos('S_low', 'image')
    v_low = cv2.getTrackbarPos('V_low', 'image')
    h_high = cv2.getTrackbarPos('H_high', 'image')
    s_high = cv2.getTrackbarPos('S_high', 'image')
    v_high = cv2.getTrackbarPos('V_high', 'image')

    lower_yellow_hsv = np.array([h_low, s_low, v_low])
    upper_yellow_hsv = np.array([h_high, s_high, v_high])

    mask_hsv = cv2.inRange(image_hsv, lower_yellow_hsv, upper_yellow_hsv)
    result_hsv = cv2.bitwise_and(image_hsv, image_hsv, mask=mask_hsv)

    result_bgr = cv2.cvtColor(result_hsv, cv2.COLOR_HSV2BGR)
    cv2.imshow('image', result_bgr)

    k = cv2.waitKey(1) & 0xFF
    if k == 27:  # Press 'ESC'
        break

cv2.destroyAllWindows()




# slide bar

cv2.namedWindow('image')

cv2.createTrackbar('L_low', 'image', 135, 255, nothing)
cv2.createTrackbar('a_low', 'image', 96, 255, nothing)
cv2.createTrackbar('b_low', 'image', 135, 255, nothing)
cv2.createTrackbar('L_high', 'image', 231, 255, nothing)
cv2.createTrackbar('a_high', 'image', 123, 255, nothing)
cv2.createTrackbar('b_high', 'image', 198, 255, nothing)

while True:
    l_low = cv2.getTrackbarPos('L_low', 'image')
    a_low = cv2.getTrackbarPos('a_low', 'image')
    b_low = cv2.getTrackbarPos('b_low', 'image')
    l_high = cv2.getTrackbarPos('L_high', 'image')
    a_high = cv2.getTrackbarPos('a_high', 'image')
    b_high = cv2.getTrackbarPos('b_high', 'image')

    lower_yellow_lab = np.array([l_low, a_low, b_low])
    upper_yellow_lab = np.array([l_high, a_high, b_high])

    mask_lab = cv2.inRange(image_lab, lower_yellow_lab, upper_yellow_lab)
    result_lab = cv2.bitwise_and(image_lab, image_lab, mask=mask_lab)

    result_bgr = cv2.cvtColor(result_lab, cv2.COLOR_Lab2BGR)
    cv2.imshow('image', result_bgr)

    k = cv2.waitKey(1) & 0xFF
    if k == 27:  # Press 'ESC' to exit
        break

cv2.destroyAllWindows()
