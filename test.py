import  cv2
import numpy as np
image=cv2.imread(r'D:\project\WIN_20260719_18_30_54_Pro.jpg')
gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

margin = 25
warp_size=500
ordered = np.float32([
    [498, 97],
    [1037, 137],
    [953, 647],
    [503, 542]
])
dst_pts = np.float32([
    [margin, margin],
    [warp_size - margin, margin],
    [warp_size - margin, warp_size - margin],
    [margin, warp_size - margin]
])
M = cv2.getPerspectiveTransform(ordered, dst_pts)
warped = cv2.warpPerspective(gray, M, (warp_size, warp_size))
cv2.imshow('warped',warped)
cv2.waitKey(0)