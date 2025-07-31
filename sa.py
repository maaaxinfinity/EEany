# opencv 采集图像，知足制作数据集，按下空格键保存图像并编号，按下q键退出程序。
import cv2
import os

# 采集图像
cap = cv2.VideoCapture(0)

# 按下空格键保存图像并编号
count = 0
while(True):
    ret, frame = cap.read()
    cv2.imshow('frame', frame)
    if cv2.waitKey(1) & 0xFF == ord(' '):
        cv2.imwrite('image'+str(count)+'.jpg', frame)
        count += 1
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# 按下q键退出程序
cap.release()
cv2.destroyAllWindows()