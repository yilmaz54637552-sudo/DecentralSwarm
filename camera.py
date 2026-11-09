import cv2

pipeline = (
    "udpsrc port=5600 caps=\"application/x-rtp, media=(string)video, "
    "clock-rate=(int)90000, encoding-name=(string)H264\" ! "
    "rtph264depay ! avdec_h264 ! videoconvert ! appsink drop=1"
)

cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

if not cap.isOpened():
    print("Hata: GStreamer pipeline açılamadı. OpenCV GStreamer desteğini kontrol et.")
    exit()

while True:
    ret, frame = cap.read()
    if not ret:
        break

    cv2.imshow("CameraGST Stream", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()