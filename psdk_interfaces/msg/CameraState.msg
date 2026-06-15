std_msgs/Header header
uint8 payload_index         # see enum E_DjiMountPosition in dji_typedef.h
# Zoom
float32 zoom_factor         # Current optical zoom factor
float32 max_zoom_factor     # Maximum optical zoom factor
# Focus
uint8 focus_mode            # see enum E_DjiCameraManagerFocusMode (0:AFC, 1:AFS, 2:Manual)
float32 focus_x             # Focus target x in screen, range [0,1] (0,0 = top-left)
float32 focus_y             # Focus target y in screen, range [0,1]
