# Single industrial equipment visual detection (pixel bbox + class + confidence).
string device_type        # valve | gauge | cabinet | unknown
float32 confidence        # [0.0 .. 1.0]
int32 bbox_x
int32 bbox_y
int32 bbox_w
int32 bbox_h
string evidence
