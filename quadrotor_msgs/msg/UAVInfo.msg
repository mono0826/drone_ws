Header header
# 当前状态：底层控制器状态机
string current_state_mode # 当前状态 manual_ctrl, auto_hover, auto_takeoff, auto_land, cmd_ctrl
# 当前模式：底层控制器模式
string current_cmd_mode # 当前模式 XYZ, XYZ_VEL, XYZ_ATT, XYZ_JERK, YAW, YAW_VEL

# 当前状态
State current_state
# 目标状态  
State des_state
