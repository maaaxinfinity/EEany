

# def set_pid_params(motor:Motor, pos_kp:float=None,Kp:float=3, Ki:float=0.1, speed_filter:float=0.8,is_temp:bool=True):
#         Kp = Kp
#         Ki = Ki
#         speed_filter = speed_filter
#         info = motor.get_device_info()
#         sys_data = motor.read_system_data()
#         original_params = motor.read_system_params()
#         print(original_params)
        
        
#         new_params = original_params.copy()  # 复制原始参数
#         new_params['speed_kp'] = Kp    # 设置新的速度环Kp
#         new_params['speed_ki'] = Ki    # 设置新的速度环Ki
#         new_params['speed_filter'] = speed_filter  # 设置新的速度滤波系数
        
#         if pos_kp is not None: 
#             new_params['pos_kp'] = pos_kp  # 设置新的位置环Kp
        
#         # 临时写入参数（不保存）
#         try:
#             if is_temp:
#                 print("正在配置临时参数...")
#                 motor.write_system_params_temp(new_params)
#             else:
#                 print("正在配置永久参数...")
#                 motor.save_system_params(new_params)
#                 print("配置成功！重启电机以生效。")
#         except Exception as e:
#             print(f"更新PID参数失败: {e}")
#             print("将继续使用原始参数")
            


# def PD_control(data:dict, target_position:float=0, target_speed:float=0,Kp:float=30,Kd:float=3, angle:bool=True)->float:    
#     """
#     位置控制函数，输入目标位置和速度，输出电机指令
#     """
#     if angle:
#         output = Kp * (target_position - data['single_turn_angle']) + Kd * (target_speed - data['speed'])
#         return output
#     else:
#         # TODO: 转换为角度
#         # 计算
#         # 输出
#         pass    
    
def PD_control(target_position:float=0,position:float=0,velocity:float=0, target_speed:float=0,Kp:float=30,Kd:float=3, angle:bool=True)->float:    
    """
    位置控制函数，输入目标位置和速度，输出电机指令
    """
    if angle:
        output = Kp * (target_position - position) + Kd * (target_speed -velocity)
        return output
    else:
        # TODO: 转换为角度
        # 计算
        # 输出
        pass    

def calculate_angle(distance: float,target_position: list = [0, 0], R: list = None, T: list = None) -> float:
    """
    位置控制函数，输入目标位置和速度，输出电机指令。
    
    参数:
    target_position (list): 目标位置，默认为 [0, 0]。
    speed (float): 目标速度，默认为 0。
    R (list, optional): 旋转矩阵，默认为 None。
    T (list, optional): 平移向量，默认为 None。
    
    返回:
    float: 电机指令。
    """
    # 初始化旋转矩阵和平移向量
    if R is None:
        R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    if T is None:
        T = [0, 0, 0]
        
    try:
        if distance == 0 | abs(distance) < 0.2:
            raise ValueError("距离过近，无法计算角度")
        
        
        
        yaw_angle = 0
        pitch_angle = 0

        return yaw_angle, pitch_angle

    except ValueError as e:
        print(e)
        return 0,0
    

