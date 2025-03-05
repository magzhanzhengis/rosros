import numpy as np
import ikpy.chain

URDF_PATH = "/home/jetson/catkin_ws/src/main/src/ARM.xml"
PREV_ANGLES = None  # Store previous joint angles

# def set_urdf_path(path):
#     global URDF_PATH
#     URDF_PATH = path

def move(deltax=0, deltay=0, deltaz=0, base=0, shoulder=0, elbow=0):
    global URDF_PATH
    if URDF_PATH is None:
        return "URDF not defined, set it by typing set_urdf_path(path)"
    kamila_angles = [base,shoulder,elbow]
    # Create the chain from the URDF with the specified active links.
    my_chain = ikpy.chain.Chain.from_urdf_file(
        URDF_PATH, active_links_mask=[False, True, True, True, False]
    )
    
    # Handling previous angles: use defaults (in radians) if kamila_angles is None,
    # otherwise convert provided angles (assumed in degrees) with necessary adjustments.
    if kamila_angles == [0,0,0]:
        PREV_ANGLES = [0, 0, np.radians(-95), np.radians(-150), 0]
        print(np.degrees(PREV_ANGLES)) 
    else:
        base = base
        shoulder -= 90
        elbow -=150
        PREV_ANGLES = np.radians([0, base, shoulder,elbow, 0])
        print(np.degrees(PREV_ANGLES))        
    
    # Compute the current end-effector position using forward kinematics.
    previous_position = my_chain.forward_kinematics(PREV_ANGLES)
    x, y, z = previous_position[:3, 3]
    
    # Create a target frame by copying the identity matrix and updating its translation.
    frame_target = np.eye(4)
    frame_target[:3, 3] = [x + deltax + 0.0001, y + deltay, z + deltaz]
    print("issue is here")
    # Compute inverse kinematics for the target frame.
    target_angles = my_chain.inverse_kinematics_frame(frame_target, PREV_ANGLES)
    
    # Convert the computed angles to degrees and round to 2 decimal places.
    target_angles_rounded = [round(np.degrees(angle), 2) for angle in target_angles]
    
    # Slice out the active joint values (indices 1 to 4).
    result = target_angles_rounded[1:4]
    # Replace any occurrence of -0.0 with 0.
    result = [0 if angle == -0.0 else angle for angle in result]
    
    # Conditional adjustments:
    # If the first joint angle (result[0]) is between -45° and 45°,
    # then check if the second joint angle is below -95°.
    if -45 <= result[0] <= 45:
        if result[1] < -97:
            print("разьеб ровера")
            return None  
    
    result[1] += 95  
    result[2] += 150
    return result
    