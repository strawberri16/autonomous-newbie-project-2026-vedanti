# controller.py
#
# Faulty decision logic for the 2026 Autonomous Newbie Project.
# Recruits will mainly modify this file
#
# Sign convention:
# lane_offset_m:
#   negative = vehicle is left of lane center
#   positive = vehicle is right of lane center
#
# heading_error_deg:
#   negative = vehicle heading points left of desired direction
#   positive = vehicle heading points right of desired direction
#
# Steering output semantics:
# "LEFT" means command the vehicle to steer / move left.
# "RIGHT" means command the vehicle to steer / move right.
# Therefore:
# - positive lane_offset_m means vehicle is right of center, so LEFT is corrective
# - positive heading_error_deg means vehicle points right of desired direction, so LEFT is corrective

VALID_STEERING = {"LEFT", "RIGHT", "STRAIGHT"}
VALID_SPEED    = {"ACCELERATE", "SLOW", "STOP"}


def controller(
    obstacle_distance_m,
    lane_offset_m,
    heading_error_deg,
    speed_mps,
    e_stop,
    left_clear,
    right_clear,
    sensor_valid
):
    """
    Returns:
        (steering, speed_action)

        steering:
            "LEFT", "RIGHT", "STRAIGHT"

        speed_action:
            "ACCELERATE", "SLOW", "STOP"
    """

    DANGER_OBSTACLE_M = 1.0
    CAUTION_OBSTACLE_M = 2.0

    MILD_HEADING_DEG = 3.0
    LARGE_HEADING_DEG = 15.0

    MILD_OFFSET_M = 0.15
    LARGE_OFFSET_M = 0.40

    HIGH_SPEED_MPS = 3.0

    centered = abs(lane_offset_m) <= MILD_OFFSET_M
    small_heading_error = abs(heading_error_deg) <= MILD_HEADING_DEG
    
    #if you cant trust the sensor, STOP
    if not sensor_valid:
        return "STRAIGHT", "STOP"

    #emergency stop works now, the original bug caused it to stop only if obstacle was also <= 1.0m    if e_stop:
    if e_stop:
        return "STRAIGHT", "STOP"

    #OBSTACLE AHEAD, dangerously close
    if obstacle_distance_m <= DANGER_OBSTACLE_M:
        if not left_clear and not right_clear:
            #all sides blocked so STOP 
            return "STRAIGHT", "STOP"
        elif left_clear and not right_clear:
            #Left is open and right not clear so LEFT
            return "LEFT", "STOP"
        elif right_clear and not left_clear:
            #right is open and left not clear so RIGHT
            return "RIGHT", "STOP"
        else:
            #both sides are clear, but obstacle right ahead
            if lane_offset_m > 0 or heading_error_deg > 0:
                #vehicle is right of centre so go LEFT
                return "LEFT", "STOP"
            elif lane_offset_m < 0 or heading_error_deg < 0:
                #vehicle if left of centre so go RIGHT
                return "RIGHT", "STOP"
            else:
                #obstacle right ahead, aligned so STOP
                return "LEFT", "STOP"


    #OBSTACLE AHEAD,cautionary distance
    if obstacle_distance_m <= CAUTION_OBSTACLE_M:
        if not left_clear and not right_clear:
            #all sides blocked so SLOW 
            return "STRAIGHT", "SLOW"
        elif left_clear and not right_clear:
            #left is clear and right not clear
            return "LEFT", "SLOW"
        elif right_clear and not left_clear:
            #right is clear and left is not clear
            return "RIGHT", "SLOW"
        else:
            #both sides clear, STEER
            if lane_offset_m > 0 or heading_error_deg > 0:
                return "LEFT", "SLOW"
            elif lane_offset_m < 0 or heading_error_deg < 0:
                return "RIGHT", "SLOW"
            else:
                return "STRAIGHT", "SLOW"

    #HIGH SPEED, steer and slow
    if speed_mps >= HIGH_SPEED_MPS:
        if abs(heading_error_deg) > LARGE_HEADING_DEG or abs(lane_offset_m) > LARGE_OFFSET_M:
            if lane_offset_m > 0 or heading_error_deg > 0:
                return "LEFT", "SLOW"
            else:
                return "RIGHT", "SLOW"

    #MILD DRIFT, fix and accelerate 
    if not centered or not small_heading_error:
        if lane_offset_m > 0 or heading_error_deg > 0:
            return "LEFT", "ACCELERATE"
        elif lane_offset_m < 0 or heading_error_deg < 0:
            return "RIGHT", "ACCELERATE"


    return "STRAIGHT", "ACCELERATE"