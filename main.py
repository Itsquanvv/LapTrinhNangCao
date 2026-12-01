
import utime
from machine import Pin


import LineSensor
import MotorDriver

# --- CẤU HÌNH THÔNG SỐ MẶC ĐỊNH ---
rspeed = 327        # Tốc độ chạy thẳng (0 - 1023)
turn_speed = 829    # Tốc độ xoay khi vào cua vuông / tìm vạch

Kp = 0.74
Ki = 0.00
Kd = 0.91


previous_error = 0
I = 0

# Khai báo thêm biến khóa chống xoay kép ngay phía trên vòng lặp while True:
last_turn_time = 0

# LED báo trạng thái (sáng khi xe đang chạy)
led = Pin(2, Pin.OUT)
led.value(0)

# LED báo mất line tại GPIO 25 (sáng khi tất cả cảm biến không thấy vạch)
led_lost = Pin(25, Pin.OUT)
led_lost.value(0)

def constrain(val, min_val, max_val):
    if val < min_val:
        return min_val
    if val > max_val:
        return max_val
    return val

# --- HÀM TÍNH TOÁN PID ---
def pid_line_follow(error):
    global previous_error, I

    P = error
    I += error
    D = error - previous_error

    pid_val = Kp * P + Ki * I + Kd * D
    previous_error = error

    # Tự động hãm nhẹ tốc độ khi vào cua cong
    actual_speed = max(150, rspeed - int(abs(error) * 0.14))

    # Giới hạn xung đầu ra an toàn trong dải [-1023, 1023]
    left_speed = int(constrain(actual_speed - pid_val, -1023, 1023))
    right_speed = int(constrain(actual_speed + pid_val, -1023, 1023))

    MotorDriver.motor_drive(left_speed, right_speed)


# --- VÒNG LẶP CHÍNH ---
MotorDriver.stop_motors()
print("He thong san sang! Xe se bat dau chay sau 2 giay...")
utime.sleep(2)

led.value(1)

while True:
    s = [
        1 if sensor.value() == LineSensor.BLACK_LINE_LEVEL else 0
        for sensor in LineSensor.sensors
    ]
    is_no_line = (sum(s) == 0) or (sum(s) == 5)
    led_lost.value(1 if is_no_line else 0)
    
    now = utime.ticks_ms()
    can_turn = utime.ticks_diff(now, last_turn_time) > 600  # Chỉ cho phép rẽ vuông tiếp sau 600ms

    # 1. Xử lý góc vuông RẼ TRÁI
    if can_turn and s[0] == 1 and s[1] == 1 and s[4] == 0:
        MotorDriver.stop_motors()
        utime.sleep_ms(40)
        MotorDriver.motor_drive(-turn_speed, turn_speed)
        utime.sleep_ms(480)
        while LineSensor.sensors[3].value() != LineSensor.BLACK_LINE_LEVEL:
            MotorDriver.motor_drive(-turn_speed, turn_speed)
            utime.sleep_ms(2)
        MotorDriver.motor_drive(turn_speed, -turn_speed)
        utime.sleep_ms(20)
        MotorDriver.stop_motors()
        utime.sleep_ms(30)
        previous_error = 0
        last_turn_time = utime.ticks_ms()  # Ghi nhận mốc thời gian vừa rẽ xong

    # 2. Xử lý góc vuông RẼ PHẢI
    elif can_turn and s[3] == 1 and s[4] == 1 and s[0] == 0:
        MotorDriver.stop_motors()
        utime.sleep_ms(40)
        MotorDriver.motor_drive(turn_speed, -turn_speed) #motor trái tiến, motor phải lùi
        utime.sleep_ms(480)
        while LineSensor.sensors[1].value() != LineSensor.BLACK_LINE_LEVEL:
            MotorDriver.motor_drive(turn_speed, -turn_speed)
            utime.sleep_ms(2)
        MotorDriver.motor_drive(-turn_speed, turn_speed)
        utime.sleep_ms(20)
        MotorDriver.stop_motors()
        utime.sleep_ms(30)
        previous_error = 0
        last_turn_time = utime.ticks_ms()  # Ghi nhận mốc thời gian vừa rẽ xong

    # 3. Chạy bám vạch PID bình thường & tìm vạch khi mất line
    else:
        position, is_lost = LineSensor.read_black_line()

        if is_lost:
            if previous_error > 0:
                MotorDriver.motor_drive(-turn_speed, turn_speed)
            elif previous_error < 0:
                MotorDriver.motor_drive(turn_speed, -turn_speed)
            else:
                # Nếu vừa thoát góc vuông mà hơi hụt vạch, cho xe nhích thẳng nhẹ để bắt lại line
                MotorDriver.motor_drive(rspeed, rspeed)
        else:
            error = 2000 - position
            pid_line_follow(error)


    utime.sleep_ms(2)