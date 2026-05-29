import time
from pymavlink import mavutil
import matplotlib.pyplot as plt

class PIDcontroller:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0
        self.prev_error = 0
        self.prev_time = time.time()

    def update(self, setpoint, current_value):
        current_time = time.time()
        dt = current_time - self.prev_time
        if dt <= 0.0:
            dt = 0.01

        error = setpoint - current_value

        P = self.kp * error

        self.integral += error * dt
        I = self.ki * self.integral

        derivative = (error - self.prev_error) / dt
        D = self.kd * derivative

        self.prev_error = error
        self.prev_time = current_time

        output = P + I + D
        return max(0.15, min(1.0, output))


def connection(param_udp):
    print("Підключення")
    vehicle = mavutil.mavlink_connection(param_udp)
    vehicle.wait_heartbeat()
    print("Є з'єднання")
    return vehicle

def set_mode(vehicle, mode_name):
    mode_id = vehicle.mode_mapping()[mode_name]
    vehicle.set_mode(mode_id)
    print(f"Режим змінено на {mode_name}")

def arm_drone(vehicle):
    vehicle.arducopter_arm()
    vehicle.motors_armed_wait()
    print("Дрон заармлено")

def get_alt(vehicle):
    msg = vehicle.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    alt = msg.relative_alt / 1000.0
    return alt

# 3.3

def send_thrust(vehicle, thrust):
    vehicle.mav.set_attitude_target_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        128,
        [1, 0, 0, 0],
        0, 0, 0,
        thrust
    )

def fly_to_target(vehicle, pid, target_alt, duration, times, alt, setpoints):
    start_time = time.time()
    while time.time() - start_time < duration:
        current_alt = get_alt(vehicle)
        thrust = pid.update(target_alt, current_alt)
        send_thrust(vehicle, thrust)

        times.append(time.time())
        alt.append(current_alt)
        setpoints.append(target_alt)

        plt.cla()
        t0 = times[0]
        plt.plot([t - t0 for t in times], alt, 'b--', label='Висота')
        plt.plot([t - t0 for t in times], setpoints, 'r--', label='Setpoint')
        plt.xlabel('Час')
        plt.ylabel('Висота')
        plt.title('PID')
        plt.legend()
        plt.ylim(-1, 15)
        plt.pause(0.001)

        print(f"Поточна висота: {current_alt} м | Тяга: {thrust:.2f}")
        time.sleep(0.05)

def main():
    vehicle = connection('udp:0.0.0.0:14551')

    pid = PIDcontroller(kp=0.15, ki=0.01, kd=0.3)

    times, alt, setpoints = [], [], []

    plt.ion()
    plt.figure(figsize=(10, 5))

    arm_drone(vehicle)
    set_mode(vehicle, 'GUIDED')

    fly_to_target(vehicle, pid, target_alt=10.0, duration=20, times=times, alt=alt, setpoints=setpoints)
    fly_to_target(vehicle, pid, target_alt=5.0, duration=15, times=times, alt=alt, setpoints=setpoints)

    print("Done")
    set_mode(vehicle, 'LAND')

    plt.ioff()
    plt.show()
    
if __name__ == '__main__':
    main()


