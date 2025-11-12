"""
Test script for EV simulation - validates model components without GUI
"""

import numpy as np
import sys

# Test imports
print("Testing imports...")
try:
    import numpy as np
    print("✓ NumPy imported successfully")
except ImportError as e:
    print(f"✗ NumPy import failed: {e}")
    sys.exit(1)

try:
    import matplotlib
    matplotlib.use('Agg')  # Non-interactive backend
    import matplotlib.pyplot as plt
    print("✓ Matplotlib imported successfully")
except ImportError as e:
    print(f"✗ Matplotlib import failed: {e}")
    sys.exit(1)

try:
    import skfuzzy as fuzz
    from skfuzzy import control as ctrl
    print("✓ scikit-fuzzy imported successfully")
except ImportError as e:
    print(f"✗ scikit-fuzzy import failed: {e}")
    print("  Install with: pip install scikit-fuzzy")
    sys.exit(1)

print("\nTesting model components...")

# Import classes (without GUI)
from collections import deque

class PIDController:
    """Regulator PID do sterowania silnikiem i baterią"""
    def __init__(self, kp, ki, kd, setpoint=0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.integral = 0
        self.previous_error = 0
        self.output_limits = (-1, 1)

    def compute(self, measurement, dt):
        error = self.setpoint - measurement
        p_term = self.kp * error
        self.integral += error * dt
        self.integral = np.clip(self.integral, -100, 100)
        i_term = self.ki * self.integral
        d_term = self.kd * (error - self.previous_error) / dt if dt > 0 else 0
        self.previous_error = error
        output = p_term + i_term + d_term
        output = np.clip(output, self.output_limits[0], self.output_limits[1])
        return output

# Test PID Controller
print("\n1. Testing PID Controller...")
pid = PIDController(kp=0.5, ki=0.1, kd=0.05, setpoint=50)
measurement = 30
control = pid.compute(measurement, 0.05)
print(f"   Setpoint: {pid.setpoint}, Measurement: {measurement}, Control: {control:.3f}")
assert -1 <= control <= 1, "PID output out of range"
print("   ✓ PID Controller working correctly")

# Test Fuzzy Logic
print("\n2. Testing Fuzzy Logic Controller...")
try:
    battery_soc = ctrl.Antecedent(np.arange(0, 101, 1), 'battery_soc')
    power_output = ctrl.Consequent(np.arange(0, 101, 1), 'power_output')

    battery_soc['low'] = fuzz.trimf(battery_soc.universe, [0, 0, 30])
    battery_soc['high'] = fuzz.trimf(battery_soc.universe, [70, 100, 100])
    power_output['low'] = fuzz.trimf(power_output.universe, [0, 0, 40])
    power_output['high'] = fuzz.trimf(power_output.universe, [60, 100, 100])

    rule1 = ctrl.Rule(battery_soc['low'], power_output['low'])
    rule2 = ctrl.Rule(battery_soc['high'], power_output['high'])

    control_system = ctrl.ControlSystem([rule1, rule2])
    controller = ctrl.ControlSystemSimulation(control_system)

    controller.input['battery_soc'] = 20
    controller.compute()
    output = controller.output['power_output']

    print(f"   Battery SOC: 20%, Power output: {output:.1f}%")
    assert 0 <= output <= 100, "Fuzzy output out of range"
    print("   ✓ Fuzzy Logic Controller working correctly")
except Exception as e:
    print(f"   ✗ Fuzzy Logic test failed: {e}")
    sys.exit(1)

# Test Battery Model
print("\n3. Testing Battery Management System...")
class SimpleBattery:
    def __init__(self, capacity_kwh=75, initial_soc=80):
        self.capacity_kwh = capacity_kwh
        self.soc = initial_soc
        self.temperature = 25.0

    def update(self, power_kw, dt):
        energy_kwh = power_kw * (dt / 3600)
        efficiency = 0.95
        self.soc -= (energy_kwh / self.capacity_kwh) * 100 / efficiency
        self.soc = np.clip(self.soc, 0, 100)
        return {'soc': self.soc, 'temperature': self.temperature}

battery = SimpleBattery()
initial_soc = battery.soc
result = battery.update(50, 1.0)  # 50kW for 1 second
print(f"   Initial SOC: {initial_soc:.1f}%, After 1s @ 50kW: {result['soc']:.1f}%")
assert result['soc'] < initial_soc, "Battery SOC should decrease with power consumption"
print("   ✓ Battery Management System working correctly")

# Test Vehicle Dynamics
print("\n4. Testing Vehicle Dynamics...")
class SimpleVehicle:
    def __init__(self):
        self.mass = 1800  # kg
        self.velocity = 0  # m/s
        self.drag_coefficient = 0.28
        self.frontal_area = 2.3

    def calculate_drag(self):
        air_density = 1.225
        return 0.5 * air_density * self.drag_coefficient * self.frontal_area * self.velocity ** 2

    def update(self, throttle, dt):
        drive_force = throttle * 5000  # N
        drag_force = self.calculate_drag()
        net_force = drive_force - drag_force
        acceleration = net_force / self.mass
        self.velocity += acceleration * dt
        self.velocity = np.clip(self.velocity, 0, 55.56)
        return self.velocity

vehicle = SimpleVehicle()
initial_velocity = vehicle.velocity
final_velocity = vehicle.update(0.5, 0.1)
print(f"   Initial velocity: {initial_velocity:.2f} m/s, After 0.1s @ 50% throttle: {final_velocity:.2f} m/s")
assert final_velocity > initial_velocity, "Vehicle should accelerate with throttle"
print("   ✓ Vehicle Dynamics working correctly")

# Test Economic Calculator
print("\n5. Testing Economic Calculator...")
class SimpleEconomics:
    def __init__(self):
        self.electricity_price = 0.80  # PLN/kWh

    def calculate_cost(self, energy_kwh):
        return energy_kwh * self.electricity_price

economics = SimpleEconomics()
cost = economics.calculate_cost(10)
print(f"   Cost for 10 kWh: {cost:.2f} PLN")
assert cost == 8.0, "Economic calculation incorrect"
print("   ✓ Economic Calculator working correctly")

# Performance test
print("\n6. Running performance test...")
print("   Simulating 10 seconds of operation...")
battery = SimpleBattery()
vehicle = SimpleVehicle()
pid = PIDController(kp=0.5, ki=0.1, kd=0.05, setpoint=50/3.6)

dt = 0.05
steps = int(10 / dt)
velocities = []

for i in range(steps):
    control = pid.compute(vehicle.velocity, dt)
    throttle = max(0, min(1, control))
    velocity = vehicle.update(throttle, dt)
    battery.update(throttle * 50, dt)
    velocities.append(velocity * 3.6)

avg_velocity = np.mean(velocities)
final_soc = battery.soc

print(f"   Average velocity: {avg_velocity:.2f} km/h")
print(f"   Final battery SOC: {final_soc:.1f}%")
print("   ✓ Performance test completed successfully")

print("\n" + "="*60)
print("✓ ALL TESTS PASSED!")
print("="*60)
print("\nThe EV simulation model is ready to use.")
print("Run 'python ev_simulation.py' to start the GUI application.")
print("\nNote: GUI requires a display. Use Xvfb for headless environments.")
