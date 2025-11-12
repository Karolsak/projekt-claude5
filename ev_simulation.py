"""
Zaawansowany Model Sterowania Samochodem Elektrycznym
Advanced Electric Vehicle Control System with PID and Fuzzy Logic
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import tkinter as tk
from tkinter import ttk
import skfuzzy as fuzz
from skfuzzy import control as ctrl
from collections import deque
import datetime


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
        """Oblicz sygnał sterujący PID"""
        error = self.setpoint - measurement

        # Proporcjonalny
        p_term = self.kp * error

        # Całkujący (z anti-windup)
        self.integral += error * dt
        self.integral = np.clip(self.integral, -100, 100)
        i_term = self.ki * self.integral

        # Różniczkujący
        d_term = self.kd * (error - self.previous_error) / dt if dt > 0 else 0
        self.previous_error = error

        # Sygnał wyjściowy
        output = p_term + i_term + d_term
        output = np.clip(output, self.output_limits[0], self.output_limits[1])

        return output

    def set_setpoint(self, setpoint):
        self.setpoint = setpoint

    def reset(self):
        self.integral = 0
        self.previous_error = 0


class FuzzyLogicController:
    """Sterownik logiki rozmytej do optymalizacji zarządzania energią"""

    def __init__(self):
        # Zmienne wejściowe
        self.battery_soc = ctrl.Antecedent(np.arange(0, 101, 1), 'battery_soc')
        self.power_demand = ctrl.Antecedent(np.arange(0, 101, 1), 'power_demand')
        self.speed = ctrl.Antecedent(np.arange(0, 201, 1), 'speed')

        # Zmienna wyjściowa
        self.power_output = ctrl.Consequent(np.arange(0, 101, 1), 'power_output')

        # Funkcje przynależności - Battery SOC
        self.battery_soc['low'] = fuzz.trimf(self.battery_soc.universe, [0, 0, 30])
        self.battery_soc['medium'] = fuzz.trimf(self.battery_soc.universe, [20, 50, 80])
        self.battery_soc['high'] = fuzz.trimf(self.battery_soc.universe, [70, 100, 100])

        # Funkcje przynależności - Power Demand
        self.power_demand['low'] = fuzz.trimf(self.power_demand.universe, [0, 0, 40])
        self.power_demand['medium'] = fuzz.trimf(self.power_demand.universe, [30, 50, 70])
        self.power_demand['high'] = fuzz.trimf(self.power_demand.universe, [60, 100, 100])

        # Funkcje przynależności - Speed
        self.speed['slow'] = fuzz.trimf(self.speed.universe, [0, 0, 50])
        self.speed['medium'] = fuzz.trimf(self.speed.universe, [40, 100, 160])
        self.speed['fast'] = fuzz.trimf(self.speed.universe, [150, 200, 200])

        # Funkcje przynależności - Power Output
        self.power_output['very_low'] = fuzz.trimf(self.power_output.universe, [0, 0, 25])
        self.power_output['low'] = fuzz.trimf(self.power_output.universe, [20, 35, 50])
        self.power_output['medium'] = fuzz.trimf(self.power_output.universe, [45, 60, 75])
        self.power_output['high'] = fuzz.trimf(self.power_output.universe, [70, 85, 100])
        self.power_output['very_high'] = fuzz.trimf(self.power_output.universe, [95, 100, 100])

        # Reguły rozmyte
        self.rules = [
            # Niski poziom baterii - oszczędzaj energię
            ctrl.Rule(self.battery_soc['low'] & self.power_demand['low'], self.power_output['very_low']),
            ctrl.Rule(self.battery_soc['low'] & self.power_demand['medium'], self.power_output['low']),
            ctrl.Rule(self.battery_soc['low'] & self.power_demand['high'], self.power_output['medium']),

            # Średni poziom baterii
            ctrl.Rule(self.battery_soc['medium'] & self.power_demand['low'], self.power_output['low']),
            ctrl.Rule(self.battery_soc['medium'] & self.power_demand['medium'], self.power_output['medium']),
            ctrl.Rule(self.battery_soc['medium'] & self.power_demand['high'], self.power_output['high']),

            # Wysoki poziom baterii - pełna moc
            ctrl.Rule(self.battery_soc['high'] & self.power_demand['low'], self.power_output['medium']),
            ctrl.Rule(self.battery_soc['high'] & self.power_demand['medium'], self.power_output['high']),
            ctrl.Rule(self.battery_soc['high'] & self.power_demand['high'], self.power_output['very_high']),

            # Reguły z uwzględnieniem prędkości
            ctrl.Rule(self.speed['fast'] & self.battery_soc['low'], self.power_output['low']),
            ctrl.Rule(self.speed['fast'] & self.battery_soc['high'], self.power_output['high']),
        ]

        # System sterowania
        self.control_system = ctrl.ControlSystem(self.rules)
        self.controller = ctrl.ControlSystemSimulation(self.control_system)

    def compute(self, battery_soc, power_demand, speed):
        """Oblicz optymalną moc wyjściową"""
        try:
            self.controller.input['battery_soc'] = np.clip(battery_soc, 0, 100)
            self.controller.input['power_demand'] = np.clip(power_demand, 0, 100)
            self.controller.input['speed'] = np.clip(speed, 0, 200)

            self.controller.compute()
            return self.controller.output['power_output']
        except:
            return 50.0  # Wartość domyślna w przypadku błędu


class BatteryManagementSystem:
    """System zarządzania baterią (BMS)"""

    def __init__(self, capacity_kwh=75, voltage=400, initial_soc=80):
        self.capacity_kwh = capacity_kwh
        self.capacity_wh = capacity_kwh * 1000
        self.voltage = voltage
        self.soc = initial_soc  # State of Charge [%]
        self.temperature = 25.0  # Temperatura baterii [°C]
        self.health = 100.0  # Stan zdrowia baterii [%]
        self.cycles = 0
        self.internal_resistance = 0.05  # Opór wewnętrzny [Ohm]

        # Parametry termiczne
        self.thermal_capacity = 15000  # J/K
        self.cooling_coefficient = 50  # W/K
        self.ambient_temperature = 20.0

        # Historia
        self.voltage_history = deque(maxlen=1000)
        self.current_history = deque(maxlen=1000)
        self.temperature_history = deque(maxlen=1000)

    def update(self, power_kw, dt):
        """Aktualizuj stan baterii"""
        # Konwersja mocy na energię
        energy_kwh = power_kw * (dt / 3600)

        # Oblicz prąd
        current = (power_kw * 1000) / self.voltage if self.voltage > 0 else 0

        # Straty rezystancyjne (I²R)
        power_loss = (current ** 2) * self.internal_resistance / 1000  # kW

        # Efektywność baterii (zależna od temperatury)
        efficiency = self.get_efficiency()

        # Aktualizacja SOC
        if power_kw > 0:  # Rozładowanie
            total_energy = energy_kwh + (power_loss * dt / 3600)
            self.soc -= (total_energy / self.capacity_kwh) * 100 / efficiency
        else:  # Ładowanie
            total_energy = abs(energy_kwh) - (power_loss * dt / 3600)
            self.soc += (total_energy / self.capacity_kwh) * 100 * efficiency

        self.soc = np.clip(self.soc, 0, 100)

        # Aktualizacja temperatury
        heat_generated = power_loss * 1000 * dt  # J
        temp_increase = heat_generated / self.thermal_capacity
        cooling = self.cooling_coefficient * (self.temperature - self.ambient_temperature) * dt / self.thermal_capacity
        self.temperature += temp_increase - cooling
        self.temperature = np.clip(self.temperature, -20, 60)

        # Degradacja baterii
        self.update_health(abs(current), self.temperature)

        # Historia
        self.voltage_history.append(self.get_voltage())
        self.current_history.append(current)
        self.temperature_history.append(self.temperature)

        return {
            'soc': self.soc,
            'voltage': self.get_voltage(),
            'current': current,
            'temperature': self.temperature,
            'power_loss': power_loss,
            'health': self.health
        }

    def get_efficiency(self):
        """Oblicz efektywność baterii w zależności od temperatury"""
        if self.temperature < 0:
            return 0.85
        elif self.temperature < 15:
            return 0.90
        elif self.temperature < 35:
            return 0.98
        elif self.temperature < 45:
            return 0.95
        else:
            return 0.90

    def get_voltage(self):
        """Oblicz napięcie baterii w zależności od SOC"""
        # Uproszczony model napięcia
        return self.voltage * (0.85 + 0.15 * (self.soc / 100))

    def update_health(self, current, temperature):
        """Aktualizuj stan zdrowia baterii"""
        # Degradacja od cykli
        if abs(current) > 100:  # Wysoki prąd
            self.health -= 0.00001

        # Degradacja od temperatury
        if temperature > 40:
            self.health -= 0.00002 * (temperature - 40)
        elif temperature < 5:
            self.health -= 0.00001 * (5 - temperature)

        self.health = np.clip(self.health, 50, 100)

    def get_available_power(self):
        """Oblicz dostępną moc baterii"""
        max_current = 300  # A
        available_voltage = self.get_voltage()
        max_power = (available_voltage * max_current) / 1000  # kW

        # Ograniczenia ze względu na SOC i temperaturę
        soc_factor = np.clip(self.soc / 100, 0.1, 1.0)
        temp_factor = 1.0
        if self.temperature < 0:
            temp_factor = 0.7
        elif self.temperature > 45:
            temp_factor = 0.8

        return max_power * soc_factor * temp_factor * (self.health / 100)


class ElectricVehicle:
    """Model dynamiki pojazdu elektrycznego"""

    def __init__(self):
        # Parametry fizyczne
        self.mass = 1800  # kg (masa pojazdu + pasażerowie)
        self.frontal_area = 2.3  # m²
        self.drag_coefficient = 0.28
        self.rolling_resistance = 0.012
        self.wheel_radius = 0.35  # m
        self.air_density = 1.225  # kg/m³

        # Stan pojazdu
        self.velocity = 0  # m/s
        self.acceleration = 0  # m/s²
        self.position = 0  # m
        self.motor_rpm = 0
        self.motor_torque = 0  # Nm

        # Parametry silnika
        self.motor_max_power = 150  # kW
        self.motor_max_torque = 310  # Nm
        self.motor_efficiency = 0.92
        self.gear_ratio = 9.73
        self.transmission_efficiency = 0.96

        # System zarządzania baterią
        self.battery = BatteryManagementSystem()

        # Regeneracja
        self.regen_efficiency = 0.70
        self.max_regen_power = 50  # kW

    def calculate_forces(self, throttle, brake):
        """Oblicz siły działające na pojazd"""
        # Siła napędowa
        motor_power = throttle * self.motor_max_power * (self.battery.health / 100)
        available_power = min(motor_power, self.battery.get_available_power())

        if self.velocity > 0.1:
            drive_force = (available_power * 1000 * self.motor_efficiency *
                          self.transmission_efficiency) / self.velocity
        else:
            drive_force = self.motor_max_torque * self.gear_ratio / self.wheel_radius
            drive_force = min(drive_force, 8000)  # Limit traction

        # Siła hamowania
        brake_force = brake * self.mass * 9.81 * 0.8  # Max deceleration ~0.8g

        # Siła oporu toczenia
        rolling_force = self.rolling_resistance * self.mass * 9.81

        # Siła oporu powietrza
        drag_force = 0.5 * self.air_density * self.drag_coefficient * \
                     self.frontal_area * self.velocity ** 2

        # Siła regeneracji
        regen_force = 0
        if brake > 0 and self.velocity > 1:
            regen_power = min(brake * self.max_regen_power,
                            self.velocity * brake * 5000 / 1000)  # kW
            regen_force = (regen_power * 1000) / self.velocity if self.velocity > 0 else 0
            regen_force = min(regen_force, brake_force * 0.4)  # Max 40% regen

        return {
            'drive': drive_force,
            'brake': brake_force,
            'rolling': rolling_force,
            'drag': drag_force,
            'regen': regen_force,
            'motor_power': available_power
        }

    def update(self, throttle, brake, dt):
        """Aktualizuj stan pojazdu"""
        throttle = np.clip(throttle, 0, 1)
        brake = np.clip(brake, 0, 1)

        # Oblicz siły
        forces = self.calculate_forces(throttle, brake)

        # Wypadkowa siła
        net_force = (forces['drive'] - forces['brake'] -
                    forces['rolling'] - forces['drag'])

        # Przyspieszenie
        self.acceleration = net_force / self.mass

        # Prędkość
        self.velocity += self.acceleration * dt
        self.velocity = np.clip(self.velocity, 0, 55.56)  # Max 200 km/h

        # Pozycja
        self.position += self.velocity * dt

        # Obroty silnika
        self.motor_rpm = (self.velocity * 60) / (2 * np.pi * self.wheel_radius) * self.gear_ratio

        # Aktualizacja baterii
        power_consumption = forces['motor_power']

        # Regeneracja
        if forces['regen'] > 0 and self.velocity > 1:
            regen_power = -(forces['regen'] * self.velocity / 1000) * self.regen_efficiency
            power_consumption += regen_power

        battery_state = self.battery.update(power_consumption, dt)

        return {
            'velocity': self.velocity,
            'velocity_kmh': self.velocity * 3.6,
            'acceleration': self.acceleration,
            'position': self.position,
            'position_km': self.position / 1000,
            'motor_rpm': self.motor_rpm,
            'power': power_consumption,
            'forces': forces,
            'battery': battery_state,
            'regen_active': forces['regen'] > 100
        }


class EconomicCalculator:
    """Moduł obliczeń ekonomicznych"""

    def __init__(self):
        # Parametry ekonomiczne (PLN)
        self.electricity_price = 0.80  # PLN/kWh
        self.electricity_price_night = 0.45  # PLN/kWh (taryfa nocna)
        self.battery_replacement_cost = 45000  # PLN
        self.maintenance_cost_per_km = 0.15  # PLN/km
        self.insurance_yearly = 2400  # PLN/rok
        self.registration_yearly = 180  # PLN/rok

        # Porównanie z pojazdem spalinowym
        self.fuel_price = 6.50  # PLN/L
        self.fuel_consumption = 7.5  # L/100km (średnia)
        self.ice_maintenance_per_km = 0.45  # PLN/km

        # Statystyki
        self.total_energy_consumed = 0  # kWh
        self.total_distance = 0  # km
        self.total_energy_regenerated = 0  # kWh

    def update(self, energy_kwh, distance_km, regen_energy_kwh=0):
        """Aktualizuj statystyki"""
        self.total_energy_consumed += energy_kwh
        self.total_distance += distance_km
        self.total_energy_regenerated += regen_energy_kwh

    def calculate_trip_cost(self, distance_km, energy_kwh, night_charging_ratio=0.3):
        """Oblicz koszt podróży"""
        # Koszt energii
        night_energy = energy_kwh * night_charging_ratio
        day_energy = energy_kwh * (1 - night_charging_ratio)

        energy_cost = (night_energy * self.electricity_price_night +
                      day_energy * self.electricity_price)

        # Koszt utrzymania
        maintenance_cost = distance_km * self.maintenance_cost_per_km

        total_cost = energy_cost + maintenance_cost

        return {
            'energy_cost': energy_cost,
            'maintenance_cost': maintenance_cost,
            'total_cost': total_cost,
            'cost_per_km': total_cost / distance_km if distance_km > 0 else 0
        }

    def calculate_yearly_cost(self, yearly_distance_km, avg_consumption_kwh_per_100km):
        """Oblicz roczny koszt eksploatacji"""
        # Energia
        yearly_energy = (yearly_distance_km / 100) * avg_consumption_kwh_per_100km
        yearly_energy_cost = yearly_energy * ((0.3 * self.electricity_price_night) +
                                              (0.7 * self.electricity_price))

        # Utrzymanie
        yearly_maintenance = yearly_distance_km * self.maintenance_cost_per_km

        # Ubezpieczenie i rejestracja
        yearly_fixed = self.insurance_yearly + self.registration_yearly

        total_yearly = yearly_energy_cost + yearly_maintenance + yearly_fixed

        return {
            'energy': yearly_energy_cost,
            'maintenance': yearly_maintenance,
            'fixed': yearly_fixed,
            'total': total_yearly,
            'per_km': total_yearly / yearly_distance_km if yearly_distance_km > 0 else 0
        }

    def compare_with_ice(self, distance_km, ev_energy_kwh):
        """Porównaj z pojazdem spalinowym"""
        # Koszt EV
        ev_cost = self.calculate_trip_cost(distance_km, ev_energy_kwh)

        # Koszt ICE
        fuel_consumed = (distance_km / 100) * self.fuel_consumption
        fuel_cost = fuel_consumed * self.fuel_price
        ice_maintenance = distance_km * self.ice_maintenance_per_km
        ice_total = fuel_cost + ice_maintenance

        savings = ice_total - ev_cost['total_cost']
        savings_percent = (savings / ice_total * 100) if ice_total > 0 else 0

        return {
            'ev_cost': ev_cost['total_cost'],
            'ice_cost': ice_total,
            'savings': savings,
            'savings_percent': savings_percent,
            'fuel_consumed': fuel_consumed,
            'co2_saved': fuel_consumed * 2.31  # kg CO2
        }

    def get_consumption_stats(self):
        """Pobierz statystyki zużycia"""
        if self.total_distance > 0:
            avg_consumption = (self.total_energy_consumed / self.total_distance) * 100
            regen_ratio = (self.total_energy_regenerated / self.total_energy_consumed * 100
                          if self.total_energy_consumed > 0 else 0)
        else:
            avg_consumption = 0
            regen_ratio = 0

        return {
            'total_distance': self.total_distance,
            'total_energy': self.total_energy_consumed,
            'total_regen': self.total_energy_regenerated,
            'avg_consumption': avg_consumption,
            'regen_ratio': regen_ratio
        }


class EVSimulationGUI:
    """Interfejs graficzny symulacji"""

    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Zaawansowany Symulator Pojazdu Elektrycznego - PID & Fuzzy Logic")
        self.root.geometry("1600x900")

        # Model pojazdu
        self.vehicle = ElectricVehicle()
        self.economics = EconomicCalculator()

        # Sterowniki
        self.pid_speed = PIDController(kp=0.5, ki=0.1, kd=0.05)
        self.pid_battery = PIDController(kp=0.3, ki=0.05, kd=0.02)
        self.fuzzy = FuzzyLogicController()

        # Parametry symulacji
        self.dt = 0.05  # 50ms
        self.time = 0
        self.running = False
        self.control_mode = 'manual'  # manual, pid, fuzzy

        # Historia danych
        self.history_length = 500
        self.time_history = deque(maxlen=self.history_length)
        self.speed_history = deque(maxlen=self.history_length)
        self.power_history = deque(maxlen=self.history_length)
        self.soc_history = deque(maxlen=self.history_length)
        self.temp_history = deque(maxlen=self.history_length)
        self.efficiency_history = deque(maxlen=self.history_length)

        # Profil jazdy
        self.drive_profile = 'city'  # city, highway, sport, eco

        self.create_widgets()
        self.update_simulation()

    def create_widgets(self):
        """Utwórz interfejs użytkownika"""
        # Panel główny
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Lewa strona - Sterowanie
        left_frame = ttk.Frame(main_frame, relief=tk.RIDGE, borderwidth=2)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, padx=5, pady=5)

        # Prawa strona - Wizualizacja
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5, pady=5)

        # === SEKCJA STEROWANIA ===

        # Przyciski Start/Stop
        control_frame = ttk.LabelFrame(left_frame, text="Sterowanie Symulacją", padding=10)
        control_frame.pack(fill=tk.X, padx=5, pady=5)

        btn_frame = ttk.Frame(control_frame)
        btn_frame.pack(fill=tk.X)

        self.btn_start = ttk.Button(btn_frame, text="▶ Start", command=self.start_simulation)
        self.btn_start.pack(side=tk.LEFT, padx=2)

        self.btn_stop = ttk.Button(btn_frame, text="⏸ Stop", command=self.stop_simulation)
        self.btn_stop.pack(side=tk.LEFT, padx=2)

        self.btn_reset = ttk.Button(btn_frame, text="↻ Reset", command=self.reset_simulation)
        self.btn_reset.pack(side=tk.LEFT, padx=2)

        # Tryb sterowania
        mode_frame = ttk.LabelFrame(left_frame, text="Tryb Sterowania", padding=10)
        mode_frame.pack(fill=tk.X, padx=5, pady=5)

        self.mode_var = tk.StringVar(value='manual')
        ttk.Radiobutton(mode_frame, text="Manualne", variable=self.mode_var,
                       value='manual', command=self.change_mode).pack(anchor=tk.W)
        ttk.Radiobutton(mode_frame, text="PID", variable=self.mode_var,
                       value='pid', command=self.change_mode).pack(anchor=tk.W)
        ttk.Radiobutton(mode_frame, text="Fuzzy Logic", variable=self.mode_var,
                       value='fuzzy', command=self.change_mode).pack(anchor=tk.W)

        # Profil jazdy
        profile_frame = ttk.LabelFrame(left_frame, text="Profil Jazdy", padding=10)
        profile_frame.pack(fill=tk.X, padx=5, pady=5)

        self.profile_var = tk.StringVar(value='city')
        ttk.Radiobutton(profile_frame, text="🏙 Miasto", variable=self.profile_var,
                       value='city').pack(anchor=tk.W)
        ttk.Radiobutton(profile_frame, text="🛣 Autostrada", variable=self.profile_var,
                       value='highway').pack(anchor=tk.W)
        ttk.Radiobutton(profile_frame, text="🏎 Sport", variable=self.profile_var,
                       value='sport').pack(anchor=tk.W)
        ttk.Radiobutton(profile_frame, text="🌱 Eco", variable=self.profile_var,
                       value='eco').pack(anchor=tk.W)

        # Suwaki sterowania manualnego
        manual_frame = ttk.LabelFrame(left_frame, text="Sterowanie Manualne", padding=10)
        manual_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Label(manual_frame, text="Gaz (Throttle):").pack(anchor=tk.W)
        self.throttle_var = tk.DoubleVar(value=0)
        self.throttle_slider = ttk.Scale(manual_frame, from_=0, to=100,
                                         variable=self.throttle_var, orient=tk.HORIZONTAL)
        self.throttle_slider.pack(fill=tk.X)
        self.throttle_label = ttk.Label(manual_frame, text="0%")
        self.throttle_label.pack(anchor=tk.W)

        ttk.Label(manual_frame, text="Hamulec (Brake):").pack(anchor=tk.W)
        self.brake_var = tk.DoubleVar(value=0)
        self.brake_slider = ttk.Scale(manual_frame, from_=0, to=100,
                                      variable=self.brake_var, orient=tk.HORIZONTAL)
        self.brake_slider.pack(fill=tk.X)
        self.brake_label = ttk.Label(manual_frame, text="0%")
        self.brake_label.pack(anchor=tk.W)

        # Parametry PID - Prędkość
        pid_speed_frame = ttk.LabelFrame(left_frame, text="Parametry PID - Prędkość", padding=10)
        pid_speed_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Label(pid_speed_frame, text="Prędkość zadana (km/h):").pack(anchor=tk.W)
        self.pid_setpoint_var = tk.DoubleVar(value=50)
        ttk.Scale(pid_speed_frame, from_=0, to=120, variable=self.pid_setpoint_var,
                 orient=tk.HORIZONTAL).pack(fill=tk.X)
        self.pid_setpoint_label = ttk.Label(pid_speed_frame, text="50 km/h")
        self.pid_setpoint_label.pack(anchor=tk.W)

        ttk.Label(pid_speed_frame, text="Kp:").pack(anchor=tk.W)
        self.kp_var = tk.DoubleVar(value=0.5)
        ttk.Scale(pid_speed_frame, from_=0, to=2, variable=self.kp_var,
                 orient=tk.HORIZONTAL, command=self.update_pid_params).pack(fill=tk.X)

        ttk.Label(pid_speed_frame, text="Ki:").pack(anchor=tk.W)
        self.ki_var = tk.DoubleVar(value=0.1)
        ttk.Scale(pid_speed_frame, from_=0, to=1, variable=self.ki_var,
                 orient=tk.HORIZONTAL, command=self.update_pid_params).pack(fill=tk.X)

        ttk.Label(pid_speed_frame, text="Kd:").pack(anchor=tk.W)
        self.kd_var = tk.DoubleVar(value=0.05)
        ttk.Scale(pid_speed_frame, from_=0, to=0.5, variable=self.kd_var,
                 orient=tk.HORIZONTAL, command=self.update_pid_params).pack(fill=tk.X)

        # Parametry pojazdu
        vehicle_frame = ttk.LabelFrame(left_frame, text="Parametry Pojazdu", padding=10)
        vehicle_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Label(vehicle_frame, text="Masa (kg):").pack(anchor=tk.W)
        self.mass_var = tk.DoubleVar(value=1800)
        ttk.Scale(vehicle_frame, from_=1200, to=2500, variable=self.mass_var,
                 orient=tk.HORIZONTAL, command=self.update_vehicle_params).pack(fill=tk.X)

        ttk.Label(vehicle_frame, text="Współczynnik oporu (Cd):").pack(anchor=tk.W)
        self.drag_var = tk.DoubleVar(value=0.28)
        ttk.Scale(vehicle_frame, from_=0.20, to=0.40, variable=self.drag_var,
                 orient=tk.HORIZONTAL, command=self.update_vehicle_params).pack(fill=tk.X)

        # === SEKCJA WIZUALIZACJI ===

        # Wskaźniki
        indicators_frame = ttk.Frame(right_frame)
        indicators_frame.pack(fill=tk.X, pady=5)

        # Prędkość
        speed_frame = ttk.LabelFrame(indicators_frame, text="Prędkość", padding=5)
        speed_frame.pack(side=tk.LEFT, padx=5, fill=tk.BOTH, expand=True)
        self.speed_label = ttk.Label(speed_frame, text="0", font=('Arial', 24, 'bold'))
        self.speed_label.pack()
        ttk.Label(speed_frame, text="km/h").pack()

        # Moc
        power_frame = ttk.LabelFrame(indicators_frame, text="Moc", padding=5)
        power_frame.pack(side=tk.LEFT, padx=5, fill=tk.BOTH, expand=True)
        self.power_label = ttk.Label(power_frame, text="0", font=('Arial', 24, 'bold'))
        self.power_label.pack()
        ttk.Label(power_frame, text="kW").pack()

        # SOC Baterii
        soc_frame = ttk.LabelFrame(indicators_frame, text="Bateria SOC", padding=5)
        soc_frame.pack(side=tk.LEFT, padx=5, fill=tk.BOTH, expand=True)
        self.soc_label = ttk.Label(soc_frame, text="80", font=('Arial', 24, 'bold'))
        self.soc_label.pack()
        ttk.Label(soc_frame, text="%").pack()

        # Temperatura
        temp_frame = ttk.LabelFrame(indicators_frame, text="Temp. Baterii", padding=5)
        temp_frame.pack(side=tk.LEFT, padx=5, fill=tk.BOTH, expand=True)
        self.temp_label = ttk.Label(temp_frame, text="25", font=('Arial', 24, 'bold'))
        self.temp_label.pack()
        ttk.Label(temp_frame, text="°C").pack()

        # Wykresy
        self.fig = Figure(figsize=(12, 8), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Ekonomia
        economy_frame = ttk.LabelFrame(right_frame, text="Analiza Ekonomiczna", padding=10)
        economy_frame.pack(fill=tk.X, pady=5)

        self.economy_text = tk.Text(economy_frame, height=8, wrap=tk.WORD)
        self.economy_text.pack(fill=tk.BOTH, expand=True)

    def change_mode(self):
        """Zmień tryb sterowania"""
        self.control_mode = self.mode_var.get()
        if self.control_mode == 'pid':
            self.pid_speed.set_setpoint(self.pid_setpoint_var.get() / 3.6)  # km/h to m/s

    def update_pid_params(self, event=None):
        """Aktualizuj parametry PID"""
        self.pid_speed.kp = self.kp_var.get()
        self.pid_speed.ki = self.ki_var.get()
        self.pid_speed.kd = self.kd_var.get()

    def update_vehicle_params(self, event=None):
        """Aktualizuj parametry pojazdu"""
        self.vehicle.mass = self.mass_var.get()
        self.vehicle.drag_coefficient = self.drag_var.get()

    def start_simulation(self):
        """Uruchom symulację"""
        self.running = True

    def stop_simulation(self):
        """Zatrzymaj symulację"""
        self.running = False

    def reset_simulation(self):
        """Resetuj symulację"""
        self.running = False
        self.time = 0
        self.vehicle = ElectricVehicle()
        self.economics = EconomicCalculator()
        self.pid_speed.reset()

        # Wyczyść historię
        self.time_history.clear()
        self.speed_history.clear()
        self.power_history.clear()
        self.soc_history.clear()
        self.temp_history.clear()
        self.efficiency_history.clear()

    def get_drive_profile_input(self):
        """Pobierz wejście z profilu jazdy"""
        profile = self.profile_var.get()
        t = self.time

        if profile == 'city':
            # Profil miejski - częste zatrzymania
            cycle = t % 60
            if cycle < 15:
                return 0.4, 0
            elif cycle < 20:
                return 0, 0.6
            elif cycle < 35:
                return 0.3, 0
            elif cycle < 40:
                return 0, 0.5
            else:
                return 0.2, 0

        elif profile == 'highway':
            # Autostrada - stała prędkość
            if t < 10:
                return 0.7, 0
            else:
                return 0.4, 0

        elif profile == 'sport':
            # Sportowy - agresywna jazda
            cycle = t % 30
            if cycle < 10:
                return 0.9, 0
            elif cycle < 15:
                return 0, 0.8
            else:
                return 0.6, 0

        elif profile == 'eco':
            # Ekonomiczny - łagodna jazda
            cycle = t % 40
            if cycle < 20:
                return 0.3, 0
            elif cycle < 25:
                return 0, 0.3
            else:
                return 0.25, 0

        return 0, 0

    def update_simulation(self):
        """Główna pętla symulacji"""
        if self.running:
            # Pobierz sygnały sterujące
            if self.control_mode == 'manual':
                throttle = self.throttle_var.get() / 100
                brake = self.brake_var.get() / 100

            elif self.control_mode == 'pid':
                # Aktualizuj setpoint
                self.pid_speed.set_setpoint(self.pid_setpoint_var.get() / 3.6)

                # Oblicz sygnał PID
                control_signal = self.pid_speed.compute(self.vehicle.velocity, self.dt)

                if control_signal > 0:
                    throttle = control_signal
                    brake = 0
                else:
                    throttle = 0
                    brake = abs(control_signal)

            elif self.control_mode == 'fuzzy':
                # Logika rozmyta
                soc = self.vehicle.battery.soc

                # Pobierz profil jazdy
                profile_throttle, profile_brake = self.get_drive_profile_input()
                power_demand = profile_throttle * 100
                speed_kmh = self.vehicle.velocity * 3.6

                # Fuzzy output
                fuzzy_output = self.fuzzy.compute(soc, power_demand, speed_kmh)

                # Konwersja na throttle/brake
                if profile_brake > 0:
                    throttle = 0
                    brake = profile_brake
                else:
                    throttle = (fuzzy_output / 100) * profile_throttle
                    brake = 0
            else:
                throttle = 0
                brake = 0

            # Aktualizuj pojazd
            state = self.vehicle.update(throttle, brake, self.dt)

            # Aktualizuj ekonomię
            energy_kwh = abs(state['power']) * (self.dt / 3600)
            distance_km = state['velocity'] * self.dt / 1000
            regen_energy = 0
            if state['regen_active']:
                regen_energy = abs(state['forces']['regen'] * state['velocity'] / 1000) * (self.dt / 3600) * self.vehicle.regen_efficiency

            self.economics.update(energy_kwh, distance_km, regen_energy)

            # Zapisz historię
            self.time += self.dt
            self.time_history.append(self.time)
            self.speed_history.append(state['velocity_kmh'])
            self.power_history.append(state['power'])
            self.soc_history.append(state['battery']['soc'])
            self.temp_history.append(state['battery']['temperature'])

            efficiency = (distance_km / energy_kwh * 100) if energy_kwh > 0 else 0
            self.efficiency_history.append(efficiency)

            # Aktualizuj wskaźniki
            self.speed_label.config(text=f"{state['velocity_kmh']:.1f}")
            self.power_label.config(text=f"{state['power']:.1f}")
            self.soc_label.config(text=f"{state['battery']['soc']:.1f}")
            self.temp_label.config(text=f"{state['battery']['temperature']:.1f}")

            self.throttle_label.config(text=f"{throttle*100:.0f}%")
            self.brake_label.config(text=f"{brake*100:.0f}%")
            self.pid_setpoint_label.config(text=f"{self.pid_setpoint_var.get():.0f} km/h")

            # Aktualizuj wykresy
            self.update_plots()

            # Aktualizuj analizę ekonomiczną
            self.update_economics()

        # Harmonogram następnej aktualizacji
        self.root.after(int(self.dt * 1000), self.update_simulation)

    def update_plots(self):
        """Aktualizuj wykresy"""
        self.fig.clear()

        # 4 subploty
        ax1 = self.fig.add_subplot(2, 2, 1)
        ax2 = self.fig.add_subplot(2, 2, 2)
        ax3 = self.fig.add_subplot(2, 2, 3)
        ax4 = self.fig.add_subplot(2, 2, 4)

        time_array = np.array(self.time_history)

        # Wykres 1: Prędkość
        if len(self.speed_history) > 0:
            ax1.plot(time_array, self.speed_history, 'b-', linewidth=2, label='Prędkość')
            if self.control_mode == 'pid':
                setpoint = [self.pid_setpoint_var.get()] * len(time_array)
                ax1.plot(time_array, setpoint, 'r--', linewidth=1, label='Wartość zadana')
            ax1.set_xlabel('Czas [s]')
            ax1.set_ylabel('Prędkość [km/h]')
            ax1.set_title('Prędkość pojazdu')
            ax1.grid(True, alpha=0.3)
            ax1.legend()

        # Wykres 2: Moc i SOC
        if len(self.power_history) > 0:
            ax2_twin = ax2.twinx()

            power_array = np.array(self.power_history)
            line1 = ax2.plot(time_array, power_array, 'g-', linewidth=2, label='Moc')
            ax2.axhline(y=0, color='k', linestyle=':', linewidth=1)
            ax2.set_xlabel('Czas [s]')
            ax2.set_ylabel('Moc [kW]', color='g')
            ax2.tick_params(axis='y', labelcolor='g')

            line2 = ax2_twin.plot(time_array, self.soc_history, 'orange', linewidth=2, label='SOC')
            ax2_twin.set_ylabel('SOC [%]', color='orange')
            ax2_twin.tick_params(axis='y', labelcolor='orange')

            ax2.set_title('Moc i poziom naładowania baterii')
            ax2.grid(True, alpha=0.3)

            # Legenda
            lines = line1 + line2
            labels = [l.get_label() for l in lines]
            ax2.legend(lines, labels, loc='upper right')

        # Wykres 3: Temperatura baterii
        if len(self.temp_history) > 0:
            ax3.plot(time_array, self.temp_history, 'r-', linewidth=2)
            ax3.axhline(y=25, color='g', linestyle='--', linewidth=1, label='Optymalna')
            ax3.axhline(y=40, color='orange', linestyle='--', linewidth=1, label='Wysoka')
            ax3.set_xlabel('Czas [s]')
            ax3.set_ylabel('Temperatura [°C]')
            ax3.set_title('Temperatura baterii')
            ax3.grid(True, alpha=0.3)
            ax3.legend()

        # Wykres 4: Zużycie energii
        if len(self.speed_history) > 0:
            stats = self.economics.get_consumption_stats()

            labels = ['Energia\nzużyta', 'Energia\nodzyskana', 'Energia\nnetto']
            values = [stats['total_energy'], stats['total_regen'],
                     stats['total_energy'] - stats['total_regen']]
            colors = ['red', 'green', 'blue']

            ax4.bar(labels, values, color=colors, alpha=0.7)
            ax4.set_ylabel('Energia [kWh]')
            ax4.set_title('Bilans energii')
            ax4.grid(True, alpha=0.3, axis='y')

        self.fig.tight_layout()
        self.canvas.draw()

    def update_economics(self):
        """Aktualizuj analizę ekonomiczną"""
        stats = self.economics.get_consumption_stats()

        if stats['total_distance'] > 0.1:  # Co najmniej 100m
            # Oblicz koszty
            trip_cost = self.economics.calculate_trip_cost(
                stats['total_distance'],
                stats['total_energy']
            )

            # Porównaj z pojazdem spalinowym
            comparison = self.economics.compare_with_ice(
                stats['total_distance'],
                stats['total_energy']
            )

            # Roczne koszty (przy założeniu 15000 km/rok)
            yearly = self.economics.calculate_yearly_cost(15000, stats['avg_consumption'])

            # Formatuj tekst
            text = f"""
═══════════════════════════════════════════════════════
                    ANALIZA EKONOMICZNA
═══════════════════════════════════════════════════════

📊 STATYSTYKI JAZDY:
   Dystans: {stats['total_distance']:.2f} km
   Zużycie energii: {stats['total_energy']:.3f} kWh
   Energia odzyskana: {stats['total_regen']:.3f} kWh ({stats['regen_ratio']:.1f}%)
   Średnie zużycie: {stats['avg_consumption']:.2f} kWh/100km

💰 KOSZTY PODRÓŻY:
   Koszt energii: {trip_cost['energy_cost']:.2f} PLN
   Koszt utrzymania: {trip_cost['maintenance_cost']:.2f} PLN
   Koszt całkowity: {trip_cost['total_cost']:.2f} PLN
   Koszt na km: {trip_cost['cost_per_km']:.2f} PLN/km

🔄 PORÓWNANIE Z POJAZDEM SPALINOWYM:
   Koszt EV: {comparison['ev_cost']:.2f} PLN
   Koszt spalinowego: {comparison['ice_cost']:.2f} PLN
   💵 Oszczędności: {comparison['savings']:.2f} PLN ({comparison['savings_percent']:.1f}%)
   🌍 Uniknięto CO₂: {comparison['co2_saved']:.2f} kg

📅 ROCZNE KOSZTY (15000 km/rok):
   Energia: {yearly['energy']:.2f} PLN
   Utrzymanie: {yearly['maintenance']:.2f} PLN
   Koszty stałe: {yearly['fixed']:.2f} PLN
   ═══════════════════════════════════════════
   Razem: {yearly['total']:.2f} PLN ({yearly['per_km']:.2f} PLN/km)

═══════════════════════════════════════════════════════
            """

            self.economy_text.delete(1.0, tk.END)
            self.economy_text.insert(1.0, text)
        else:
            self.economy_text.delete(1.0, tk.END)
            self.economy_text.insert(1.0, "\n\n  Rozpocznij symulację aby zobaczyć analizę ekonomiczną...")

    def run(self):
        """Uruchom aplikację"""
        self.root.mainloop()


if __name__ == "__main__":
    app = EVSimulationGUI()
    app.run()
