"""Motor condition simulator for Barbara.

Simulates three induction motors of a packaging line (two conveyors and an
exhaust fan) with the condition data a vibration and temperature sensor and
the variable frequency drive of each motor would give. Each motor is a Modbus
TCP unit (unit ID 1, 2 and 3) with the same register map: holding registers,
IEEE 754 float32, high word first. The Marketplace Modbus Connector reads them.

The scenario and the other parameters come from appconfig.json, which is
reloaded when it changes. Switching back to the "normal" scenario stands for
the repair: the motors return to their healthy values.
"""
import asyncio
import json
import logging
import math
import os
import random
import struct

from pymodbus.datastore import (
    ModbusSequentialDataBlock,
    ModbusServerContext,
    ModbusSlaveContext,
)
from pymodbus.server import ModbusTcpServer

APPCONFIG = os.environ.get("APPCONFIG_PATH", "/appconfig/appconfig.json")

# Register map of every unit: variable i -> holding register 2*i (float32)
VARIABLES = [
    "vibration_mm_s", "bearing_temp_c", "current_a",
    "speed_rpm", "running", "run_hours",
]

# Unit ID, name and healthy values of each motor
MOTORS = [
    {"unit": 1, "name": "conveyor-01", "vibration": 0.9, "temp": 58.0,
     "current": 18.0, "speed": 1475.0, "runHours": 12450.0},
    {"unit": 2, "name": "conveyor-02", "vibration": 1.6, "temp": 61.0,
     "current": 18.5, "speed": 1470.0, "runHours": 8320.0},
    {"unit": 3, "name": "fan-01", "vibration": 2.1, "temp": 52.0,
     "current": 12.0, "speed": 2955.0, "runHours": 20110.0},
]

# Motor affected by each scenario
SCENARIOS = {
    "normal": None,
    "bearing_wear": "conveyor-02",
    "imbalance": "fan-01",
    "overheating": "conveyor-01",
    "sensor_fault": "conveyor-01",
}

DEFAULTS = {
    "scenario": "normal",
    "timeScale": 120,
    "modbusPort": 5020,
    "bearingWearHours": 48,
    "imbalanceVibrationMmS": 7.8,
    "overheatTempC": 96.0,
    "overheatRampMin": 90,
    "debugLevel": "info",
}

ALARM_VIBRATION = 7.1      # ISO 10816-1 class II, zone C/D boundary
THERMAL_TAU_S = 1200       # bearing temperature time constant (simulated)

log = logging.getLogger("motor_simulator")


class Config:
    """Read appconfig.json and reload it when it changes (mtime)."""

    def __init__(self, path):
        self.path = path
        self.mtime = None
        self.data = dict(DEFAULTS)

    def reload(self):
        try:
            mtime = os.path.getmtime(self.path)
        except OSError:
            return False
        if mtime == self.mtime:
            return False
        self.mtime = mtime
        try:
            with open(self.path) as f:
                new = json.load(f).get("motorSimulator", {})
        except (OSError, ValueError) as e:
            log.error("invalid appconfig, keeping the previous one: %s", e)
            return False
        data = dict(DEFAULTS)
        data.update(new)
        if data["scenario"] not in SCENARIOS:
            log.error("invalid scenario '%s' (%s); using 'normal'",
                      data["scenario"], ", ".join(SCENARIOS))
            data["scenario"] = "normal"
        self.data = data
        logging.getLogger().setLevel(str(data["debugLevel"]).upper())
        log.info("appconfig loaded: scenario=%s timeScale=%s",
                 data["scenario"], data["timeScale"])
        return True

    def __getitem__(self, k):
        return self.data[k]


def float_to_registers(value):
    hi, lo = struct.unpack(">HH", struct.pack(">f", float(value)))
    return [hi, lo]


def noisy(value, pct):
    return value * (1 + random.gauss(0, pct))


class Motor:
    def __init__(self, spec):
        self.spec = spec
        self.name = spec["name"]
        self.run_hours = spec["runHours"]
        self.temp = spec["temp"]
        self.vibration = spec["vibration"]
        self.fault_hours = 0.0   # run hours since the fault of the scenario began

    def step(self, cfg, dt, fault):
        """Advance dt simulated seconds. fault: scenario affecting this motor."""
        s = self.spec
        running = True           # the line runs around the clock
        self.run_hours += dt / 3600
        self.fault_hours = self.fault_hours + dt / 3600 if fault else 0.0

        vibration_target = s["vibration"]
        temp_target = s["temp"]
        current = s["current"]

        if fault == "bearing_wear":
            # Wear grows slightly faster than linear and reaches the alarm
            # level after bearingWearHours of operation
            f = self.fault_hours / float(cfg["bearingWearHours"])
            vibration_target += (ALARM_VIBRATION - s["vibration"]) * (0.8 * f + 0.2 * f * f)
            vibration_target = min(vibration_target, 14.0)
            temp_target += 12.0 * min(f, 1.5)
            current *= 1 + 0.04 * min(f, 1.5)
        elif fault == "imbalance":
            vibration_target = float(cfg["imbalanceVibrationMmS"])
            current *= 1.08
        elif fault == "overheating":
            ramp = min(self.fault_hours * 60 / float(cfg["overheatRampMin"]), 1.0)
            temp_target += (float(cfg["overheatTempC"]) - s["temp"]) * ramp
            current *= 1 + 0.25 * ramp

        self.vibration = vibration_target
        self.temp += (temp_target - self.temp) * (1 - math.exp(-dt / THERMAL_TAU_S))

        vibration = noisy(self.vibration, 0.04)
        if fault == "sensor_fault":
            vibration = 0.0

        return {
            "vibration_mm_s": round(max(vibration, 0.0), 3),
            "bearing_temp_c": round(noisy(self.temp, 0.005), 2),
            "current_a": round(noisy(current, 0.015), 2) if running else 0.0,
            "speed_rpm": round(noisy(s["speed"], 0.001), 1) if running else 0.0,
            "running": 1.0 if running else 0.0,
            "run_hours": round(self.run_hours, 3),
        }


async def main():
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    cfg = Config(APPCONFIG)
    cfg.reload()
    motors = [Motor(spec) for spec in MOTORS]

    slaves = {
        m.spec["unit"]: ModbusSlaveContext(
            hr=ModbusSequentialDataBlock(0, [0] * (2 * len(VARIABLES) + 2)),
            zero_mode=True)
        for m in motors
    }
    context = ModbusServerContext(slaves=slaves, single=False)
    server = ModbusTcpServer(context, address=("0.0.0.0", int(cfg["modbusPort"])))
    asyncio.create_task(server.serve_forever())
    log.info("Modbus TCP server listening on :%s, units %s", cfg["modbusPort"],
             ", ".join(f"{m.spec['unit']}={m.name}" for m in motors))

    sim_time = 0.0
    last_log = 0.0
    scenario = cfg["scenario"]
    while True:
        cfg.reload()
        if cfg["scenario"] != scenario:
            scenario = cfg["scenario"]
            target = SCENARIOS[scenario]
            log.warning("scenario %s%s", scenario, f" on {target}" if target else "")

        dt = float(cfg["timeScale"])
        sim_time += dt
        target = SCENARIOS[scenario]
        values = {}
        for m in motors:
            v = m.step(cfg, dt, scenario if m.name == target else None)
            regs = []
            for name in VARIABLES:
                regs += float_to_registers(v[name])
            context[m.spec["unit"]].setValues(3, 0, regs)
            values[m.name] = v

        if sim_time - last_log >= 3600:
            last_log = sim_time
            log.info("scenario=%s %s", scenario, " ".join(
                f"{n}: {v['vibration_mm_s']:.2f} mm/s {v['bearing_temp_c']:.1f} C"
                for n, v in values.items()))
        await asyncio.sleep(1)


if __name__ == "__main__":
    asyncio.run(main())
