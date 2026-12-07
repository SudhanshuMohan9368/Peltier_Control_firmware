from beluga_setup.instances_setup import *

def peltier_module_on(peltier_instance: PeltierClient, temp_set_point: float=8.0):
    # peltier_instance.fan_on()
    peltier_instance.cool(temp_set_point)
    peltier_instance.peltier_on = True

def peltier_module_off(peltier_instance: PeltierClient):
    # peltier_instance.fan_off()
    peltier_instance.stop()
    peltier_instance.peltier_on = False

def fetch_peltier_status(peltier_instance: PeltierClient):
    return peltier_instance.peltier_on

def fetch_peltier_0_power_status():
    return fetch_peltier_status(peltier_0)

def fetch_peltier_1_power_status():
    return fetch_peltier_status(peltier_1)

def get_peltier_temperature(peltier_instance: PeltierClient):
    return peltier_instance.get_temperature()

def turn_on_peltier_0():
    peltier_module_on(peltier_0)

def turn_off_peltier_0():
    peltier_module_off(peltier_0)

def turn_on_peltier_1():
    peltier_module_on(peltier_1)

def turn_off_peltier_1():
    peltier_module_off(peltier_1)

def fetch_peltier_0_temp():
    return get_peltier_temperature(peltier_0)

def fetch_peltier_1_temp():
    return get_peltier_temperature(peltier_1)

# Set by the websocket server for each run: called with a status dict while the Peltiers
# cool for a PCR (wait_for_peltiers_to_reach_target_temperature() reports through it), so
# the UI can show the cooling
temperature_reporter = None

def _report_temperature(**status):
    if temperature_reporter:
        temperature_reporter(status)

def _reporting(peltier: int):
    return lambda current, target: _report_temperature(status="cooling", peltier=peltier, temperature=current, target=target)

def wait_for_peltiers_to_reach_target_temperature() -> bool:
    if peltier_0.wait_for_temperature() and peltier_1.wait_for_temperature():
        # _report_temperature(status="ready")
        return True
    else:
        # _report_temperature(status="timeout")
        return False