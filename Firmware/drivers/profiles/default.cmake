# Default hardware loadout: real actuators. Sensors are not selected here: every
# sensor backend compiles, and the board header's part macros decide which run
# (devices/*.c). The linker drops the ones no board names.
select_driver(servo pwm)
select_driver(motor dshot)
# rx stays on the CRSF driver (rx.c + crsf.c helper); not a select_driver iface.
