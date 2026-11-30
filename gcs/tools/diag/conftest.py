# These two scripts match pytest's *_test.py pattern but talk to hardware (motors, BLE)
# as soon as they run. Never let pytest import them.
collect_ignore = ["motor_test.py", "chain_test.py"]
