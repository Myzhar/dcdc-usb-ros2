# Status of a DCDC-USB converter

# Operating modes, selected with the jumpers of the converter
uint8 MODE_DUMB=0
uint8 MODE_AUTOMOTIVE=1
uint8 MODE_SCRIPT=2
uint8 MODE_UPS=3

std_msgs/Header header

# True if the converter is connected and the values below are valid.
# When false all the voltages are NaN and the other fields are not significant.
bool ready

# Measured voltages [V]
float64 input_voltage
float64 output_voltage
float64 ignition_voltage

# Output voltage set point read from the converter when it is connected and after each change [V].
# It can differ from the requested value: the firmware adjusts it to regulate the output.
# NaN if not available.
float64 output_setpoint

# Operating mode (see MODE_*)
uint8 mode

# Internal state of the converter (raw value)
uint8 state

# Status of the outputs
bool output_enabled
bool aux_output_enabled
bool power_switch_on

# Firmware version, e.g. "4.3"
string firmware_version
