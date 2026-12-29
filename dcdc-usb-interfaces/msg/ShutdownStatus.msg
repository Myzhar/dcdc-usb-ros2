# Status of the battery guard, the node that shuts down the computer when the battery is low

uint8 STATE_NORMAL=0         # Battery voltage OK, or not available
uint8 STATE_LOW=1            # Battery voltage below the limit, waiting for confirmation
uint8 STATE_PENDING=2        # Low battery confirmed: stop the robot and save the data NOW
uint8 STATE_SHUTTING_DOWN=3  # Shutdown command sent

std_msgs/Header header

uint8 state

# Last valid battery voltage [V], NaN if not available
float64 battery_voltage

# Below this voltage the shutdown procedure starts [V]
float64 shutdown_voltage

# Time left before the shutdown command [sec]. Valid only if `state` is STATE_PENDING, NaN otherwise
float64 time_to_shutdown

# True if the shutdown is only simulated
bool dry_run
