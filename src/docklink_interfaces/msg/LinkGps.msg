# Geodetic WGS84 antenna position. Velocities and covariance axes are N,E,D.
uint8 INTERFACE_VERSION=2
uint8 FIX_NONE=0
uint8 FIX_2D=2
uint8 FIX_3D=3
uint8 RTK_NONE=0
uint8 RTK_FLOAT=1
uint8 RTK_FIXED=2
uint8 RTK_UNKNOWN=255

uint8 interface_version
string self_id
string frame_id
string source
uint32 seq

# UTC measurement epoch, source reception, Dock publication and UAV reception.
builtin_interfaces/Time stamp
builtin_interfaces/Time receive_stamp
builtin_interfaces/Time dock_publish_stamp
builtin_interfaces/Time uav_receive_stamp
bool timestamp_valid
bool gps_itow_valid
uint32 gps_itow_ms

# Computed at UAV ingress when both system clocks are trusted.
bool measurement_age_valid
float64 measurement_age_s
bool measurement_fresh

bool gps_ok
bool position_valid
uint8 fix_type
uint8 rtk_status 255
bool satellites_used_valid
uint8 satellites_used
bool high_precision_position
float64 latitude_deg
float64 longitude_deg
float64 altitude_ellipsoid_m
float64 altitude_amsl_m

bool horizontal_velocity_valid
bool vertical_velocity_valid
bool velocity_valid
float32 vel_n_m_s
float32 vel_e_m_s
float32 vel_d_m_s
float32 climb_m_s
float32 ground_speed_m_s

# Horizontal, vertical and speed accuracy estimates in SI units.
float32 eph_m
float32 epv_m
float32 sacc_m_s

# Symmetric row-major 3x3: NN NE ND EN EE ED DN DE DD.
# Position m^2, velocity (m/s)^2. Ignore arrays unless their validity flag is true.
bool position_covariance_valid
bool velocity_covariance_valid
float64[9] position_covariance
float64[9] velocity_covariance

bool course_valid
float32 course_deg
float32 course_accuracy_deg
bool heading_valid
float32 heading_deg
float32 heading_accuracy_deg
string reason
